/*
 * Copyright (c) 2026 João Brázio (MIT License)
 * Extended for Meshtastic authenticated GFSK DFU (dynamic freq/mode, TEST & EXIT).
 */
#include "gdfu_proxy.h"

#include <string.h>

#include "gdfu_frame.h"
#include "gdfu_proxy_state.h"
#include "gdfu_radio_hal.h"
#include "gdfu_radio_port.h"
#include "gdfu_radio_profile.h"

#ifndef UF2_VERSION_BASE
#define UF2_VERSION_BASE "dev"
#endif

#define ERROR_NONE      0u
#define ERROR_PROFILE   2u
#define ERROR_TARGET    3u
#define ERROR_SESSION   4u
#define ERROR_MALFORMED 5u
#define ERROR_RADIO     13u
#define START_ACK_TIMEOUT_MS   15000u
#define START_RETRY_BACKOFF_MS 200u
#define DISCOVERY_REPUBLISH_MS 1000u

typedef enum { OP_NONE = 0, OP_CONTROL, OP_DATA } op_kind_t;
typedef enum { STAGE_TX = 0, STAGE_ACK, STAGE_RETRY } op_stage_t;
typedef enum {
  CMD_NONE = 0,
  CMD_START_WAIT,
  CMD_SETPOWER_WAIT,
  CMD_FINISH_WAIT,
  CMD_ABORT_WAIT,
  CMD_TEST_WAIT,
  CMD_EXIT_WAIT,
} cmd_state_t;

typedef struct
{
  uint8_t data[GDFU_MAX_PAYLOAD];
  uint16_t length;
} chunk_t;

static gdfu_proxy_state_t s_state;
static uint8_t s_profile = GDFU_PROFILE;
static uint32_t s_freq_hz = GDFU_FREQUENCY_HZ;
static uint8_t s_rf_mode = GDFU_RF_MODE_NARROW;
static uint8_t s_tx_power = GDFU_DEFAULT_TX_POWER_DBM;
static bool s_radio_ready;
static bool s_rx_active;
static uint32_t s_now;

static chunk_t s_queue[GDFU_PROXY_QUEUE_CHUNKS];
static uint8_t s_queue_count;
static uint32_t s_accepted, s_confirmed, s_total;
static uint8_t s_status[GDFU_PROXY_STATUS_MAX_LEN] = { GDFU_PROXY_STATUS_IDLE };
static int8_t s_last_ack_rssi;
static uint8_t s_ack_ext[GDFU_PROXY_STATUS_EXT_MAX];
static uint8_t s_ack_ext_len;
static uint16_t s_error_count;
static bool s_power_synced;

static uint8_t s_pending_cmd;
static uint8_t s_pending_payload[GDFU_MAX_PAYLOAD];
static uint16_t s_pending_len;
static cmd_state_t s_cmd = CMD_NONE;
static uint8_t s_abort_keep_error;
static bool s_abort_on_disconnect;
static uint32_t s_last_discovery_ms;

static op_kind_t s_op_kind = OP_NONE;
static op_stage_t s_op_stage;
static uint8_t s_op_type;
static uint8_t s_op_payload[GDFU_MAX_PAYLOAD];
static uint16_t s_op_len;
static uint32_t s_op_timeout_ms, s_op_deadline, s_op_retry_at;
static uint8_t s_op_attempt, s_op_max;
static uint8_t s_op_frame[GDFU_MAX_FRAME_SIZE];
static uint8_t s_done_cmd;
static bool s_done_ok;
static bool s_data_done_pending, s_data_done_ok;
static uint32_t s_op_seq, s_op_offset;
static uint8_t s_op_flags;
static uint8_t s_ack_caps;

static bool s_fast;
static uint8_t s_burst_next;
static uint32_t s_burst_offset;
static uint32_t s_burst_seq;
static uint8_t s_data_tx;

// Pre-flash Link Test burst state
static uint16_t s_test_remaining;
static uint8_t s_test_win_pos;
static uint8_t s_test_win_count;

static inline bool elapsed(uint32_t deadline) { return (int32_t)(s_now - deadline) >= 0; }

static void put_u32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v >> 24);
  p[1] = (uint8_t)(v >> 16);
  p[2] = (uint8_t)(v >> 8);
  p[3] = (uint8_t)v;
}

static uint32_t get_u32(const uint8_t *p)
{
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static void publish_status(uint8_t state)
{
  s_status[0] = state;
  put_u32(&s_status[1], s_accepted);
  put_u32(&s_status[5], s_confirmed);
  s_status[9] = s_state.last_error;
  s_status[10] = (uint8_t)s_last_ack_rssi;
  s_status[11] = s_ack_ext_len;
  if (s_ack_ext_len > 0u)
  {
    memcpy(&s_status[12], s_ack_ext, s_ack_ext_len);
  }
  ble_proxy_notify(GDFU_CHAR_STATUS);
}

static int reinit_radio_ex(uint32_t freq_hz, uint8_t rf_mode)
{
  s_rx_active = false;
  s_radio_ready = gdfu_radio_configure_ex(freq_hz, rf_mode, s_tx_power) == 0;
  if (s_radio_ready)
  {
    s_freq_hz = freq_hz;
    s_rf_mode = rf_mode;
    s_profile = gdfu_profile_for_freq(freq_hz);
  }
  return s_radio_ready ? 0 : -1;
}

static void cancel_rf_op(void)
{
  s_op_kind = OP_NONE;
  s_data_tx = 0;
  s_op_retry_at = 0;
  s_data_done_pending = false;
  s_cmd = CMD_NONE;
  s_abort_keep_error = ERROR_NONE;
  s_done_cmd = 0;
  s_rx_active = false;
  s_test_remaining = 0u;
  s_test_win_pos = 0u;
  s_test_win_count = 0u;
}

static void clear_transfer(void)
{
  s_queue_count = 0;
  s_accepted = s_confirmed = s_total = 0;
  s_power_synced = false;
  s_fast = false;
  s_ack_ext_len = 0;
  cancel_rf_op();
  gdfu_proxy_abort(&s_state);
}

static bool op_arm(bool fast_tx)
{
  s_rx_active = false;
  gdfu_frame_t tx;
  memset(&tx, 0, sizeof(tx));
  tx.type = (gdfu_packet_type_t)s_op_type;
  tx.profile = (gdfu_profile_id_t)s_profile;
  tx.flags = s_op_flags;
  tx.target_id = s_state.selected_target;
  tx.session_id = s_state.session_id;
  tx.sequence = s_op_seq;
  tx.offset = s_op_offset;
  tx.length = s_op_len;
  if (s_op_len > 0u) memcpy(tx.payload, s_op_payload, s_op_len);
  size_t frame_len = 0;
  if (!gdfu_frame_encode(&tx, s_op_frame, sizeof(s_op_frame), &frame_len)) return false;
  if (gdfu_radio_tx_start_ex(s_op_frame, frame_len, fast_tx) != GDFU_RADIO_DONE) return false;
  s_op_stage = STAGE_TX;
  s_op_deadline = s_now + s_op_timeout_ms;
  return true;
}

static bool send_frame(uint8_t type, const uint8_t *payload, uint16_t length, uint32_t timeout_ms, uint8_t max_tx)
{
  if (s_op_kind != OP_NONE || (s_op_retry_at != 0 && !elapsed(s_op_retry_at))) return false;
  s_op_kind = (type == GDFU_PKT_DATA) ? OP_DATA : OP_CONTROL;
  s_op_type = type;
  s_op_len = (payload != NULL) ? length : 0;
  if (s_op_len > 0u) memcpy(s_op_payload, payload, s_op_len);
  s_op_seq = s_state.next_sequence;
  s_op_offset = s_state.confirmed_offset;
  s_op_flags = 0;
  s_ack_caps = 0;
  s_ack_ext_len = 0;
  s_op_timeout_ms = timeout_ms;
  s_op_max = max_tx;
  s_op_attempt = 1;
  if (!op_arm(false))
  {
    s_op_kind = OP_NONE;
    return false;
  }
  return true;
}

static void load_test_frame(void)
{
  uint8_t const i = s_test_win_pos++;
  bool const more = (i + 1u) < s_test_win_count;
  s_op_seq = s_state.next_sequence + i;
  s_op_offset = 0u;
  s_op_flags = more ? GDFU_FLAG_MORE : 0u;
  s_op_len = GDFU_MAX_PAYLOAD;
  s_op_payload[0] = 0x01u;
  for (uint16_t k = 1u; k < GDFU_MAX_PAYLOAD; ++k)
  {
    s_op_payload[k] = (uint8_t)((s_op_seq + k) & 0xFFu);
  }
}

static bool start_test_window(void)
{
  if (s_op_kind != OP_NONE || s_test_remaining == 0u) return false;
  s_op_kind = OP_CONTROL;
  s_op_type = GDFU_PKT_TEST;
  s_op_timeout_ms = GDFU_DATA_RETRY_TIMEOUT_MS;
  s_op_max = GDFU_MAX_RETRIES;
  s_op_attempt = 1u;
  s_test_win_pos = 0u;
  s_test_win_count = (s_test_remaining > GDFU_WINDOW_FRAMES)
                         ? (uint8_t)GDFU_WINDOW_FRAMES
                         : (uint8_t)s_test_remaining;
  s_ack_caps = 0;
  load_test_frame();
  if (!op_arm(true))
  {
    s_op_kind = OP_NONE;
    return false;
  }
  return true;
}

static void load_burst_frame(void)
{
  uint8_t const i = s_burst_next++;
  uint32_t offset = s_state.confirmed_offset;
  for (uint8_t k = 0; k < i; ++k) offset += s_queue[k].length;
  bool const more = s_fast && offset != 0u && i + 1u < s_queue_count && i + 1u < GDFU_WINDOW_FRAMES;
  s_op_seq = s_burst_seq + i;
  s_op_offset = offset;
  s_op_flags = more ? GDFU_FLAG_MORE : 0u;
  s_op_len = s_queue[i].length;
  memcpy(s_op_payload, s_queue[i].data, s_op_len);
}

static bool start_data_burst(void)
{
  if (s_op_kind != OP_NONE) return false;
  s_op_kind = OP_DATA;
  s_op_type = GDFU_PKT_DATA;
  s_op_timeout_ms = GDFU_DATA_RETRY_TIMEOUT_MS;
  s_burst_seq = s_state.next_sequence;
  s_burst_next = 0;
  s_ack_caps = 0;
  load_burst_frame();
  s_data_tx++;
  if (!op_arm(s_fast))
  {
    s_op_kind = OP_NONE;
    return false;
  }
  return true;
}

static void op_finish(bool ok)
{
  op_kind_t kind = s_op_kind;
  s_op_kind = OP_NONE;
  if (kind == OP_CONTROL)
  {
    s_done_cmd = s_op_type;
    s_done_ok = ok;
  }
  else if (kind == OP_DATA)
  {
    s_data_done_ok = ok;
    s_data_done_pending = true;
  }
}

static void op_fail_attempt(void)
{
  s_error_count++;
  if (s_op_kind == OP_DATA)
  {
    if (s_data_tx < GDFU_DATA_MAX_TX)
    {
      s_data_tx++;
      s_op_flags = 0;
      if (!op_arm(s_fast)) op_finish(false);
      return;
    }
    s_data_tx = 0;
    gdfu_proxy_note_retx(&s_state);
    op_finish(false);
    return;
  }
  if (s_op_attempt < s_op_max)
  {
    s_op_attempt++;
    if (s_op_type == GDFU_PKT_START)
    {
      gdfu_proxy_on_peer_traffic(&s_state, s_now);
      s_op_retry_at = s_now + START_RETRY_BACKOFF_MS;
      s_op_stage = STAGE_RETRY;
      return;
    }
    if (s_op_type == GDFU_PKT_TEST && s_test_win_count > 0u)
    {
      s_op_flags = 0u;
      if (!op_arm(true)) op_finish(false);
      return;
    }
    if (!op_arm(false)) op_finish(false);
    return;
  }
  gdfu_proxy_note_retx(&s_state);
  op_finish(false);
}

static void abort_session_over_rf(uint8_t error)
{
  cancel_rf_op();
  if (send_frame(GDFU_PKT_ABORT, NULL, 0, GDFU_CONTROL_TIMEOUT_MS, 1))
  {
    s_abort_keep_error = error;
    s_cmd = CMD_ABORT_WAIT;
    return;
  }
  clear_transfer();
  s_state.last_error = error;
  publish_status(error == ERROR_NONE ? GDFU_PROXY_STATUS_IDLE : GDFU_PROXY_STATUS_ERROR);
}

static void service_rf_op(void)
{
  if (s_op_kind == OP_NONE) return;

  if (s_op_stage == STAGE_RETRY)
  {
    if (!elapsed(s_op_retry_at)) return;
    s_op_retry_at = 0;
    if (!op_arm(false))
    {
      op_finish(false);
      return;
    }
  }

  if (s_op_stage == STAGE_TX)
  {
    int r = gdfu_radio_tx_poll();
    if (r == GDFU_RADIO_PENDING)
    {
      if (!elapsed(s_op_deadline)) return;
      op_fail_attempt();
      return;
    }
    if (r == GDFU_RADIO_DONE && (s_op_flags & GDFU_FLAG_MORE) != 0u)
    {
      if (s_op_kind == OP_DATA)
      {
        load_burst_frame();
        if (!op_arm(s_fast)) op_fail_attempt();
      }
      else
      {
        load_test_frame();
        if (!op_arm(true)) op_fail_attempt();
      }
      return;
    }
    if (r != GDFU_RADIO_DONE || gdfu_radio_rx_start() != GDFU_RADIO_DONE)
    {
      op_fail_attempt();
      return;
    }
    s_op_stage = STAGE_ACK;
    s_op_deadline = s_now + s_op_timeout_ms;
    return;
  }

  uint8_t rx_buf[GDFU_MAX_FRAME_SIZE];
  size_t rx_len = 0;
  int8_t rssi = 0;
  int r = gdfu_radio_rx_poll(rx_buf, sizeof(rx_buf), &rx_len, &rssi);
  if (r == GDFU_RADIO_ERROR)
  {
    s_op_deadline = s_now;
  }
  else if (r == GDFU_RADIO_DONE)
  {
    gdfu_frame_t rx;
    if (gdfu_frame_decode(rx_buf, rx_len, &rx) && rx.target_id == s_state.selected_target &&
        rx.session_id == s_state.session_id && rx.sequence == s_op_seq)
    {
      s_last_ack_rssi = rssi < 0 ? rssi : -1;
      if (rx.type == GDFU_PKT_ACK)
      {
        s_state.next_sequence = s_op_seq + 1u;
        if (s_op_kind == OP_DATA)
        {
          s_state.next_sequence = s_op_seq;
          gdfu_proxy_on_ack(&s_state, rx.session_id, rx.sequence, rx.offset, s_now);
        }
        s_ack_caps = rx.length > 0u ? rx.payload[0] : 0u;
        s_ack_ext_len = (rx.length > GDFU_PROXY_STATUS_EXT_MAX)
                            ? (uint8_t)GDFU_PROXY_STATUS_EXT_MAX
                            : (uint8_t)rx.length;
        if (s_ack_ext_len > 0u)
        {
          memcpy(s_ack_ext, rx.payload, s_ack_ext_len);
        }
        op_finish(true);
        return;
      }
      if (rx.type == GDFU_PKT_NACK)
      {
        s_error_count++;
        gdfu_proxy_on_nack(&s_state, (uint8_t)rx.offset);
        op_finish(false);
        return;
      }
    }
    if (gdfu_radio_rx_start() != GDFU_RADIO_DONE) s_op_deadline = s_now;
  }

  if (s_op_kind != OP_NONE && elapsed(s_op_deadline))
  {
    op_fail_attempt();
    if (s_op_kind != OP_NONE && s_op_stage == STAGE_TX) service_rf_op();
  }
}

static void publish_discovery(void)
{
  s_last_discovery_ms = s_now;
  ble_proxy_notify(GDFU_CHAR_DISCOVERY);
}

static void service_radio(void)
{
  if (!s_radio_ready) return;

  if (s_state.phase == GDFU_PROXY_STREAMING && gdfu_proxy_session_expired(&s_state, s_now))
  {
    s_state.last_error = ERROR_SESSION;
    publish_status(GDFU_PROXY_STATUS_ERROR);
    clear_transfer();
    return;
  }

  if (s_op_kind != OP_NONE || s_data_done_pending)
  {
    service_rf_op();
    if (s_data_done_pending)
    {
      s_data_done_pending = false;
      if (s_data_done_ok)
      {
        uint32_t const start = s_burst_offset;
        uint32_t end = start;
        uint8_t done = 0;
        while (done < s_burst_next && end + s_queue[done].length <= s_state.confirmed_offset)
        {
          end += s_queue[done++].length;
        }
        if (end != s_state.confirmed_offset)
        {
          abort_session_over_rf(ERROR_RADIO);
          return;
        }
        if (done > 0u)
        {
          s_data_tx = 0;
          s_confirmed += end - start;
          memmove(&s_queue[0], &s_queue[done], (s_queue_count - done) * sizeof(chunk_t));
          s_queue_count -= done;
          publish_status(s_queue_count == GDFU_PROXY_QUEUE_CHUNKS
                             ? GDFU_PROXY_STATUS_BUSY
                             : GDFU_PROXY_STATUS_STREAMING);
        }
        else if (s_data_tx >= GDFU_DATA_MAX_TX)
        {
          s_data_tx = 0;
          gdfu_proxy_note_retx(&s_state);
          s_state.last_error = ERROR_RADIO;
          publish_status(GDFU_PROXY_STATUS_ERROR);
        }
      }
      else
      {
        if (s_state.last_error == ERROR_NONE) s_state.last_error = ERROR_RADIO;
        publish_status(GDFU_PROXY_STATUS_ERROR);
      }
    }
    return;
  }

  if (s_cmd != CMD_NONE) return;

  if (s_queue_count > 0)
  {
    s_burst_offset = s_state.confirmed_offset;
    if (start_data_burst())
    {
      service_rf_op();
      return;
    }
  }

  if (!s_rx_active)
  {
    s_rx_active = gdfu_radio_rx_start() == GDFU_RADIO_DONE;
    return;
  }
  uint8_t rx_buf[GDFU_MAX_FRAME_SIZE];
  size_t rx_len = 0;
  int8_t rssi = 0;
  int r = gdfu_radio_rx_poll(rx_buf, sizeof(rx_buf), &rx_len, &rssi);
  if (r == GDFU_RADIO_PENDING) return;
  s_rx_active = false;
  if (r != GDFU_RADIO_DONE) return;

  gdfu_frame_t bcn;
  if (gdfu_frame_decode(rx_buf, rx_len, &bcn) && bcn.type == GDFU_PKT_BEACON)
  {
    uint8_t const board = bcn.length > 0u ? bcn.payload[0] : 0u;
    uint8_t const caps = bcn.length > 1u ? bcn.payload[1] : 0u;
    const uint8_t *nonce = (bcn.length >= 2u + GDFU_PROXY_NONCE_LEN) ? &bcn.payload[2] : NULL;
    size_t const nonce_len = (nonce != NULL) ? GDFU_PROXY_NONCE_LEN : 0u;
    gdfu_proxy_on_beacon(&s_state, bcn.target_id, bcn.profile, board, caps,
                         nonce, nonce_len, rssi, s_now);
    publish_discovery();
  }
  s_rx_active = gdfu_radio_rx_start() == GDFU_RADIO_DONE;
}

static void service_command_chain(void)
{
  if (s_cmd != CMD_NONE && s_done_cmd != 0)
  {
    bool ok = s_done_ok;
    s_done_cmd = 0;
    switch (s_cmd)
    {
      case CMD_START_WAIT:
        if (ok)
        {
          uint8_t const power[2] = { s_tx_power, GDFU_CAP_FAST_LINK };
          bool const offer = (gdfu_proxy_target_caps(&s_state) & GDFU_CAP_FAST_LINK) != 0u;
          if (send_frame(GDFU_PKT_SET_TX_POWER, power, offer ? 2u : 1u,
                         GDFU_CONTROL_TIMEOUT_MS, GDFU_MAX_RETRIES))
          {
            s_cmd = CMD_SETPOWER_WAIT;
          }
          else
          {
            abort_session_over_rf(ERROR_RADIO);
          }
        }
        else
        {
          uint8_t error = s_state.last_error;
          clear_transfer();
          s_state.last_error = (error == ERROR_NONE) ? ERROR_RADIO : error;
          publish_status(GDFU_PROXY_STATUS_ERROR);
          s_cmd = CMD_NONE;
        }
        break;
      case CMD_SETPOWER_WAIT:
        s_cmd = CMD_NONE;
        if (ok)
        {
          s_power_synced = true;
          s_fast = (s_ack_caps & GDFU_CAP_FAST_LINK) != 0u;
          publish_status(GDFU_PROXY_STATUS_STREAMING);
        }
        else
        {
          uint8_t error = s_state.last_error;
          abort_session_over_rf(error == ERROR_NONE ? ERROR_RADIO : error);
        }
        break;
      case CMD_ABORT_WAIT:
      {
        s_cmd = CMD_NONE;
        uint8_t error = s_abort_keep_error;
        clear_transfer();
        s_state.last_error = error;
        publish_status(error == ERROR_NONE ? GDFU_PROXY_STATUS_IDLE : GDFU_PROXY_STATUS_ERROR);
        break;
      }
      case CMD_FINISH_WAIT:
        s_cmd = CMD_NONE;
        if (ok)
        {
          clear_transfer();
          publish_status(GDFU_PROXY_STATUS_IDLE);
        }
        else
        {
          if (s_state.last_error == ERROR_NONE) s_state.last_error = ERROR_RADIO;
          publish_status(GDFU_PROXY_STATUS_ERROR);
        }
        break;
      case CMD_TEST_WAIT:
        if (ok && s_test_remaining > s_test_win_count)
        {
          s_test_remaining -= s_test_win_count;
          s_test_win_count = 0u;
          if (!start_test_window())
          {
            s_cmd = CMD_NONE;
            s_test_remaining = 0u;
            s_state.last_error = ERROR_RADIO;
            publish_status(GDFU_PROXY_STATUS_ERROR);
          }
        }
        else
        {
          s_cmd = CMD_NONE;
          s_test_remaining = 0u;
          s_test_win_count = 0u;
          if (ok)
          {
            s_state.last_error = ERROR_NONE;
            publish_status(GDFU_PROXY_STATUS_IDLE);
          }
          else
          {
            if (s_state.last_error == ERROR_NONE) s_state.last_error = ERROR_RADIO;
            publish_status(GDFU_PROXY_STATUS_ERROR);
          }
        }
        break;
      case CMD_EXIT_WAIT:
        s_cmd = CMD_NONE;
        if (ok)
        {
          clear_transfer();
          publish_status(GDFU_PROXY_STATUS_IDLE);
        }
        else
        {
          if (s_state.last_error == ERROR_NONE) s_state.last_error = ERROR_RADIO;
          publish_status(GDFU_PROXY_STATUS_ERROR);
        }
        break;
      case CMD_NONE:
        break;
    }
  }

  uint8_t cmd = s_pending_cmd;
  if (cmd == GDFU_PROXY_CMD_ABORT && s_cmd != CMD_NONE)
  {
    s_pending_cmd = 0;
    bool target_may_hold_session = (s_cmd == CMD_START_WAIT || s_cmd == CMD_SETPOWER_WAIT);
    s_cmd = CMD_NONE;
    s_done_cmd = 0;
    s_test_remaining = 0u;
    if (target_may_hold_session)
    {
      abort_session_over_rf(ERROR_NONE);
    }
    else
    {
      clear_transfer();
      publish_status(GDFU_PROXY_STATUS_IDLE);
    }
    return;
  }
  if (cmd == 0 || s_cmd != CMD_NONE) return;
  s_pending_cmd = 0;

  switch (cmd)
  {
    case GDFU_PROXY_CMD_START_DFU:
    {
      s_error_count = 0;
      s_last_ack_rssi = 0;
      s_ack_ext_len = 0;
      s_total = 0;
      if (s_pending_len >= 16u)
      {
        for (int field = 4; field < 16; field += 4)
        {
          s_total += (uint32_t)s_pending_payload[field] |
                     ((uint32_t)s_pending_payload[field + 1] << 8) |
                     ((uint32_t)s_pending_payload[field + 2] << 16) |
                     ((uint32_t)s_pending_payload[field + 3] << 24);
        }
      }
      static const uint8_t default_start[16] = { 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0, 0, 0 };
      const uint8_t *start = s_pending_len > 0u ? s_pending_payload : default_start;
      uint16_t start_len = s_pending_len > 0u ? s_pending_len : (uint16_t)sizeof(default_start);
      uint64_t sid = gdfu_proxy_random_u64();
      if (sid == 0u) sid = 1u;
      if (gdfu_proxy_start_session(&s_state, sid, s_now))
      {
        if (send_frame(GDFU_PKT_START, start, start_len, START_ACK_TIMEOUT_MS, GDFU_MAX_RETRIES))
        {
          s_cmd = CMD_START_WAIT;
        }
        else
        {
          s_state.last_error = ERROR_RADIO;
          publish_status(GDFU_PROXY_STATUS_ERROR);
        }
      }
      else
      {
        s_state.last_error = ERROR_TARGET;
        publish_status(GDFU_PROXY_STATUS_ERROR);
      }
      break;
    }
    case GDFU_PROXY_CMD_ABORT:
      if (s_state.phase != GDFU_PROXY_IDLE) cancel_rf_op();
      if (s_state.phase != GDFU_PROXY_IDLE && send_frame(GDFU_PKT_ABORT, NULL, 0, GDFU_CONTROL_TIMEOUT_MS, 1))
      {
        s_cmd = CMD_ABORT_WAIT;
      }
      else
      {
        clear_transfer();
        publish_status(GDFU_PROXY_STATUS_IDLE);
      }
      break;
    case GDFU_PROXY_CMD_RESET_RADIO:
      reinit_radio_ex(s_freq_hz, s_rf_mode);
      clear_transfer();
      publish_status(s_radio_ready ? GDFU_PROXY_STATUS_IDLE : GDFU_PROXY_STATUS_ERROR);
      break;
    case GDFU_PROXY_CMD_FINISH_DFU:
      if (send_frame(GDFU_PKT_FINISH, NULL, 0, GDFU_FINISH_ACK_TIMEOUT_MS, GDFU_MAX_RETRIES))
      {
        s_cmd = CMD_FINISH_WAIT;
      }
      else
      {
        s_state.last_error = ERROR_RADIO;
        publish_status(GDFU_PROXY_STATUS_ERROR);
      }
      break;
    case GDFU_PROXY_CMD_TEST:
      if (s_state.phase != GDFU_PROXY_SELECTED || s_pending_len < 1u)
      {
        s_state.last_error = ERROR_TARGET;
        publish_status(GDFU_PROXY_STATUS_ERROR);
        break;
      }
      s_error_count = 0;
      s_last_ack_rssi = 0;
      s_ack_ext_len = 0;
      if (s_pending_payload[0] == 0x00u)
      {
        uint64_t sid = gdfu_proxy_random_u64();
        if (sid == 0u) sid = 1u;
        s_state.session_id = sid;
        s_state.next_sequence = 0u;
        s_state.last_error = ERROR_NONE;
        s_test_remaining = 0u;
        s_test_win_count = 0u;
        if (send_frame(GDFU_PKT_TEST, s_pending_payload, s_pending_len,
                       GDFU_CONTROL_TIMEOUT_MS, GDFU_MAX_RETRIES))
        {
          s_cmd = CMD_TEST_WAIT;
        }
        else
        {
          s_state.last_error = ERROR_RADIO;
          publish_status(GDFU_PROXY_STATUS_ERROR);
        }
      }
      else if (s_pending_payload[0] == 0x01u)
      {
        if (s_state.session_id == 0u)
        {
          s_state.last_error = ERROR_SESSION;
          publish_status(GDFU_PROXY_STATUS_ERROR);
          break;
        }
        if (s_pending_len == 2u)
        {
          uint8_t cnt = s_pending_payload[1];
          if (cnt == 0u) cnt = 1u;
          if (cnt > 64u) cnt = 64u;
          s_test_remaining = cnt;
          if (start_test_window())
          {
            s_cmd = CMD_TEST_WAIT;
          }
          else
          {
            s_test_remaining = 0u;
            s_state.last_error = ERROR_RADIO;
            publish_status(GDFU_PROXY_STATUS_ERROR);
          }
        }
        else
        {
          s_test_remaining = 0u;
          s_test_win_count = 0u;
          if (send_frame(GDFU_PKT_TEST, s_pending_payload, s_pending_len,
                         GDFU_CONTROL_TIMEOUT_MS, GDFU_MAX_RETRIES))
          {
            s_cmd = CMD_TEST_WAIT;
          }
          else
          {
            s_state.last_error = ERROR_RADIO;
            publish_status(GDFU_PROXY_STATUS_ERROR);
          }
        }
      }
      else
      {
        s_state.last_error = ERROR_MALFORMED;
        publish_status(GDFU_PROXY_STATUS_ERROR);
      }
      break;
    case GDFU_PROXY_CMD_EXIT_DFU:
      if (s_state.phase != GDFU_PROXY_SELECTED || s_pending_len != 16u)
      {
        s_state.last_error = (s_state.phase != GDFU_PROXY_SELECTED) ? ERROR_TARGET : ERROR_MALFORMED;
        publish_status(GDFU_PROXY_STATUS_ERROR);
        break;
      }
      {
        uint64_t sid = gdfu_proxy_random_u64();
        if (sid == 0u) sid = 1u;
        s_state.session_id = sid;
        s_state.next_sequence = 0u;
        s_state.last_error = ERROR_NONE;
        s_ack_ext_len = 0;
        if (send_frame(GDFU_PKT_EXIT, s_pending_payload, s_pending_len,
                       GDFU_CONTROL_TIMEOUT_MS, GDFU_MAX_RETRIES))
        {
          s_cmd = CMD_EXIT_WAIT;
        }
        else
        {
          s_state.last_error = ERROR_RADIO;
          publish_status(GDFU_PROXY_STATUS_ERROR);
        }
      }
      break;
    default:
      break;
  }
}

void gdfu_proxy_start(void)
{
  gdfu_proxy_init(&s_state);
  s_queue_count = 0;
  s_accepted = s_confirmed = s_total = 0;
  memset(s_status, 0, sizeof(s_status));
  s_status[0] = GDFU_PROXY_STATUS_IDLE;
  s_last_ack_rssi = 0;
  s_ack_ext_len = 0;
  s_error_count = 0;
  s_power_synced = false;
  s_fast = false;
  s_data_tx = 0;
  s_pending_cmd = 0;
  s_cmd = CMD_NONE;
  s_abort_on_disconnect = false;
  s_op_kind = OP_NONE;
  s_op_retry_at = 0;
  s_done_cmd = 0;
  s_data_done_pending = false;
  s_test_remaining = 0u;
  s_test_win_pos = 0u;
  s_test_win_count = 0u;
  s_tx_power = GDFU_DEFAULT_TX_POWER_DBM;
  reinit_radio_ex(GDFU_FREQUENCY_HZ, GDFU_RF_MODE_NARROW);
}

void gdfu_proxy_poll(uint32_t now_ms)
{
  gdfu_port_wdt_feed();
  s_now = now_ms;

  if ((uint32_t)(s_now - s_last_discovery_ms) >= DISCOVERY_REPUBLISH_MS) publish_discovery();

  if (s_abort_on_disconnect)
  {
    s_abort_on_disconnect = false;
    cancel_rf_op();
    if (send_frame(GDFU_PKT_ABORT, NULL, 0, GDFU_CONTROL_TIMEOUT_MS, GDFU_MAX_RETRIES))
    {
      s_cmd = CMD_ABORT_WAIT;
    }
    else
    {
      clear_transfer();
    }
  }

  service_command_chain();
  service_radio();
  if (s_done_cmd != 0) service_command_chain();
}

void gdfu_proxy_disconnect(void)
{
  s_last_ack_rssi = 0;
  s_ack_ext_len = 0;
  s_pending_cmd = 0;
  s_abort_on_disconnect = (s_state.phase == GDFU_PROXY_STREAMING);
  if (!s_abort_on_disconnect) clear_transfer();
}

static bool radio_config_busy(void)
{
  return s_pending_cmd != 0 || s_cmd != CMD_NONE || s_state.phase == GDFU_PROXY_STREAMING;
}

static void write_command(const uint8_t *data, size_t length)
{
  if (length == 0u) return;
  uint8_t cmd = data[0];
  if (s_pending_cmd != 0 || (s_cmd != CMD_NONE && cmd != GDFU_PROXY_CMD_ABORT))
  {
    publish_status(GDFU_PROXY_STATUS_BUSY);
    return;
  }
  if ((cmd == GDFU_PROXY_CMD_START_DFU || cmd == GDFU_PROXY_CMD_TEST || cmd == GDFU_PROXY_CMD_EXIT_DFU) &&
      (length - 1u) > GDFU_MAX_PAYLOAD)
  {
    s_state.last_error = ERROR_MALFORMED;
    publish_status(GDFU_PROXY_STATUS_ERROR);
    return;
  }
  switch (cmd)
  {
    case GDFU_PROXY_CMD_SELECT_TARGET:
    {
      if (length < 5u) return;
      uint32_t tid = get_u32(&data[1]);
      s_state.last_error = ERROR_NONE;
      s_ack_ext_len = 0;
      if (gdfu_proxy_select_target(&s_state, tid, s_now))
      {
        s_last_ack_rssi = 0;
        publish_status(GDFU_PROXY_STATUS_IDLE);
      }
      else
      {
        s_state.last_error = ERROR_TARGET;
        publish_status(GDFU_PROXY_STATUS_ERROR);
      }
      break;
    }
    case GDFU_PROXY_CMD_START_DFU:
    case GDFU_PROXY_CMD_TEST:
    case GDFU_PROXY_CMD_EXIT_DFU:
      s_pending_len = (uint16_t)(length - 1u);
      if (s_pending_len > 0u) memcpy(s_pending_payload, &data[1], s_pending_len);
      s_pending_cmd = cmd;
      publish_status(GDFU_PROXY_STATUS_BUSY);
      break;
    case GDFU_PROXY_CMD_ABORT:
      s_pending_cmd = cmd;
      publish_status(GDFU_PROXY_STATUS_BUSY);
      break;
    case GDFU_PROXY_CMD_RESET_RADIO:
    case GDFU_PROXY_CMD_FINISH_DFU:
      s_pending_cmd = cmd;
      break;
    default:
      break;
  }
}

static void write_data(const uint8_t *data, size_t length)
{
  if (length == 0u) return;
  bool rejected = length > GDFU_MAX_PAYLOAD || s_queue_count >= GDFU_PROXY_QUEUE_CHUNKS;
  bool held = s_state.phase != GDFU_PROXY_STREAMING || !s_power_synced;
  if (rejected)
  {
    s_state.last_error = ERROR_RADIO;
    publish_status(GDFU_PROXY_STATUS_BUSY);
    return;
  }
  if (held) return;
  chunk_t *c = &s_queue[s_queue_count++];
  c->length = (uint16_t)length;
  memcpy(c->data, data, length);
  s_accepted += (uint32_t)length;
  publish_status(s_queue_count == GDFU_PROXY_QUEUE_CHUNKS ? GDFU_PROXY_STATUS_BUSY : GDFU_PROXY_STATUS_STREAMING);
}

static void write_radio_config(const uint8_t *data, size_t length)
{
  if (length == 0u) return;
  if (radio_config_busy())
  {
    ble_proxy_notify(GDFU_CHAR_RADIO_CONFIG);
    publish_status(GDFU_PROXY_STATUS_BUSY);
    return;
  }

  uint32_t freq_hz = 0u;
  uint8_t rf_mode = GDFU_RF_MODE_NARROW;
  if (length == 1u)
  {
    if (!gdfu_profile_valid(data[0]))
    {
      s_state.last_error = ERROR_PROFILE;
      publish_status(GDFU_PROXY_STATUS_ERROR);
      return;
    }
    freq_hz = gdfu_profile_frequency_hz(data[0]);
  }
  else if (length == 6u)
  {
    uint8_t const prof = data[0];
    if (prof != GDFU_PROFILE_ID_CUSTOM && !gdfu_profile_valid(prof))
    {
      s_state.last_error = ERROR_PROFILE;
      publish_status(GDFU_PROXY_STATUS_ERROR);
      return;
    }
    freq_hz = get_u32(&data[1]);
    rf_mode = data[5];
    if (freq_hz < 150000000u || freq_hz > 960000000u || !gdfu_rf_mode_valid(rf_mode))
    {
      s_state.last_error = ERROR_PROFILE;
      publish_status(GDFU_PROXY_STATUS_ERROR);
      return;
    }
  }
  else
  {
    s_state.last_error = ERROR_MALFORMED;
    publish_status(GDFU_PROXY_STATUS_ERROR);
    return;
  }

  if (reinit_radio_ex(freq_hz, rf_mode) == 0)
  {
    ble_proxy_notify(GDFU_CHAR_RADIO_CONFIG);
    return;
  }
  s_state.last_error = ERROR_RADIO;
  publish_status(GDFU_PROXY_STATUS_ERROR);
}

static void write_tx_power(const uint8_t *data, size_t length)
{
  if (radio_config_busy())
  {
    ble_proxy_notify(GDFU_CHAR_TX_POWER);
    publish_status(GDFU_PROXY_STATUS_BUSY);
    return;
  }
  if (length != 1u || !gdfu_tx_power_valid(data[0]))
  {
    ble_proxy_notify(GDFU_CHAR_TX_POWER);
    s_state.last_error = ERROR_PROFILE;
    publish_status(GDFU_PROXY_STATUS_ERROR);
    return;
  }
  uint8_t old = s_tx_power;
  s_tx_power = data[0];
  if (reinit_radio_ex(s_freq_hz, s_rf_mode) == 0)
  {
    ble_proxy_notify(GDFU_CHAR_TX_POWER);
    return;
  }
  s_tx_power = old;
  reinit_radio_ex(s_freq_hz, s_rf_mode);
  ble_proxy_notify(GDFU_CHAR_TX_POWER);
  s_state.last_error = ERROR_RADIO;
  publish_status(GDFU_PROXY_STATUS_ERROR);
}

void gdfu_proxy_write(uint16_t characteristic, const uint8_t *data, size_t length)
{
  switch (characteristic)
  {
    case GDFU_CHAR_COMMAND:      write_command(data, length); break;
    case GDFU_CHAR_DATA_STREAM:  write_data(data, length); break;
    case GDFU_CHAR_RADIO_CONFIG: write_radio_config(data, length); break;
    case GDFU_CHAR_TX_POWER:     write_tx_power(data, length); break;
    default: break;
  }
}

static size_t read_discovery(uint8_t *out, size_t cap)
{
  if (cap < 1u) return 0u;
  size_t idxs[GDFU_PROXY_DISCOVERY_CAPACITY];
  uint8_t live = 0u;
  for (size_t i = 0u; i < s_state.beacon_count; ++i)
  {
    uint32_t age = s_now - s_state.beacons[i].last_seen_ms;
    if (age > GDFU_PROXY_DISCOVERY_TTL_MS) continue;
    if (1u + (size_t)(live + 1u) * 18u > cap) break;
    idxs[live++] = i;
  }
  out[0] = live;
  size_t boards_off = 1u + (size_t)live * 8u;
  size_t ext_off = 1u + (size_t)live * 9u;
  for (uint8_t j = 0u; j < live; ++j)
  {
    const gdfu_proxy_beacon_t *b = &s_state.beacons[idxs[j]];
    size_t off = 1u + (size_t)j * 8u;
    uint16_t ttl_s = (uint16_t)((GDFU_PROXY_DISCOVERY_TTL_MS - (s_now - b->last_seen_ms)) / 1000u);
    put_u32(&out[off], b->target_id);
    out[off + 4] = b->profile;
    out[off + 5] = (uint8_t)b->rssi;
    out[off + 6] = (uint8_t)(ttl_s >> 8);
    out[off + 7] = (uint8_t)ttl_s;
    out[boards_off + j] = b->board;
    out[ext_off + j * 9u] = b->caps;
    memcpy(&out[ext_off + j * 9u + 1u], b->nonce, GDFU_PROXY_NONCE_LEN);
  }
  return 1u + (size_t)live * 18u;
}

static uint32_t version_part(const char **p)
{
  uint32_t v = 0;
  while (**p >= '0' && **p <= '9') v = v * 10u + (uint32_t)(*(*p)++ - '0');
  if (**p == '.') (*p)++;
  return v;
}

size_t gdfu_proxy_read(uint16_t characteristic, uint8_t *out, size_t cap)
{
  switch (characteristic)
  {
    case GDFU_CHAR_VERSION_CAPS:
    {
      if (cap < 8u) return 0u;
      const char *v = UF2_VERSION_BASE;
      while (*v && (*v < '0' || *v > '9')) v++;
      uint32_t a = version_part(&v), b = version_part(&v), c = version_part(&v);
      out[0] = GDFU_PROTOCOL_VERSION;
      out[1] = (uint8_t)a;
      out[2] = (uint8_t)b;
      out[3] = (uint8_t)c;
      out[4] = GDFU_CAP_FAST_LINK | GDFU_CAP_AUTH | GDFU_CAP_TEST;
      out[5] = 0x0Fu; // profiles 1..3 + custom
      out[6] = 0x03u; // NARROW + WIDE
      out[7] = GDFU_MAX_PAYLOAD;
      return 8u;
    }
    case GDFU_CHAR_RELEASE_VERSION:
    {
      size_t n = strlen(UF2_VERSION_BASE);
      if (n > cap) n = cap;
      memcpy(out, UF2_VERSION_BASE, n);
      return n;
    }
    case GDFU_CHAR_RADIO_CONFIG:
    {
      if (cap < GDFU_PROXY_RADIO_CFG_LEN) return 0u;
      uint32_t br = (s_rf_mode == GDFU_RF_MODE_WIDE) ? GDFU_BITRATE_WIDE_BPS : GDFU_BITRATE_NARROW_BPS;
      uint32_t dev = (s_rf_mode == GDFU_RF_MODE_WIDE) ? GDFU_DEVIATION_WIDE_HZ : GDFU_DEVIATION_NARROW_HZ;
      uint32_t bw = gdfu_rx_bandwidth_hz(s_rf_mode);
      out[0] = s_profile;
      put_u32(&out[1], s_freq_hz);
      out[5] = s_tx_power;
      put_u32(&out[6], br);
      put_u32(&out[10], dev);
      put_u32(&out[14], bw);
      out[18] = s_rf_mode;
      return GDFU_PROXY_RADIO_CFG_LEN;
    }
    case GDFU_CHAR_TX_POWER:
      if (cap < 1u) return 0u;
      out[0] = s_tx_power;
      return 1u;
    case GDFU_CHAR_DISCOVERY:
      return read_discovery(out, cap);
    case GDFU_CHAR_STATUS:
    {
      size_t len = GDFU_PROXY_STATUS_BASE_LEN + 1u + s_ack_ext_len;
      if (cap < len) return 0u;
      memcpy(out, s_status, len);
      return len;
    }
    default:
      return 0u;
  }
}

void gdfu_proxy_status(gdfu_proxy_status_t *st)
{
  st->status = s_status[0];
  st->last_error = s_status[9];
  st->target_id = s_state.selected_target;
  st->profile = s_profile;
  st->rf_mode = s_rf_mode;
  st->frequency_hz = s_freq_hz;
  st->rx_bandwidth_hz = gdfu_rx_bandwidth_hz(s_rf_mode);
  st->queue_count = s_queue_count;
  st->error_count = s_error_count;
  st->confirmed_bytes = s_confirmed;
  st->total_bytes = s_total;
  st->flashing = (s_state.phase == GDFU_PROXY_STREAMING);
  st->rf_busy = (s_op_kind != OP_NONE);
}
