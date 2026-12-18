/*
 * Copyright (c) 2026 João Brázio (MIT License)
 * Extended for Meshtastic authenticated GFSK DFU, dynamic freq/BW & link test.
 */
#include "dfu_transport_radio.h"

#include <stdbool.h>
#include <string.h>

#include "app_error.h"
#include "boards.h"
#include "bootloader.h"
#include "dfu.h"
#include "dfu_init.h"
#include "dfu_magic.h"
#include "dfu_transport.h"
#include "dfu_types.h"
#include "gdfu_auth.h"
#include "gdfu_frame.h"
#include "gdfu_radio_hal.h"
#include "gdfu_radio_port.h"
#include "gdfu_radio_profile.h"
#include "gdfu_state.h"
#include "nrf_error.h"
#include "nrf_ficr.h"

extern uint32_t board_millis(void);

static gdfu_session_t m_session;
static bool m_done = false;
static bool m_fast = false;
static dfu_start_packet_t m_start_packet;

static gdfu_auth_record_t s_auth;
static bool s_has_auth = false;
static uint8_t s_challenge_nonce[GDFU_AUTH_NONCE_LEN];
static uint8_t s_expected_fw_sha256[GDFU_SHA256_LEN];
static bool s_have_fw_sha256 = false;

static bool s_test_authed = false;
static uint64_t s_test_session_id = 0u;
static uint16_t s_test_rx_count = 0u;
static int32_t s_test_rssi_sum = 0;

static void dfu_cb_handler(uint32_t packet, uint32_t result, uint8_t *p_data)
{
  (void)packet;
  (void)p_data;
  APP_ERROR_CHECK(result);
}

static uint32_t get_target_id(void)
{
  uint32_t mac_lo = NRF_FICR->DEVICEADDR[0];
  return (mac_lo == 0u) ? 0x01020304u : mac_lo;
}

#define GDFU_STR_(x) #x
#define GDFU_STR(x) GDFU_STR_(x)
// Runtime firmware detection scans bootloader flash for "GDFU-RF:".
static const char m_bl_marker[] __attribute__((used)) =
    "GDFU-RF:v1:b" GDFU_STR(GDFU_BOARD_ID);

static bool bootloader_image_compatible(void)
{
  if (m_start_packet.bl_image_size == 0u)
  {
    return true;
  }
  uint8_t const *bl = (uint8_t const *)(DFU_BANK_0_REGION_START + m_start_packet.sd_image_size);
  size_t const len = sizeof(m_bl_marker);
  for (uint32_t i = 0; i + len <= m_start_packet.bl_image_size; i++)
  {
    if ((i & 0xFFFu) == 0u) gdfu_port_wdt_feed();
    if (memcmp(bl + i, m_bl_marker, len) == 0)
    {
      return true;
    }
  }
  return false;
}

static uint32_t validate_start_metadata(const uint8_t *payload, uint16_t len, dfu_start_packet_t *out)
{
  if (len != sizeof(dfu_start_packet_t))
  {
    return NRF_ERROR_INVALID_LENGTH;
  }
  dfu_start_packet_t sp;
  memcpy(&sp, payload, sizeof(sp));

  uint8_t const mode = sp.dfu_update_mode;
  bool const app_only = (mode == DFU_UPDATE_APP);
  bool const sd_bl = (mode != 0u) && ((mode & ~(DFU_UPDATE_SD | DFU_UPDATE_BL)) == 0u);
  if (!app_only && !sd_bl)
  {
    return NRF_ERROR_NOT_SUPPORTED;
  }
  if (mode == DFU_UPDATE_BL)
  {
    return NRF_ERROR_NOT_SUPPORTED;
  }
  if (sp.sd_image_size > DFU_IMAGE_MAX_SIZE_FULL ||
      sp.bl_image_size > DFU_BL_IMAGE_MAX_SIZE ||
      sp.app_image_size > DFU_IMAGE_MAX_SIZE_FULL ||
      (sd_bl && sp.app_image_size != 0u) ||
      ((mode & DFU_UPDATE_SD) != 0u) != (sp.sd_image_size != 0u) ||
      ((mode & DFU_UPDATE_BL) != 0u) != (sp.bl_image_size != 0u))
  {
    return NRF_ERROR_DATA_SIZE;
  }
  uint32_t total = sp.sd_image_size + sp.bl_image_size + sp.app_image_size;
  if (total == 0u || total > DFU_IMAGE_MAX_SIZE_FULL)
  {
    return NRF_ERROR_DATA_SIZE;
  }
  if (out != NULL)
  {
    *out = sp;
  }
  return NRF_SUCCESS;
}

static uint32_t process_start_payload(const uint8_t *payload, uint16_t length)
{
  uint32_t err = validate_start_metadata(payload, length, &m_start_packet);
  if (err != NRF_SUCCESS)
  {
    return err;
  }
  dfu_update_packet_t pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.packet_type = START_PACKET;
  pkt.params.start_packet = &m_start_packet;
  return dfu_start_pkt_handle(&pkt);
}

static uint32_t process_init_payload(const uint8_t *payload, uint16_t length)
{
  uint32_t aligned[(GDFU_MAX_PAYLOAD + 3) / 4];
  memset(aligned, 0, sizeof(aligned));
  memcpy(aligned, payload, length);

  dfu_update_packet_t pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.packet_type = INIT_PACKET;
  pkt.params.data_packet.packet_length = (length + 3) / sizeof(uint32_t);
  pkt.params.data_packet.p_data_packet = aligned;

  uint32_t err = dfu_init_pkt_handle(&pkt);
  if (err != NRF_SUCCESS)
  {
    return err;
  }
  return dfu_init_pkt_complete();
}

static uint32_t process_data_payload(const uint8_t *payload, uint16_t length)
{
  if ((length % sizeof(uint32_t)) != 0u)
  {
    return NRF_ERROR_INVALID_LENGTH;
  }

  uint32_t aligned[(GDFU_MAX_PAYLOAD + 3) / 4];
  memcpy(aligned, payload, length);

  dfu_update_packet_t pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.packet_type = DATA_PACKET;
  pkt.params.data_packet.packet_length = length / sizeof(uint32_t);
  pkt.params.data_packet.p_data_packet = aligned;
  return dfu_data_pkt_handle(&pkt);
}

static void send_reply(const gdfu_frame_t *rx, gdfu_packet_type_t type, uint32_t offset,
                       const uint8_t *payload, uint16_t length, bool fast)
{
  gdfu_frame_t tx;
  memset(&tx, 0, sizeof(tx));
  tx.type = type;
  tx.profile = (gdfu_profile_id_t)gdfu_radio_profile();
  tx.target_id = rx->target_id;
  tx.session_id = rx->session_id;
  tx.sequence = rx->sequence;
  tx.offset = offset;
  tx.length = length;
  if (length > 0u)
  {
    memcpy(tx.payload, payload, length);
  }

  uint8_t raw[GDFU_MAX_FRAME_SIZE];
  size_t len = 0;
  if (gdfu_frame_encode(&tx, raw, sizeof(raw), &len))
  {
    gdfu_radio_send_ex(raw, len, GDFU_DATA_ACK_TIMEOUT_MS, fast);
  }
}

static void send_ack(const gdfu_frame_t *rx, uint32_t confirmed_offset)
{
  send_reply(rx, GDFU_PKT_ACK, confirmed_offset, NULL, 0u, false);
}

static void send_nack(const gdfu_frame_t *rx, gdfu_nack_code_t code)
{
  send_reply(rx, GDFU_PKT_NACK, code, NULL, 0u, false);
}

static uint8_t max_allowed_tx_dbm(void)
{
  if (s_has_auth && gdfu_tx_power_valid(s_auth.max_tx_dbm))
  {
    return s_auth.max_tx_dbm;
  }
  return GDFU_MAX_TX_POWER_DBM;
}

static uint8_t default_tx_dbm(void)
{
  uint8_t cap = max_allowed_tx_dbm();
  return (GDFU_DEFAULT_TX_POWER_DBM <= cap) ? GDFU_DEFAULT_TX_POWER_DBM : cap;
}

static bool verify_start_auth(uint32_t target_id, const gdfu_frame_t *frame)
{
  if (!s_has_auth)
  {
#ifdef GDFU_ALLOW_UNAUTH
    return frame->length == sizeof(dfu_start_packet_t) || frame->length == 64u;
#else
    (void)target_id;
    (void)frame;
    return false;
#endif
  }

  if (frame->length != 64u)
  {
    return false;
  }

  const uint8_t *start_pkt = frame->payload;
  const uint8_t *fw_sha256 = frame->payload + 16u;
  const uint8_t *rx_tag = frame->payload + 48u;

  uint8_t expected_tag[GDFU_AUTH_TAG_LEN];
  gdfu_auth_tag_start(s_auth.auth_key, target_id, s_challenge_nonce,
                      start_pkt, fw_sha256, expected_tag);
  if (!gdfu_ct_memcmp(rx_tag, expected_tag, GDFU_AUTH_TAG_LEN))
  {
    return false;
  }

  if ((s_auth.flags & GDFU_AUTH_FLAG_PIN_HASH) != 0u)
  {
    if (!gdfu_ct_memcmp(s_auth.expected_sha256, fw_sha256, GDFU_SHA256_LEN))
    {
      return false;
    }
  }
  return true;
}

static bool verify_flash_sha256(uint32_t img_len, const uint8_t expected[GDFU_SHA256_LEN])
{
  gdfu_sha256_ctx_t ctx;
  gdfu_sha256_init(&ctx);
  const uint8_t *flash = (const uint8_t *)DFU_BANK_0_REGION_START;
  uint32_t off = 0u;
  while (off < img_len)
  {
    uint32_t chunk = img_len - off;
    if (chunk > 16384u)
    {
      chunk = 16384u;
    }
    gdfu_sha256_update(&ctx, flash + off, chunk);
    off += chunk;
    gdfu_port_wdt_feed();
  }
  uint8_t digest[GDFU_SHA256_LEN];
  gdfu_sha256_final(&ctx, digest);
  return gdfu_ct_memcmp(digest, expected, GDFU_SHA256_LEN);
}

static void finish_ack_window(const gdfu_frame_t *finish, uint32_t confirmed_offset)
{
  uint32_t remaining_ms = GDFU_FINISH_ACK_WINDOW_MS;
  while (remaining_ms > 0u)
  {
    gdfu_port_wdt_feed();
    uint8_t rx_raw[GDFU_MAX_FRAME_SIZE];
    size_t rx_len = 0;
    uint32_t const started_ms = board_millis();
    int rc = gdfu_radio_recv(rx_raw, sizeof(rx_raw), &rx_len, remaining_ms);
    uint32_t const elapsed_ms = board_millis() - started_ms;
    if (elapsed_ms >= remaining_ms)
    {
      return;
    }
    remaining_ms -= elapsed_ms;
    if (rc != 0 || rx_len == 0u)
    {
      continue;
    }

    gdfu_frame_t retry;
    if (gdfu_frame_decode(rx_raw, rx_len, &retry) &&
        retry.type == GDFU_PKT_FINISH &&
        retry.target_id == finish->target_id &&
        retry.session_id == finish->session_id &&
        retry.sequence == finish->sequence)
    {
      send_ack(&retry, confirmed_offset);
    }
  }
}

static void recover_session(void)
{
  dfu_gfsk_set_lazy_erase(false);
  s_test_authed = false;
  s_test_session_id = 0u;
  s_have_fw_sha256 = false;
  if (gdfu_radio_set_tx_power(default_tx_dbm()) != 0)
  {
    uint32_t freq_hz = s_has_auth ? s_auth.freq_hz : GDFU_FREQUENCY_HZ;
    uint8_t rf_mode = s_has_auth ? s_auth.rf_mode : GDFU_RF_MODE_NARROW;
    (void)gdfu_radio_configure_ex(freq_hz, rf_mode, default_tx_dbm());
  }
  m_fast = false;
  gdfu_session_recover(&m_session);
  gdfu_session_advertise(&m_session);
  gdfu_rng_bytes(s_challenge_nonce, sizeof(s_challenge_nonce));
}

static void send_beacon(uint32_t target_id)
{
  gdfu_frame_t tx;
  memset(&tx, 0, sizeof(tx));
  tx.type = GDFU_PKT_BEACON;
  tx.profile = (gdfu_profile_id_t)gdfu_radio_profile();
  tx.target_id = target_id;
  tx.sequence = 0u;
  tx.offset = 0u;
  tx.length = 2u + GDFU_AUTH_NONCE_LEN;
  tx.payload[0] = GDFU_BOARD_ID;
  tx.payload[1] = GDFU_CAP_FAST_LINK | GDFU_CAP_AUTH | GDFU_CAP_TEST;
  memcpy(&tx.payload[2], s_challenge_nonce, GDFU_AUTH_NONCE_LEN);

  uint8_t raw[GDFU_MAX_FRAME_SIZE];
  size_t len = 0;
  if (gdfu_frame_encode(&tx, raw, sizeof(raw), &len))
  {
    gdfu_radio_send(raw, len, 100);
  }
}

static void handle_test_pkt(uint32_t target_id, const gdfu_frame_t *frame, int8_t rx_rssi)
{
  if (m_session.state != GDFU_STATE_ADVERTISING)
  {
    send_nack(frame, GDFU_NACK_BUSY);
    return;
  }
  if ((uint8_t)frame->profile != gdfu_radio_profile())
  {
    send_nack(frame, GDFU_NACK_PROFILE);
    return;
  }
  if (!s_has_auth)
  {
#ifndef GDFU_ALLOW_UNAUTH
    send_nack(frame, GDFU_NACK_AUTH);
    return;
#endif
  }
  if (frame->length < 1u)
  {
    send_nack(frame, GDFU_NACK_MALFORMED);
    return;
  }

  uint8_t const subcmd = frame->payload[0];
  if (subcmd == 0x00u)
  {
    // Test Init: [0x00][tx_dbm:1][hmac_tag:16]
    if (frame->length != 18u || frame->session_id == 0u)
    {
      send_nack(frame, GDFU_NACK_MALFORMED);
      return;
    }
    uint8_t req_dbm = frame->payload[1];
    if (s_has_auth)
    {
      uint8_t expected_tag[GDFU_AUTH_TAG_LEN];
      gdfu_auth_tag_test(s_auth.auth_key, target_id, s_challenge_nonce, req_dbm, expected_tag);
      if (!gdfu_ct_memcmp(&frame->payload[2], expected_tag, GDFU_AUTH_TAG_LEN))
      {
        send_nack(frame, GDFU_NACK_AUTH);
        return;
      }
    }

    uint8_t cap = max_allowed_tx_dbm();
    uint8_t applied_dbm = req_dbm;
    if (applied_dbm < GDFU_MIN_TX_POWER_DBM) applied_dbm = GDFU_MIN_TX_POWER_DBM;
    if (applied_dbm > cap) applied_dbm = cap;
    if (gdfu_radio_set_tx_power(applied_dbm) != 0)
    {
      send_nack(frame, GDFU_NACK_RADIO);
      return;
    }

    s_test_authed = true;
    s_test_session_id = frame->session_id;
    s_test_rx_count = 0u;
    s_test_rssi_sum = 0;

    uint8_t ack_data[2] = { (uint8_t)rx_rssi, applied_dbm };
    send_reply(frame, GDFU_PKT_ACK, 0u, ack_data, sizeof(ack_data), false);
  }
  else if (subcmd == 0x01u)
  {
    // Test Burst Frame: [0x01][pattern...]
    if (!s_test_authed || frame->session_id == 0u || frame->session_id != s_test_session_id)
    {
      if ((frame->flags & GDFU_FLAG_MORE) == 0u)
      {
        send_reply(frame, GDFU_PKT_NACK, GDFU_NACK_AUTH, NULL, 0u, true);
      }
      return;
    }
    if (s_test_rx_count < 0xFFFFu)
    {
      s_test_rx_count++;
      s_test_rssi_sum += (int32_t)rx_rssi;
    }
    if ((frame->flags & GDFU_FLAG_MORE) == 0u)
    {
      int8_t avg_rssi = (s_test_rx_count > 0u)
                            ? (int8_t)(s_test_rssi_sum / (int32_t)s_test_rx_count)
                            : rx_rssi;
      uint8_t ack_data[4] = {
        (uint8_t)rx_rssi,
        (uint8_t)avg_rssi,
        (uint8_t)(s_test_rx_count >> 8),
        (uint8_t)(s_test_rx_count & 0xFFu),
      };
      send_reply(frame, GDFU_PKT_ACK, 0u, ack_data, sizeof(ack_data), true);
    }
  }
  else
  {
    send_nack(frame, GDFU_NACK_MALFORMED);
  }
}

static void handle_exit_pkt(uint32_t target_id, const gdfu_frame_t *frame)
{
  if (m_session.state != GDFU_STATE_ADVERTISING)
  {
    send_nack(frame, GDFU_NACK_BUSY);
    return;
  }
  if ((uint8_t)frame->profile != gdfu_radio_profile())
  {
    send_nack(frame, GDFU_NACK_PROFILE);
    return;
  }
  if (!bootloader_app_is_valid())
  {
    send_nack(frame, GDFU_NACK_IMAGE_META);
    return;
  }
  if (s_has_auth)
  {
    if (frame->length != GDFU_AUTH_TAG_LEN)
    {
      send_nack(frame, GDFU_NACK_AUTH);
      return;
    }
    uint8_t expected_tag[GDFU_AUTH_TAG_LEN];
    gdfu_auth_tag_exit(s_auth.auth_key, target_id, s_challenge_nonce, expected_tag);
    if (!gdfu_ct_memcmp(frame->payload, expected_tag, GDFU_AUTH_TAG_LEN))
    {
      send_nack(frame, GDFU_NACK_AUTH);
      return;
    }
  }
  else
  {
#ifndef GDFU_ALLOW_UNAUTH
    send_nack(frame, GDFU_NACK_AUTH);
    return;
#endif
  }

  send_ack(frame, 0u);
  gdfu_radio_sleep();
  NRF_POWER->GPREGRET = DFU_MAGIC_SKIP;
  NVIC_SystemReset();
}

uint32_t dfu_transport_radio_update_start(void)
{
  gdfu_port_wdt_feed();
  s_has_auth = gdfu_auth_load(&s_auth);

  uint32_t init_freq = s_has_auth ? s_auth.freq_hz : GDFU_FREQUENCY_HZ;
  uint8_t init_mode = s_has_auth ? s_auth.rf_mode : GDFU_RF_MODE_NARROW;
  if (gdfu_radio_configure_ex(init_freq, init_mode, default_tx_dbm()) != 0)
  {
    return NRF_ERROR_INTERNAL;
  }

  uint32_t target_id = get_target_id();
  gdfu_session_init(&m_session, target_id);
  gdfu_session_advertise(&m_session);
  gdfu_rng_bytes(s_challenge_nonce, sizeof(s_challenge_nonce));
  dfu_register_callback(dfu_cb_handler);
  m_done = false;
  m_fast = false;
  s_have_fw_sha256 = false;
  s_test_authed = false;
  s_test_session_id = 0u;
  dfu_gfsk_set_lazy_erase(false);

  uint8_t rx_raw[GDFU_MAX_FRAME_SIZE];
  uint8_t session_idle_ticks = 0;
  const uint8_t max_idle_ticks = GDFU_SESSION_TIMEOUT_MS / GDFU_DATA_ACK_TIMEOUT_MS;

  uint32_t const entered_ms = board_millis();
  uint32_t last_beacon_ms = entered_ms - GDFU_BEACON_INTERVAL_MS;
  bool upload_attempted = false;

  bool led_advertising = true;
  while (!m_done)
  {
    gdfu_port_wdt_feed();
    bool const advertising = (m_session.state == GDFU_STATE_ADVERTISING);
    if (advertising && !upload_attempted &&
        (board_millis() - entered_ms) >= GDFU_IDLE_TIMEOUT_MS &&
        bootloader_app_is_valid())
    {
      gdfu_radio_sleep();
      NRF_POWER->GPREGRET = DFU_MAGIC_SKIP;
      NVIC_SystemReset();
    }
    if (advertising != led_advertising)
    {
      led_advertising = advertising;
      led_state(advertising ? STATE_GFSK_ADVERTISING : STATE_BLE_DISCONNECTED);
    }

    uint32_t rx_wait_ms = GDFU_DATA_ACK_TIMEOUT_MS;
    if (advertising)
    {
      uint32_t now_ms = board_millis();
      uint32_t since_beacon = now_ms - last_beacon_ms;
      if (since_beacon >= GDFU_BEACON_INTERVAL_MS)
      {
        send_beacon(target_id);
        last_beacon_ms = board_millis();
        rx_wait_ms = GDFU_BEACON_INTERVAL_MS;
      }
      else
      {
        rx_wait_ms = GDFU_BEACON_INTERVAL_MS - since_beacon;
      }
    }

    size_t rx_len = 0;
    int8_t rx_rssi = 0;
    int rc = gdfu_radio_recv_ex(rx_raw, sizeof(rx_raw), &rx_len, &rx_rssi, rx_wait_ms);

    if (m_session.state == GDFU_STATE_RECEIVING && ++session_idle_ticks >= max_idle_ticks)
    {
      recover_session();
      session_idle_ticks = 0;
      continue;
    }

    if (rc != 0 || rx_len == 0)
    {
      continue;
    }

    gdfu_frame_t frame;
    if (!gdfu_frame_decode(rx_raw, rx_len, &frame))
    {
      continue;
    }
    if (frame.target_id != target_id)
    {
      continue;
    }

    if (frame.type == GDFU_PKT_TEST)
    {
      handle_test_pkt(target_id, &frame, rx_rssi);
      continue;
    }

    if (frame.type == GDFU_PKT_EXIT)
    {
      handle_exit_pkt(target_id, &frame);
      continue;
    }

    if (frame.type == GDFU_PKT_START)
    {
      // Strict gate: verify auth BEFORE touching upload_attempted, dfu_init(), or flash.
      if (!verify_start_auth(target_id, &frame))
      {
        send_nack(&frame, GDFU_NACK_AUTH);
        continue;
      }

      // Retried START for the session we already opened (our ACK was lost).
      if (m_session.state == GDFU_STATE_RECEIVING && m_session.session_id != 0u &&
          frame.session_id == m_session.session_id)
      {
        send_ack(&frame, m_session.confirmed_offset);
        session_idle_ticks = 0;
        continue;
      }

      if (m_session.state != GDFU_STATE_ADVERTISING)
      {
        send_nack(&frame, GDFU_NACK_BUSY);
        continue;
      }
      if ((uint8_t)frame.profile != gdfu_radio_profile() || frame.session_id == 0u)
      {
        send_nack(&frame, GDFU_NACK_PROFILE);
        continue;
      }
      if (validate_start_metadata(frame.payload, sizeof(dfu_start_packet_t), NULL) != NRF_SUCCESS)
      {
        send_nack(&frame, GDFU_NACK_IMAGE_META);
        continue;
      }

      s_test_authed = false;
      s_test_session_id = 0u;
      dfu_gfsk_set_lazy_erase(true);
      if (dfu_init() != NRF_SUCCESS)
      {
        send_nack(&frame, GDFU_NACK_FLASH);
        recover_session();
        continue;
      }

      gdfu_result_t const accept_res = gdfu_session_accept_profile(
          &m_session, frame.target_id, (uint8_t)frame.profile, gdfu_radio_profile(), frame.session_id);
      if (accept_res != GDFU_OK)
      {
        send_nack(&frame, accept_res == GDFU_ERR_STATE ? GDFU_NACK_BUSY : GDFU_NACK_PROFILE);
        recover_session();
        continue;
      }

      if (process_start_payload(frame.payload, sizeof(dfu_start_packet_t)) != NRF_SUCCESS)
      {
        send_nack(&frame, GDFU_NACK_IMAGE_META);
        recover_session();
        continue;
      }

      if (frame.length == 64u)
      {
        memcpy(s_expected_fw_sha256, frame.payload + 16u, GDFU_SHA256_LEN);
        s_have_fw_sha256 = true;
      }
      else
      {
        s_have_fw_sha256 = false;
      }
      upload_attempted = true;
      m_fast = false;
      send_ack(&frame, 0u);
      session_idle_ticks = 0;
      continue;
    }

    if (frame.session_id != m_session.session_id || m_session.session_id == 0u)
    {
      send_nack(&frame, GDFU_NACK_SESSION);
      continue;
    }

    session_idle_ticks = 0;

    if (frame.type == GDFU_PKT_SET_TX_POWER)
    {
      if (!gdfu_session_active(&m_session, frame.session_id))
      {
        send_nack(&frame, GDFU_NACK_SESSION);
        continue;
      }
      if (frame.length < 1u || frame.length > 2u ||
          !gdfu_tx_power_valid(frame.payload[0]) ||
          frame.payload[0] > max_allowed_tx_dbm())
      {
        send_nack(&frame, GDFU_NACK_MALFORMED);
        continue;
      }
      if (gdfu_radio_set_tx_power(frame.payload[0]) != 0)
      {
        send_nack(&frame, GDFU_NACK_RADIO);
        continue;
      }
      if (frame.length == 2u)
      {
        uint8_t const agreed = frame.payload[1] & GDFU_CAP_FAST_LINK;
        send_reply(&frame, GDFU_PKT_ACK, m_session.confirmed_offset, &agreed, 1u, false);
        m_fast = agreed != 0u;
      }
      else
      {
        send_ack(&frame, m_session.confirmed_offset);
        m_fast = false;
      }
      continue;
    }

    if (frame.type == GDFU_PKT_DATA)
    {
      bool const more = m_fast && (frame.flags & GDFU_FLAG_MORE) != 0u;
      uint32_t const confirmed_offset = m_session.confirmed_offset;
      gdfu_data_result_t data_res = gdfu_session_data(&m_session, frame.session_id,
                                                      frame.sequence, frame.offset,
                                                      frame.length);
      if (data_res.result != GDFU_OK)
      {
        if (more)
        {
          continue;
        }
        if (m_fast && data_res.result == GDFU_ERR_OFFSET)
        {
          send_reply(&frame, GDFU_PKT_ACK, m_session.confirmed_offset, NULL, 0u, true);
          continue;
        }
        send_reply(&frame, GDFU_PKT_NACK, GDFU_NACK_SEQUENCE, NULL, 0u, m_fast);
        continue;
      }
      if (!data_res.duplicate)
      {
        uint32_t dfu_err;
        if (confirmed_offset == 0u && frame.offset == 0u)
        {
          dfu_err = process_init_payload(frame.payload, frame.length);
          if (dfu_err != NRF_SUCCESS)
          {
            send_reply(&frame, GDFU_PKT_NACK, GDFU_NACK_FLASH, NULL, 0u, m_fast);
            recover_session();
            continue;
          }
        }
        else
        {
          dfu_err = process_data_payload(frame.payload, frame.length);
          if (dfu_err != NRF_SUCCESS && dfu_err != NRF_ERROR_INVALID_LENGTH)
          {
            send_reply(&frame, GDFU_PKT_NACK, GDFU_NACK_FLASH, NULL, 0u, m_fast);
            recover_session();
            continue;
          }
        }
      }
      if (!more)
      {
        // Pre-erase the next window's 4 KiB page while the proxy waits up to GDFU_DATA_RETRY_TIMEOUT_MS.
        dfu_gfsk_preerase_range(dfu_gfsk_data_received(), GDFU_WINDOW_FRAMES * GDFU_MAX_PAYLOAD);
        send_reply(&frame, GDFU_PKT_ACK, data_res.confirmed_offset, NULL, 0u, m_fast);
      }
      continue;
    }

    if (frame.type == GDFU_PKT_FINISH)
    {
      bool const force_bl = frame.length == 1u && (frame.payload[0] & GDFU_FINISH_FORCE_BL);
      bool const valid = dfu_image_validate() == NRF_SUCCESS;
      if (!valid)
      {
        send_nack(&frame, GDFU_NACK_IMAGE_CRC);
        recover_session();
        continue;
      }
      if (s_have_fw_sha256)
      {
        uint32_t const img_len = (m_start_packet.app_image_size != 0u)
                                     ? m_start_packet.app_image_size
                                     : (m_start_packet.sd_image_size + m_start_packet.bl_image_size);
        if (!verify_flash_sha256(img_len, s_expected_fw_sha256))
        {
          send_nack(&frame, GDFU_NACK_AUTH);
          recover_session();
          continue;
        }
      }
      if (!force_bl && !bootloader_image_compatible())
      {
        send_nack(&frame, GDFU_NACK_BL_INCOMPATIBLE);
        recover_session();
      }
      else if (dfu_image_activate() == NRF_SUCCESS)
      {
        send_ack(&frame, m_session.confirmed_offset);
        finish_ack_window(&frame, m_session.confirmed_offset);
        m_done = true;
      }
      else
      {
        send_nack(&frame, GDFU_NACK_IMAGE_CRC);
        recover_session();
      }
      continue;
    }

    if (frame.type == GDFU_PKT_ABORT)
    {
      send_ack(&frame, 0u);
      recover_session();
      continue;
    }
  }

  gdfu_radio_sleep();
  NVIC_SystemReset();
  return NRF_SUCCESS;
}

uint32_t dfu_transport_radio_close(void)
{
  gdfu_radio_sleep();
  return NRF_SUCCESS;
}
