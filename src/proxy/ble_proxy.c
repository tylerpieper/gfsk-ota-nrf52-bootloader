/*
 * Copyright (c) 2026 João Brázio (MIT License)
 * Extended for Meshtastic authenticated GFSK DFU (dynamic freq/mode, TEST & EXIT).
 */
#include "ble_proxy.h"
#include "ble_name.h"

#include <string.h>

#include "ble.h"
#include "ble_gap.h"
#include "ble_gatts.h"
#include "ble_hci.h"
#include "ble_srv_common.h"
#include "app_error.h"
#include "gdfu_proxy.h"
#include "nrf_error.h"
#include "nrf_sdm.h"

#define PROXY_ADV_INTERVAL 64
#define PROXY_ATT_MTU      247
#define PROXY_CONN_CFG_TAG 1

static const ble_uuid128_t s_base_uuid = {
  { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa6, 0x9d, 0x4f, 0x31, 0x8b, 0x10, 0x2a, 0x4c, 0x7e }
};

typedef struct
{
  uint16_t id;
  uint8_t read : 1, write : 1, write_wo_resp : 1, notify : 1;
  uint16_t max_len;
  uint16_t value_handle;
  uint16_t cccd_handle;
  bool notify_pending;
} char_def_t;

static char_def_t s_chars[] = {
  { GDFU_CHAR_VERSION_CAPS,    1, 0, 0, 0, 8,                            0, 0, false },
  { GDFU_CHAR_RELEASE_VERSION, 1, 0, 0, 0, 32,                           0, 0, false },
  { GDFU_CHAR_RADIO_CONFIG,    1, 1, 0, 0, GDFU_PROXY_RADIO_CFG_LEN,     0, 0, false },
  { GDFU_CHAR_TX_POWER,        1, 1, 0, 0, 1,                            0, 0, false },
  { GDFU_CHAR_DISCOVERY,       1, 0, 0, 1, GDFU_PROXY_DISCOVERY_MAX_LEN, 0, 0, false },
  { GDFU_CHAR_COMMAND,         0, 1, 0, 0, 1 + GDFU_MAX_PAYLOAD,         0, 0, false },
  { GDFU_CHAR_DATA_STREAM,     0, 1, 1, 0, GDFU_MAX_PAYLOAD,             0, 0, false },
  { GDFU_CHAR_STATUS,          1, 0, 0, 1, GDFU_PROXY_STATUS_MAX_LEN,    0, 0, false },
};
#define CHAR_COUNT (sizeof(s_chars) / sizeof(s_chars[0]))

static uint8_t s_uuid_type;
static uint16_t s_service_handle;
static uint16_t s_conn_handle = BLE_CONN_HANDLE_INVALID;
static uint8_t s_adv_handle = BLE_GAP_ADV_SET_HANDLE_NOT_SET;
static bool s_advertising;
static char s_name[BLE_NAME_SIZE];
static uint8_t s_adv_buf[BLE_GAP_ADV_SET_DATA_SIZE_MAX];
static uint8_t s_value_buf[GDFU_PROXY_DISCOVERY_MAX_LEN];

static ble_uuid_t proxy_uuid(uint16_t id)
{
  ble_uuid128_t base = s_base_uuid;
  base.uuid128[0] = (uint8_t)id;
  base.uuid128[1] = (uint8_t)(id >> 8);
  ble_uuid_t uuid = { .uuid = 0x2a10 };
  APP_ERROR_CHECK(sd_ble_uuid_vs_add(&base, &uuid.type));
  return uuid;
}

static char_def_t *find_char(uint16_t id)
{
  for (size_t i = 0; i < CHAR_COUNT; ++i)
  {
    if (s_chars[i].id == id) return &s_chars[i];
  }
  return NULL;
}

static char_def_t *find_by_handle(uint16_t handle)
{
  for (size_t i = 0; i < CHAR_COUNT; ++i)
  {
    if (s_chars[i].value_handle == handle) return &s_chars[i];
  }
  return NULL;
}

static uint16_t refresh_value(char_def_t *c)
{
  uint16_t len = (uint16_t)gdfu_proxy_read(c->id, s_value_buf, sizeof(s_value_buf));
  ble_gatts_value_t v = { .len = len, .offset = 0, .p_value = s_value_buf };
  sd_ble_gatts_value_set(BLE_CONN_HANDLE_INVALID, c->value_handle, &v);
  return len;
}

static bool cccd_notify_enabled(char_def_t *c)
{
  if (s_conn_handle == BLE_CONN_HANDLE_INVALID || c->cccd_handle == 0) return false;
  uint8_t cccd[2] = { 0, 0 };
  ble_gatts_value_t v = { .len = sizeof(cccd), .offset = 0, .p_value = cccd };
  if (sd_ble_gatts_value_get(s_conn_handle, c->cccd_handle, &v) != NRF_SUCCESS) return false;
  return (cccd[0] & BLE_GATT_HVX_NOTIFICATION) != 0;
}

static void add_characteristic(char_def_t *c)
{
  ble_gatts_char_md_t char_md;
  ble_gatts_attr_md_t cccd_md, attr_md;
  ble_gatts_attr_t attr;
  ble_uuid_t uuid = proxy_uuid(c->id);

  memset(&char_md, 0, sizeof(char_md));
  memset(&attr_md, 0, sizeof(attr_md));
  memset(&attr, 0, sizeof(attr));

  char_md.char_props.read = c->read;
  char_md.char_props.write = c->write;
  char_md.char_props.write_wo_resp = c->write_wo_resp;
  char_md.char_props.notify = c->notify;
  if (c->notify)
  {
    memset(&cccd_md, 0, sizeof(cccd_md));
    BLE_GAP_CONN_SEC_MODE_SET_OPEN(&cccd_md.read_perm);
    BLE_GAP_CONN_SEC_MODE_SET_OPEN(&cccd_md.write_perm);
    cccd_md.vloc = BLE_GATTS_VLOC_STACK;
    char_md.p_cccd_md = &cccd_md;
  }

  if (c->read) BLE_GAP_CONN_SEC_MODE_SET_OPEN(&attr_md.read_perm);
  else BLE_GAP_CONN_SEC_MODE_SET_NO_ACCESS(&attr_md.read_perm);
  if (c->write || c->write_wo_resp) BLE_GAP_CONN_SEC_MODE_SET_OPEN(&attr_md.write_perm);
  else BLE_GAP_CONN_SEC_MODE_SET_NO_ACCESS(&attr_md.write_perm);
  attr_md.vloc = BLE_GATTS_VLOC_STACK;
  attr_md.vlen = 1;
  attr_md.wr_auth = c->read && c->write;
  attr_md.rd_auth = c->read;

  uint8_t init[1] = { 0 };
  attr.p_uuid = &uuid;
  attr.p_attr_md = &attr_md;
  attr.init_len = c->read ? (uint16_t)gdfu_proxy_read(c->id, s_value_buf, sizeof(s_value_buf)) : 0;
  attr.max_len = c->max_len;
  attr.p_value = c->read ? s_value_buf : init;

  ble_gatts_char_handles_t handles;
  APP_ERROR_CHECK(sd_ble_gatts_characteristic_add(s_service_handle, &char_md, &attr, &handles));
  c->value_handle = handles.value_handle;
  c->cccd_handle = c->notify ? handles.cccd_handle : 0;
}

static void advertising_start(void)
{
  if (s_advertising) return;

  ble_gap_adv_data_t gap_adv;
  memset(&gap_adv, 0, sizeof(gap_adv));
  gap_adv.adv_data.p_data = s_adv_buf;

  uint8_t flags = BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE;
  uint8_t uuid128[16];
  uint8_t ulen;
  ble_uuid_t service_uuid = { .uuid = 0x2a10, .type = s_uuid_type };
  sd_ble_uuid_encode(&service_uuid, &ulen, uuid128);

  uint8_t *p = s_adv_buf;
  *p++ = 2; *p++ = BLE_GAP_AD_TYPE_FLAGS; *p++ = flags;
  *p++ = 17; *p++ = BLE_GAP_AD_TYPE_128BIT_SERVICE_UUID_COMPLETE; memcpy(p, uuid128, 16); p += 16;
  gap_adv.adv_data.len = (uint16_t)(p - s_adv_buf);

  static uint8_t sr_buf[BLE_GAP_ADV_SET_DATA_SIZE_MAX];
  uint8_t *s = sr_buf;
  *s++ = (uint8_t)(1 + strlen(s_name));
  *s++ = BLE_GAP_AD_TYPE_COMPLETE_LOCAL_NAME;
  memcpy(s, s_name, strlen(s_name));
  s += strlen(s_name);
  gap_adv.scan_rsp_data.p_data = sr_buf;
  gap_adv.scan_rsp_data.len = (uint16_t)(s - sr_buf);

  ble_gap_adv_params_t params;
  memset(&params, 0, sizeof(params));
  params.properties.type = BLE_GAP_ADV_TYPE_CONNECTABLE_SCANNABLE_UNDIRECTED;
  params.interval = PROXY_ADV_INTERVAL;
  params.duration = 0;
  params.filter_policy = BLE_GAP_ADV_FP_ANY;
  params.primary_phy = BLE_GAP_PHY_AUTO;

  APP_ERROR_CHECK(sd_ble_gap_adv_set_configure(&s_adv_handle, &gap_adv, &params));
  APP_ERROR_CHECK(sd_ble_gap_tx_power_set(BLE_GAP_TX_POWER_ROLE_ADV, s_adv_handle, 8));
  APP_ERROR_CHECK(sd_ble_gap_adv_start(s_adv_handle, PROXY_CONN_CFG_TAG));
  s_advertising = true;
}

uint32_t ble_proxy_init(void)
{
  ble_gap_addr_t addr;
  APP_ERROR_CHECK(sd_ble_gap_addr_get(&addr));
  addr.addr[0] += 1;
  APP_ERROR_CHECK(sd_ble_gap_addr_set(&addr));

  uint8_t addr_msb_first[6];
  for (int i = 0; i < 6; ++i) addr_msb_first[i] = addr.addr[5 - i];
  ble_name_format(s_name, addr_msb_first);
  ble_gap_conn_sec_mode_t sec_mode;
  BLE_GAP_CONN_SEC_MODE_SET_OPEN(&sec_mode);
  APP_ERROR_CHECK(sd_ble_gap_device_name_set(&sec_mode, (const uint8_t *)s_name, strlen(s_name)));

  ble_gap_conn_params_t conn_params = {
    .min_conn_interval = MSEC_TO_UNITS(7.5, UNIT_1_25_MS),
    .max_conn_interval = MSEC_TO_UNITS(15, UNIT_1_25_MS),
    .slave_latency = 0,
    .conn_sup_timeout = MSEC_TO_UNITS(4000, UNIT_10_MS),
  };
  APP_ERROR_CHECK(sd_ble_gap_ppcp_set(&conn_params));

  APP_ERROR_CHECK(sd_ble_uuid_vs_add(&s_base_uuid, &s_uuid_type));
  ble_uuid_t service_uuid = { .uuid = 0x2a10, .type = s_uuid_type };
  APP_ERROR_CHECK(sd_ble_gatts_service_add(BLE_GATTS_SRVC_TYPE_PRIMARY, &service_uuid, &s_service_handle));
  for (size_t i = 0; i < CHAR_COUNT; ++i) add_characteristic(&s_chars[i]);

  advertising_start();
  return NRF_SUCCESS;
}

const char *ble_proxy_name(void)
{
  return s_name;
}

bool ble_proxy_connected(void)
{
  return s_conn_handle != BLE_CONN_HANDLE_INVALID;
}

void ble_proxy_notify(uint16_t id)
{
  char_def_t *c = find_char(id);
  if (c != NULL) c->notify_pending = true;
}

void ble_proxy_poll(void)
{
  for (size_t i = 0; i < CHAR_COUNT; ++i)
  {
    char_def_t *c = &s_chars[i];
    if (!c->notify_pending) continue;
    uint16_t len = refresh_value(c);
    if (!c->notify || !cccd_notify_enabled(c))
    {
      c->notify_pending = false;
      continue;
    }
    ble_gatts_hvx_params_t hvx = {
      .handle = c->value_handle,
      .type = BLE_GATT_HVX_NOTIFICATION,
      .offset = 0,
      .p_len = &len,
      .p_data = s_value_buf,
    };
    uint32_t err = sd_ble_gatts_hvx(s_conn_handle, &hvx);
    if (err == NRF_ERROR_RESOURCES) return;
    c->notify_pending = false;
    if (err == NRF_SUCCESS) return;
  }
}

void ble_evt_dispatch(ble_evt_t *evt)
{
  switch (evt->header.evt_id)
  {
    case BLE_GAP_EVT_CONNECTED:
      s_conn_handle = evt->evt.gap_evt.conn_handle;
      s_advertising = false;
      {
        ble_gap_data_length_params_t dl = {
          .max_tx_octets = 251,
          .max_rx_octets = 251,
          .max_tx_time_us = BLE_GAP_DATA_LENGTH_AUTO,
          .max_rx_time_us = BLE_GAP_DATA_LENGTH_AUTO,
        };
        sd_ble_gap_data_length_update(s_conn_handle, &dl, NULL);
      }
      break;

    case BLE_GAP_EVT_DISCONNECTED:
      s_conn_handle = BLE_CONN_HANDLE_INVALID;
      gdfu_proxy_disconnect();
      advertising_start();
      break;

    case BLE_GAP_EVT_SEC_PARAMS_REQUEST:
      sd_ble_gap_sec_params_reply(s_conn_handle, BLE_GAP_SEC_STATUS_PAIRING_NOT_SUPP, NULL, NULL);
      break;

    case BLE_GAP_EVT_DATA_LENGTH_UPDATE_REQUEST:
      sd_ble_gap_data_length_update(s_conn_handle, NULL, NULL);
      break;

    case BLE_GAP_EVT_PHY_UPDATE_REQUEST:
    {
      ble_gap_phys_t phys = { .rx_phys = BLE_GAP_PHY_AUTO, .tx_phys = BLE_GAP_PHY_AUTO };
      sd_ble_gap_phy_update(s_conn_handle, &phys);
      break;
    }

    case BLE_GATTS_EVT_EXCHANGE_MTU_REQUEST:
      sd_ble_gatts_exchange_mtu_reply(s_conn_handle, PROXY_ATT_MTU);
      break;

    case BLE_GATTS_EVT_SYS_ATTR_MISSING:
      sd_ble_gatts_sys_attr_set(s_conn_handle, NULL, 0, 0);
      break;

    case BLE_GATTS_EVT_RW_AUTHORIZE_REQUEST:
    {
      ble_gatts_evt_rw_authorize_request_t const *request = &evt->evt.gatts_evt.params.authorize_request;
      if (request->type == BLE_GATTS_AUTHORIZE_TYPE_READ)
      {
        char_def_t *c = find_by_handle(request->request.read.handle);
        ble_gatts_rw_authorize_reply_params_t reply = { .type = BLE_GATTS_AUTHORIZE_TYPE_READ };
        reply.params.read.gatt_status = BLE_GATT_STATUS_ATTERR_READ_NOT_PERMITTED;
        if (c != NULL && c->read)
        {
          reply.params.read.gatt_status = BLE_GATT_STATUS_SUCCESS;
          reply.params.read.update = 1;
          reply.params.read.len = (uint16_t)gdfu_proxy_read(c->id, s_value_buf, sizeof(s_value_buf));
          reply.params.read.p_data = s_value_buf;
        }
        APP_ERROR_CHECK(sd_ble_gatts_rw_authorize_reply(s_conn_handle, &reply));
        break;
      }
      if (request->type != BLE_GATTS_AUTHORIZE_TYPE_WRITE) break;
      ble_gatts_evt_write_t const *w = &request->request.write;
      char_def_t *c = find_by_handle(w->handle);
      ble_gatts_rw_authorize_reply_params_t reply = { .type = BLE_GATTS_AUTHORIZE_TYPE_WRITE };
      reply.params.write.gatt_status = BLE_GATT_STATUS_ATTERR_REQUEST_NOT_SUPPORTED;
      if (c != NULL && w->op == BLE_GATTS_OP_WRITE_REQ && w->offset == 0)
      {
        gdfu_proxy_write(c->id, w->data, w->len);
        reply.params.write.gatt_status = BLE_GATT_STATUS_SUCCESS;
        reply.params.write.update = 1;
        reply.params.write.len = (uint16_t)gdfu_proxy_read(c->id, s_value_buf, sizeof(s_value_buf));
        reply.params.write.p_data = s_value_buf;
      }
      APP_ERROR_CHECK(sd_ble_gatts_rw_authorize_reply(s_conn_handle, &reply));
      break;
    }

    case BLE_GATTS_EVT_WRITE:
    {
      ble_gatts_evt_write_t const *w = &evt->evt.gatts_evt.params.write;
      char_def_t *c = find_by_handle(w->handle);
      if (c != NULL && (w->op == BLE_GATTS_OP_WRITE_REQ || w->op == BLE_GATTS_OP_WRITE_CMD) && w->offset == 0)
      {
        gdfu_proxy_write(c->id, w->data, w->len);
        if (c->read) refresh_value(c);
      }
      break;
    }

    case BLE_GATTS_EVT_HVN_TX_COMPLETE:
      ble_proxy_poll();
      break;

    case BLE_GATTS_EVT_TIMEOUT:
      sd_ble_gap_disconnect(s_conn_handle, BLE_HCI_REMOTE_USER_TERMINATED_CONNECTION);
      break;

    case BLE_EVT_USER_MEM_REQUEST:
      sd_ble_user_mem_reply(s_conn_handle, NULL);
      break;

    default:
      break;
  }
}
