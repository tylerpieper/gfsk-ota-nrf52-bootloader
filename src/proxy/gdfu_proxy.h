/*
 * Copyright (c) 2026 João Brázio (MIT License)
 * Extended for Meshtastic authenticated GFSK DFU (dynamic freq/mode, TEST & EXIT).
 */
#ifndef GDFU_PROXY_H
#define GDFU_PROXY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gdfu_config.h"
#include "gdfu_proxy_state.h"

#define GDFU_CHAR_VERSION_CAPS    0x0001u
#define GDFU_CHAR_RELEASE_VERSION 0x0002u
#define GDFU_CHAR_RADIO_CONFIG    0x0010u
#define GDFU_CHAR_TX_POWER        0x0011u
#define GDFU_CHAR_DISCOVERY       0x0020u
#define GDFU_CHAR_COMMAND         0x0030u
#define GDFU_CHAR_DATA_STREAM     0x0031u
#define GDFU_CHAR_STATUS          0x0032u

#define GDFU_PROXY_STATUS_IDLE      0x01u
#define GDFU_PROXY_STATUS_BUSY      0x02u
#define GDFU_PROXY_STATUS_STREAMING 0x03u
#define GDFU_PROXY_STATUS_ERROR     0x04u

#define GDFU_PROXY_CMD_SELECT_TARGET 1u
#define GDFU_PROXY_CMD_START_DFU     2u
#define GDFU_PROXY_CMD_ABORT         3u
#define GDFU_PROXY_CMD_RESET_RADIO   4u
#define GDFU_PROXY_CMD_FINISH_DFU    5u
#define GDFU_PROXY_CMD_TEST          6u
#define GDFU_PROXY_CMD_EXIT_DFU      7u

#define GDFU_PROXY_QUEUE_CHUNKS      8u
#define GDFU_PROXY_STATUS_BASE_LEN   11u
#define GDFU_PROXY_STATUS_EXT_MAX    16u
#define GDFU_PROXY_STATUS_MAX_LEN    (GDFU_PROXY_STATUS_BASE_LEN + 1u + GDFU_PROXY_STATUS_EXT_MAX)
#define GDFU_PROXY_RADIO_CFG_LEN     19u
#define GDFU_PROXY_DISCOVERY_MAX_LEN (1u + GDFU_PROXY_DISCOVERY_CAPACITY * (9u + 1u + GDFU_PROXY_NONCE_LEN))

typedef struct
{
  uint8_t status;
  uint8_t last_error;
  uint32_t target_id;
  uint8_t profile;
  uint8_t rf_mode;
  uint32_t frequency_hz;
  uint32_t rx_bandwidth_hz;
  uint8_t queue_count;
  uint16_t error_count;
  uint32_t confirmed_bytes;
  uint32_t total_bytes;
  bool flashing;
  bool rf_busy;
} gdfu_proxy_status_t;

void gdfu_proxy_start(void);
void gdfu_proxy_poll(uint32_t now_ms);
void gdfu_proxy_disconnect(void);
void gdfu_proxy_write(uint16_t characteristic, const uint8_t *data, size_t length);
size_t gdfu_proxy_read(uint16_t characteristic, uint8_t *data, size_t capacity);
void gdfu_proxy_status(gdfu_proxy_status_t *out);

void ble_proxy_notify(uint16_t characteristic);
uint64_t gdfu_proxy_random_u64(void);

#endif
