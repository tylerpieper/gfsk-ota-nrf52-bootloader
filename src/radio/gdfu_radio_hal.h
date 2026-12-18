/*
 * Copyright (c) 2026 João Brázio (MIT License)
 * Extended for Meshtastic dynamic frequency, RF mode, RSSI readback & WDT.
 */
#ifndef GDFU_RADIO_HAL_H
#define GDFU_RADIO_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gdfu_config.h"

#define GDFU_RADIO_DONE 0
#define GDFU_RADIO_PENDING 1
#define GDFU_RADIO_ERROR (-1)

int gdfu_radio_configure(uint8_t profile, uint8_t tx_power_dbm);
int gdfu_radio_configure_ex(uint32_t freq_hz, uint8_t rf_mode, uint8_t tx_power_dbm);
uint8_t gdfu_radio_profile(void);
uint32_t gdfu_radio_frequency_hz(void);
uint8_t gdfu_radio_rf_mode(void);

int gdfu_radio_tx_start(const uint8_t *data, size_t length);
int gdfu_radio_tx_start_ex(const uint8_t *data, size_t length, bool fast);
int gdfu_radio_tx_poll(void);
int gdfu_radio_rx_start(void);
int gdfu_radio_rx_poll(uint8_t *data, size_t capacity, size_t *length, int8_t *rssi);

int gdfu_radio_init(void);
int gdfu_radio_set_tx_power(uint8_t dbm);
int gdfu_radio_send(const uint8_t *buf, size_t len, uint32_t timeout_ms);
int gdfu_radio_send_ex(const uint8_t *buf, size_t len, uint32_t timeout_ms, bool fast);
int gdfu_radio_recv(uint8_t *buf, size_t cap, size_t *out_len, uint32_t timeout_ms);
int gdfu_radio_recv_ex(uint8_t *buf, size_t cap, size_t *out_len, int8_t *out_rssi, uint32_t timeout_ms);
void gdfu_radio_recover(void);
void gdfu_radio_sleep(void);

#endif
