/*
 * Copyright (c) 2026 João Brázio (MIT License)
 */
#ifndef BLE_PROXY_H
#define BLE_PROXY_H

#include <stdbool.h>
#include <stdint.h>

uint32_t ble_proxy_init(void);
void ble_proxy_poll(void);
bool ble_proxy_connected(void);
const char *ble_proxy_name(void);

#endif
