/*
 * Copyright (c) 2026 João Brázio (MIT License)
 */
#ifndef BLE_NAME_H
#define BLE_NAME_H

#include <stdint.h>

// "GDFU 0x" + 7 hex digits + NUL.
#define BLE_NAME_SIZE 15

void ble_name_format(char out[BLE_NAME_SIZE], const uint8_t addr_msb_first[6]);

#endif
