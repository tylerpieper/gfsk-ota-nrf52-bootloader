/*
 * Copyright (c) 2026 João Brázio (MIT License)
 */
#include "ble_name.h"

void ble_name_format(char out[BLE_NAME_SIZE], const uint8_t addr_msb_first[6])
{
  static const char prefix[] = "GDFU 0x";
  static const char hex[] = "0123456789ABCDEF";
  char *p = out;
  for (const char *s = prefix; *s; ++s) *p++ = *s;
  *p++ = hex[addr_msb_first[2] & 0xF];
  for (int i = 3; i < 6; ++i)
  {
    *p++ = hex[addr_msb_first[i] >> 4];
    *p++ = hex[addr_msb_first[i] & 0xF];
  }
  *p = '\0';
}
