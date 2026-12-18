/*
 * Copyright (c) 2026 João Brázio (MIT License)
 * Extended for Meshtastic dynamic frequency & RF mode selection.
 */
#include "gdfu_radio_profile.h"

static const uint32_t s_frequency_hz[] = {
  [GDFU_PROFILE_ID_433] = 433175000u,
  [GDFU_PROFILE_ID_868] = 864100000u,
  [GDFU_PROFILE_ID_915] = 915000000u,
};

bool gdfu_profile_valid(uint8_t profile)
{
  return profile >= GDFU_PROFILE_ID_433 && profile <= GDFU_PROFILE_ID_915;
}

uint32_t gdfu_profile_frequency_hz(uint8_t profile)
{
  return gdfu_profile_valid(profile) ? s_frequency_hz[profile] : 0u;
}

// SX1262 datasheet table 9-2.
gdfu_cal_image_t gdfu_cal_image_for_freq(uint32_t hz)
{
  uint32_t mhz = hz / 1000000u;
  if (mhz >= 902u && mhz <= 928u) return (gdfu_cal_image_t){ 0xE1u, 0xE9u };
  if (mhz >= 863u && mhz <= 870u) return (gdfu_cal_image_t){ 0xD7u, 0xDBu };
  if (mhz >= 779u && mhz <= 787u) return (gdfu_cal_image_t){ 0xC1u, 0xC5u };
  if (mhz >= 470u && mhz <= 510u) return (gdfu_cal_image_t){ 0x75u, 0x81u };
  if (mhz >= 430u && mhz <= 440u) return (gdfu_cal_image_t){ 0x6Bu, 0x6Fu };

  uint8_t lo = (uint8_t)((mhz > 5u ? mhz - 5u : 0u) / 4u);
  uint8_t hi = (uint8_t)((mhz + 8u) / 4u);
  lo |= 1u;
  hi |= 1u;
  return (gdfu_cal_image_t){ lo, hi };
}

gdfu_cal_image_t gdfu_profile_cal_image(uint8_t profile)
{
  return gdfu_cal_image_for_freq(gdfu_profile_frequency_hz(profile));
}

uint8_t gdfu_profile_for_freq(uint32_t frequency_hz)
{
  for (uint8_t p = GDFU_PROFILE_ID_433; p <= GDFU_PROFILE_ID_915; ++p)
  {
    if (s_frequency_hz[p] == frequency_hz) return p;
  }
  return GDFU_PROFILE_ID_CUSTOM;
}

uint32_t gdfu_profile_rf_reg(uint32_t frequency_hz)
{
  // Compute (frequency_hz * 2^25) / 32000000 == frequency_hz * 16384 / 15625
  // in 32-bit arithmetic (avoids pulling __udivmoddi4 into 38 KB bootloaders).
  uint32_t q = frequency_hz / 15625u;
  uint32_t r = frequency_hz - q * 15625u;
  return q * 16384u + (r * 16384u) / 15625u;
}

bool gdfu_rf_mode_valid(uint8_t rf_mode)
{
  return rf_mode == GDFU_RF_MODE_NARROW || rf_mode == GDFU_RF_MODE_WIDE;
}

uint32_t gdfu_rx_bandwidth_hz(uint8_t rf_mode)
{
  return (rf_mode == GDFU_RF_MODE_WIDE) ? GDFU_RX_BANDWIDTH_WIDE_HZ : GDFU_RX_BANDWIDTH_NARROW_HZ;
}

bool gdfu_tx_power_valid(uint8_t dbm)
{
  return dbm >= GDFU_MIN_TX_POWER_DBM && dbm <= GDFU_MAX_TX_POWER_DBM;
}
