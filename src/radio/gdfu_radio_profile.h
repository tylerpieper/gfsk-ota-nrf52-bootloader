/*
 * Copyright (c) 2026 João Brázio (MIT License)
 * Extended for Meshtastic dynamic frequency & RF mode selection.
 */
#ifndef GDFU_RADIO_PROFILE_H
#define GDFU_RADIO_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

#include "gdfu_config.h"

typedef struct
{
  uint8_t lo; // SX1262 CalibrateImage freq1
  uint8_t hi; // SX1262 CalibrateImage freq2
} gdfu_cal_image_t;

bool gdfu_profile_valid(uint8_t profile);
uint32_t gdfu_profile_frequency_hz(uint8_t profile); // 0 for unknown/custom
gdfu_cal_image_t gdfu_profile_cal_image(uint8_t profile);
gdfu_cal_image_t gdfu_cal_image_for_freq(uint32_t frequency_hz);
uint8_t gdfu_profile_for_freq(uint32_t frequency_hz);
uint32_t gdfu_profile_rf_reg(uint32_t frequency_hz);
bool gdfu_rf_mode_valid(uint8_t rf_mode);
uint32_t gdfu_rx_bandwidth_hz(uint8_t rf_mode);
bool gdfu_tx_power_valid(uint8_t dbm);

#endif
