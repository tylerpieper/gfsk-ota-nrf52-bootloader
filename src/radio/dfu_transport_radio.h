/*
 * Copyright (c) 2026 João Brázio (MIT License)
 */
#ifndef DFU_TRANSPORT_RADIO_H
#define DFU_TRANSPORT_RADIO_H

#include <stdint.h>

uint32_t dfu_transport_radio_update_start(void);
uint32_t dfu_transport_radio_close(void);

#endif
