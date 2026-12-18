/*
 * Copyright (c) 2026 João Brázio (MIT License)
 */
#ifndef GDFU_RADIO_PORT_H
#define GDFU_RADIO_PORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

int gdfu_port_init(void);
void gdfu_port_delay_ms(uint32_t ms);
void gdfu_port_delay_us(uint32_t us);
uint32_t gdfu_port_micros(void);
bool gdfu_port_dio1(void);
void gdfu_port_front_end_rx(bool on);
void gdfu_port_wdt_feed(void);
int gdfu_port_cmd_write(const uint8_t *cmd, size_t len);
int gdfu_port_cmd_read(const uint8_t *wbuf, uint16_t wlen, uint8_t *rbuf, uint16_t rlen);

#endif
