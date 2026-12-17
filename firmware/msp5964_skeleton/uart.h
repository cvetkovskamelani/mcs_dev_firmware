#ifndef UART_H
#define UART_H

#include <stdbool.h>
#include <stdint.h>

/* Polled UART on eUSCI_A0, 115200 8N1. */
void uart_init(void);
void uart_putc(char c);
void uart_puts(const char *s);
void uart_put_hex8(uint8_t v);
void uart_put_hex32(uint32_t v);
void uart_put_dec(uint32_t v);
void uart_put_dec_signed(int32_t v);

/* Returns true and stores the character if one was received. Never blocks. */
bool uart_getc(char *c);

/*
 * CAN console: when on, every character written with uart_putc() is also sent on the CAN bus as text,
 * in classic frames of up to 8 bytes with ID UART_CAN_TEXT_ID (a frame is sent when 8 characters are
 * collected or at the end of a line). The PC logger (shaker_log.py CAN ...) puts the lines back together,
 * so it works without the MSP-FET. Turn it on only after can_init() succeeded.
 * If nobody acknowledges on the bus (no adapter), the console switches itself off after a few frames.
 * uart_can_mirror() returns the previous state.
 */
#define UART_CAN_TEXT_ID    0x151
bool uart_can_mirror(bool on);
bool uart_can_mirror_active(void);
void uart_can_flush(void);

#endif
