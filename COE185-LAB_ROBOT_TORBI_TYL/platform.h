#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>

// ===== Time =====
void platform_time_init(void);
uint32_t millis(void);
uint32_t micros(void);

// ===== UART =====
void platform_uart_init(unsigned int baud);
void uart_transmit(unsigned char data);
void uart_print(const char *str);
void uart_println(const char *str);

#endif
