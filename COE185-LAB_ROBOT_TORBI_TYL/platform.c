#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include "platform.h"


void platform_uart_init(unsigned int baud)
{

    const unsigned int ubrr = (unsigned int)(F_CPU / 16UL / (uint32_t)baud - 1UL);

    UBRR0H = (unsigned char)(ubrr >> 8);
    UBRR0L = (unsigned char)(ubrr & 0xFF);

    UCSR0B = (1 << RXEN0) | (1 << TXEN0);

    UCSR0C = (1 << USBS0) | (3 << UCSZ00);
}

void uart_transmit(unsigned char data)
{
    while (!(UCSR0A & (1 << UDRE0))) { /* wait */ }
    UDR0 = data;
}

void uart_print(const char *str)
{
    while (*str) {
        uart_transmit((unsigned char)*str++);
    }
}

void uart_println(const char *str)
{
    uart_print(str);
    uart_transmit('\r');
    uart_transmit('\n');
}

// =====================================================
// Time (same behavior as your time.c)
// Timer2 CTC, prescaler 64, OCR2A=249 => 1ms tick
// micros(): ms*1000 + TCNT2*4 (4us per tick)
// =====================================================
static volatile uint32_t g_ms_count = 0;

void platform_time_init(void)
{
    // CTC mode (OCR2A top)
    TCCR2A = (1 << WGM21);

    // Prescaler 64: CS22=1, CS21=0, CS20=0
    TCCR2B = (1 << CS22);

    // 16MHz/64 = 250kHz => 4us per tick
    // 250 ticks = 1ms => OCR2A=249
    OCR2A = 249;

    // Enable compare match A interrupt
    TIMSK2 |= (1 << OCIE2A);
}

ISR(TIMER2_COMPA_vect)
{
    g_ms_count++;
}

uint32_t millis(void)
{
    uint32_t t;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        t = g_ms_count;
    }
    return t;
}

uint32_t micros(void)
{
    uint32_t m;
    uint8_t t;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        m = g_ms_count;
        t = TCNT2;   // Timer2 counter (0..OCR2A)
    }

    // 1 ms = 1000 us, each Timer2 tick = 4 us
    return (m * 1000UL) + ((uint32_t)t * 4UL);
}
