#include "ultrasonic.h"
#include "servo.h"
#include "platform.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdio.h>

static volatile uint32_t echo_start_us = 0;
static volatile uint32_t echo_end_us   = 0;
static volatile uint8_t  echo_ready    = 0;
static volatile uint8_t  echo_started  = 0;

#define US_TO_INCHES         0.00675197
#define TIMEOUT_US           15000UL
#define MIN_VALID_IN         1.5
#define MAX_VALID_IN         80.0

static inline void echo_state_reset(void)
{
    echo_ready = 0;
    echo_started = 0;
}

static inline void trigger_10us_pulse(void)
{
    PORTB |= (1 << TRIGGER_PIN);
    _delay_us(10);
    PORTB &= ~(1 << TRIGGER_PIN);
}

static inline uint8_t echo_wait_ready(uint32_t timeout_us)
{
    uint32_t start = micros();
    while (!echo_ready) {
        if ((micros() - start) > timeout_us) {
            return 0; // timeout
        }
    }
    return 1;
}

static inline double duration_to_inches(uint32_t duration_us)
{
    return (double)duration_us * US_TO_INCHES;
}

static inline uint8_t distance_is_valid(double d_in)
{
    return (d_in >= MIN_VALID_IN && d_in <= MAX_VALID_IN);
}

void setup_ultrasonic(void)
{
    DDRB |= (1 << TRIGGER_PIN);
    DDRB &= ~(1 << ECHO_PIN);
    PORTB &= ~(1 << TRIGGER_PIN);

    PCICR  |= (1 << PCIE0);
    PCMSK0 |= (1 << ECHO_PIN);
}

ISR(PCINT0_vect)
{
    uint32_t now = micros();

    if (PINB & (1 << ECHO_PIN)) {
        echo_start_us = now;
        echo_started = 1;
    } else if (echo_started) {
        echo_end_us = now;
        echo_ready = 1;
        echo_started = 0;
    }
}

double measure_distance(void)
{
    echo_state_reset();
    trigger_10us_pulse();

    if (!echo_wait_ready(TIMEOUT_US)) {
        return 0.0;
    }

    uint32_t duration_us = echo_end_us - echo_start_us;
    double inches = duration_to_inches(duration_us);

    return distance_is_valid(inches) ? inches : 0.0;
}

double measure_distance_fast(void)
{
    return measure_distance();
}

double measure_distance_avg(void)
{
    double d1 = measure_distance();
    _delay_us(500);
    double d2 = measure_distance();

    if (d1 == 0.0) return d2;
    if (d2 == 0.0) return d1;
    return (d1 + d2) / 2.0;
}

double proximity_read(int direction)
{
    move_servo(direction);
    _delay_ms(80);

    (void)measure_distance();
    _delay_ms(20);

    return measure_distance();
}

void debug_ultrasonic(void)
{
    char buffer[64];

    trigger_10us_pulse();
    _delay_ms(30);

    double test_distance = measure_distance();
    uint32_t scaled = (uint32_t)(test_distance * 100);

    snprintf(buffer, sizeof(buffer), "Raw Distance: %lu.%02lu in",
             scaled / 100, scaled % 100);
    uart_println(buffer);
}
