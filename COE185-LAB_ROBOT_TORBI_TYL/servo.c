#include "servo.h"
#include <util/delay.h>
#include <avr/interrupt.h>
#include <stdio.h>


// Track current servo position to avoid unnecessary moves
static volatile int current_position = SERVO_FRONT;
static volatile uint8_t servo_moving = 0;

void setup_servo(void)
{
    // SERVO_PIN pin as output
    DDRB |= (1 << SERVO_PIN);

    TCCR1A = (1 << WGM11) | (1 << WGM10) | (1 << COM1B1);
    TCCR1B = (1 << WGM13) | (1 << WGM12);

    // Prescaler 64 => ~50Hz for servo if OCR1A = 4999
    TCCR1B |= (1 << CS11) | (1 << CS10);

    // Period = 20ms -> (16MHz / 64) = 250kHz => 20ms = 5000 counts
    OCR1A = 4999; // 20ms period
    OCR1B = SERVO_FRONT; // initial servo position
    current_position = SERVO_FRONT;
}

// Check if servo is already at target position
uint8_t servo_at_position(int pulseWidth)
{
    // Allow small tolerance (±5) for position matching
    int diff = current_position - pulseWidth;
    if (diff < 0) diff = -diff;
    return (diff <= 5);
}

// Get current servo position
int get_servo_position(void)
{
    return current_position;
}

// Move servo only if not already at position
// Returns 1 if move was needed, 0 if already at position
uint8_t move_servo(int pulseWidth)
{
    // Clamp pulse width to allowed servo range
    if (pulseWidth < SERVO_RIGHT) pulseWidth = SERVO_RIGHT;
    if (pulseWidth > SERVO_LEFT)  pulseWidth = SERVO_LEFT;
    
    // Skip if already at position
    if (servo_at_position(pulseWidth)) {
        return 0;  // No move needed
    }
    
    OCR1B = pulseWidth;
    current_position = pulseWidth;
    return 1;  // Move initiated
}

// Move servo with calculated delay based on distance
// Returns suggested wait time in ms (0 if no move needed)
static inline int clamp_i(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

uint8_t move_servo_smart(int pulseWidth, uint8_t *wait_ms)
{
    int target = clamp_i(pulseWidth, SERVO_RIGHT, SERVO_LEFT);

    if (servo_at_position(target)) {
        *wait_ms = 0;
        return 0;
    }

    int dist = target - current_position;
    if (dist < 0) dist = -dist;

    // Full mechanical range in your units
    const int FULL_RANGE = (SERVO_LEFT - SERVO_RIGHT);   
    const int MIN_WAIT   = 30;
    const int MAX_WAIT   = 100;


    int wait = MIN_WAIT + (dist * (MAX_WAIT - MIN_WAIT)) / FULL_RANGE;

    // Safety clamp (keeps behavior consistent)
    if (wait < MIN_WAIT) wait = MIN_WAIT;
    if (wait > MAX_WAIT) wait = MAX_WAIT;

    *wait_ms = (uint8_t)wait;
    OCR1B = (uint16_t)target;
    current_position = target;
    return 1;
}
