/*
 * main.c
 * Continuous wall-following robot
 *
 * What it does:
 * - Keeps the robot near a right-side wall using a PD steering correction.
 * - Periodically checks the front to avoid collisions.
 * - Uses a simple state machine to recover when the wall is lost or an obstacle is found.
 *
 * Important notes:
 * - Distances are in inches (measure_distance() already returns inches).
 * - Servo “RIGHT” is assumed to face the wall side; “FRONT” faces forward.
 * - If your robot steers the wrong way, your motor wiring or direction pins may be flipped.
 * - If readings are unstable, increase SERVO_SETTLE_MS and/or RIGHT_READ_PAUSE_MS.
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "motors.h"
#include "ultrasonic.h"
#include "servo.h"
#include "platform.h"


// ======================
// Servo target positions
// ======================
#define SERVO_RIGHT_TARGET   SERVO_RIGHT
#define SERVO_FRONT_TARGET   SERVO_FRONT

// Unit helper (kept for compatibility / readability)
#define CM_TO_IN    2.54


// ==========================
// Distance tuning (in inches)
// ==========================
// RIGHT_WALL_TARGET_IN : desired spacing from right wall
// RIGHT_WALL_LOST_IN   : if wall is farther than this, we search for it
// FRONT_OBSTACLE_LIMIT_IN : if front is closer than this, we avoid
// EMERGENCY_STOP_IN    : “too close to be safe” emergency correction
#define RIGHT_WALL_TARGET_IN       9.0
#define RIGHT_WALL_TOO_CLOSE_IN    8.0
#define FRONT_OBSTACLE_LIMIT_IN   10.0
#define RIGHT_WALL_LOST_IN        18.0
#define RIGHT_WALL_TOL_IN          4.5
#define EMERGENCY_STOP_IN          3.5


// =====================
// Speed tuning (0.0–1.0)
// =====================
// SPEED_CRUISE : normal forward speed
// SPEED_MAX    : used when well-aligned with the wall
// SPEED_MIN    : used when far off-target and for careful checks
// SPEED_TURN   : used for in-place turning during avoidance
#define SPEED_CRUISE     0.25
#define SPEED_MAX        0.35
#define SPEED_MIN        0.15
#define SPEED_TURN       0.25


// ===========================
// PD steering (same behavior)
// ===========================
// GAIN_P / GAIN_D define how strongly the robot corrects wall distance.
// STEER_LIMIT prevents extreme differential that can cause jerky motion.
#define GAIN_P           0.035
#define GAIN_D           0.015
#define STEER_LIMIT      0.15


// =======================
// Timing / sampling knobs
// =======================
// SERVO_SETTLE_MS: how long to wait after a servo move before trusting readings
// FRONT_CHECK_PERIOD_MS: how often we look forward while driving
// RIGHT_READ_PAUSE_MS: delay between right-side loops (gives stability)
#define SERVO_SETTLE_MS          100
#define MEASUREMENT_SAMPLES        3  
#define VALID_DISTANCE_MIN_IN     1.5
#define VALID_DISTANCE_MAX_IN   100.0
#define SMOOTHING_WINDOW          3
#define FRONT_CHECK_PERIOD_MS   150
#define RIGHT_READ_PAUSE_MS      20
#define AVOID_TURN_TIME_MS      200


// =============================
// Robot modes (state machine)
// =============================
typedef enum {
    STATE_STARTUP,        // get a valid right-wall reading before moving
    STATE_RUNNING,        // normal wall-following + periodic front checks
    STATE_OBSTACLE_AVOID, // obstacle in front: turn left until clear
    STATE_FIND_WALL,      // wall lost: curve right until wall returns
    STATE_EMERGENCY_STOP  // too close: back up + turn away then resume
} robot_state_t;


// =============================
// Motor helper wrappers
// =============================
// NOTE: set_motor_speed expects a percentage 0.0–1.0 and a direction enum.
static void motor_stop_all(void) {
    set_motor_speed(MOTOR_LEFT,  0.0, FORWARD);
    set_motor_speed(MOTOR_RIGHT, 0.0, FORWARD);
}

static void motor_set_speeds(double left_pct, double right_pct) {
    // Clamp to safe PWM range (0..1)
    if (left_pct  < 0.0) left_pct  = 0.0; if (left_pct  > 1.0) left_pct  = 1.0;
    if (right_pct < 0.0) right_pct = 0.0; if (right_pct > 1.0) right_pct = 1.0;

    set_motor_speed(MOTOR_LEFT,  left_pct,  FORWARD);
    set_motor_speed(MOTOR_RIGHT, right_pct, FORWARD);
}

// In-place left turn: left wheel backward, right wheel forward
static void motor_turn_left_inplace(double pct) {
    if (pct < 0.0) pct = 0.0; if (pct > 1.0) pct = 1.0;
    set_motor_speed(MOTOR_LEFT,  pct, BACKWARD);
    set_motor_speed(MOTOR_RIGHT, pct, FORWARD);
}


// =============================
// Measurement smoothing storage
// =============================
static double right_distance_history[SMOOTHING_WINDOW] = {0};
static uint8_t history_index = 0;

// Stored for the derivative term (PD controller)
static double previous_error = 0.0;


// ========================================
// Right-side distance measurement (2-sample)
// ========================================
// Returns 0.0 if both samples are invalid (timeout/out-of-range).
static double take_measurement(void) {
    double d1 = measure_distance();
    _delay_ms(10);  // short pause between samples
    double d2 = measure_distance();

    uint8_t v1 = (d1 >= VALID_DISTANCE_MIN_IN && d1 <= VALID_DISTANCE_MAX_IN);
    uint8_t v2 = (d2 >= VALID_DISTANCE_MIN_IN && d2 <= VALID_DISTANCE_MAX_IN);

    if (v1 && v2) return (d1 + d2) / 2.0;
    if (v1)       return d1;
    if (v2)       return d2;
    return 0.0;
}

// Fast read for front check (single sample)
static double take_quick_measurement(void) {
    double d = measure_distance();
    if (d >= VALID_DISTANCE_MIN_IN && d <= VALID_DISTANCE_MAX_IN) return d;
    return 0.0;
}


// ========================================
// Moving-average filter (keeps behavior same)
// ========================================
static double apply_filter(double new_value) {
    // If current sample is invalid, return average of stored valid history
    if (new_value == 0.0) {
        double sum = 0.0;
        uint8_t count = 0;

        for (uint8_t i = 0; i < SMOOTHING_WINDOW; i++) {
            if (right_distance_history[i] > 0.0) {
                sum += right_distance_history[i];
                count++;
            }
        }
        return (count > 0) ? (sum / count) : RIGHT_WALL_TARGET_IN;
    }

    // Store new valid sample
    right_distance_history[history_index] = new_value;
    history_index = (history_index + 1) % SMOOTHING_WINDOW;

    // Compute average across valid entries
    double sum = 0.0;
    uint8_t count = 0;

    for (uint8_t i = 0; i < SMOOTHING_WINDOW; i++) {
        if (right_distance_history[i] > 0.0) {
            sum += right_distance_history[i];
            count++;
        }
    }

    return (count > 0) ? (sum / count) : new_value;
}


// ========================================
// PD steering computation (same math, stable)
// ========================================
// Convention:
// - error = (measured - target)
// - steering > 0 makes robot steer toward the wall (right)
static double calculate_steering(double right_distance) {
    double error = right_distance - RIGHT_WALL_TARGET_IN;

    // Equivalent PD form:
    // steering = KP*e + KD*(e - e_prev)
    // -> steering = (KP+KD)*e + (-KD)*e_prev
    const double A = (GAIN_P + GAIN_D);
    const double B = (-GAIN_D);

    double steering = (A * error) + (B * previous_error);
    previous_error = error;

    // Prevent excessive steering
    if (steering >  STEER_LIMIT) steering =  STEER_LIMIT;
    if (steering < -STEER_LIMIT) steering = -STEER_LIMIT;

    return steering;
}


// ========================================
// Apply steering as differential motor speeds
// ========================================
static void update_continuous_drive(double steering, double base_speed) {
    // Positive steering: left faster, right slower -> turns right
    double left_speed  = base_speed + steering;
    double right_speed = base_speed - steering;

    // Keep within configured speed limits
    if (left_speed  < SPEED_MIN) left_speed  = SPEED_MIN;
    if (right_speed < SPEED_MIN) right_speed = SPEED_MIN;
    if (left_speed  > SPEED_MAX) left_speed  = SPEED_MAX;
    if (right_speed > SPEED_MAX) right_speed = SPEED_MAX;

    motor_set_speeds(left_speed, right_speed);
}


int main(void) {
    // ---- Hardware init ----
    setup_motors();
    setup_ultrasonic();
    setup_servo();
    platform_time_init();
    platform_uart_init(9600);

    sei();

    // Look at the right wall before starting
    move_servo(SERVO_RIGHT_TARGET);
    _delay_ms(500);

    uart_println("Starting continuous wall-following mode");
    uart_println("Target: 6 inches from right wall");

    robot_state_t state = STATE_STARTUP;

    // Main sensor values (inches)
    double right_distance = RIGHT_WALL_TARGET_IN;
    double front_distance = 0.0;

    // Timing / robustness
    uint32_t last_front_check = 0;
    uint32_t now = 0;
    uint8_t bad_reading_count = 0;

    char debug_buf[64];

    motor_stop_all();
    _delay_ms(500);

    for (;;) {
        now = millis();

        switch (state) {

        case STATE_STARTUP:
            // Wait until the right sensor gives a valid distance
            move_servo(SERVO_RIGHT_TARGET);
            _delay_ms(SERVO_SETTLE_MS);

            right_distance = apply_filter(take_measurement());

            snprintf(debug_buf, sizeof(debug_buf), "Startup Right: %.2fin", right_distance);
            uart_println(debug_buf);

            if (right_distance > 0.0) {
                state = STATE_RUNNING;
                last_front_check = now;
                motor_set_speeds(SPEED_CRUISE, SPEED_CRUISE);
            } else {
                _delay_ms(100);
            }
            break;

        case STATE_RUNNING:
            // 1) Ensure servo faces the wall before right measurement
            if (!servo_at_position(SERVO_RIGHT_TARGET)) {
                move_servo(SERVO_RIGHT_TARGET);
                _delay_ms(SERVO_SETTLE_MS);
            }

            // 2) Right wall measurement (smoothed)
            {
                double raw = take_measurement();
                right_distance = apply_filter(raw);

                snprintf(debug_buf, sizeof(debug_buf), "R: %.2fin", right_distance);
                uart_println(debug_buf);

                if (raw == 0.0) {
                    bad_reading_count++;
                    uart_println("Bad right reading!");
                    if (bad_reading_count > 3) {
                        uart_println("Wall lost - too many bad readings!");
                        state = STATE_FIND_WALL;
                        break;
                    }
                } else {
                    bad_reading_count = 0;
                }
            }

            // 3) Emergency check (too close)
            if (right_distance > 0.0 && right_distance < EMERGENCY_STOP_IN) {
                uart_println("EMERGENCY: Too close to wall!");
                state = STATE_EMERGENCY_STOP;
                break;
            }

            // 4) Wall lost check
            if (right_distance > RIGHT_WALL_LOST_IN) {
                uart_println("Wall too far, seeking...");
                state = STATE_FIND_WALL;
                break;
            }

            // 5) Periodic front scan
            if ((now - last_front_check) > FRONT_CHECK_PERIOD_MS) {
                motor_set_speeds(SPEED_MIN, SPEED_MIN);

                move_servo(SERVO_FRONT_TARGET);
                _delay_ms(SERVO_SETTLE_MS);

                front_distance = take_quick_measurement();

                snprintf(debug_buf, sizeof(debug_buf), "F: %.2fin", front_distance);
                uart_println(debug_buf);

                move_servo(SERVO_RIGHT_TARGET);
                _delay_ms(SERVO_SETTLE_MS);

                last_front_check = now;

                if (front_distance > 0.0 && front_distance < FRONT_OBSTACLE_LIMIT_IN) {
                    snprintf(debug_buf, sizeof(debug_buf), "OBSTACLE at %.2fin!", front_distance);
                    uart_println(debug_buf);
                    state = STATE_OBSTACLE_AVOID;
                    break;
                }
            }

            // 6) PD steering + speed selection
            {
                double steering = calculate_steering(right_distance);

                double speed = SPEED_CRUISE;
                double error_mag = right_distance - RIGHT_WALL_TARGET_IN;
                if (error_mag < 0) error_mag = -error_mag;

                if (error_mag < RIGHT_WALL_TOL_IN) {
                    speed = SPEED_MAX;
                } else if (error_mag > 3.0) {
                    speed = SPEED_MIN;
                }

                update_continuous_drive(steering, speed);
            }

            _delay_ms(RIGHT_READ_PAUSE_MS);
            break;

        case STATE_OBSTACLE_AVOID:
            // Stop, turn left, then re-check the front
            motor_stop_all();
            _delay_ms(100);

            uart_println("Avoiding obstacle - turning left");

            motor_turn_left_inplace(SPEED_TURN);
            _delay_ms(AVOID_TURN_TIME_MS);
            motor_stop_all();
            _delay_ms(50);

            move_servo(SERVO_FRONT_TARGET);
            _delay_ms(SERVO_SETTLE_MS);
            front_distance = take_quick_measurement();

            snprintf(debug_buf, sizeof(debug_buf), "After turn F: %.2fin", front_distance);
            uart_println(debug_buf);

            move_servo(SERVO_RIGHT_TARGET);
            _delay_ms(SERVO_SETTLE_MS);

            if (front_distance > 0.0 && front_distance < FRONT_OBSTACLE_LIMIT_IN) {
                uart_println("Still blocked, turning more...");
                break; // stay in this state
            }

            motor_set_speeds(SPEED_CRUISE, SPEED_CRUISE);
            _delay_ms(150);

            last_front_check = millis();
            uart_println("Resuming wall follow");
            state = STATE_RUNNING;
            break;

        case STATE_FIND_WALL:
            // Curve right until the wall returns
            if (!servo_at_position(SERVO_RIGHT_TARGET)) {
                move_servo(SERVO_RIGHT_TARGET);
                _delay_ms(SERVO_SETTLE_MS);
            }

            uart_println("Seeking wall - curving right");

            motor_set_speeds(SPEED_CRUISE, SPEED_MIN);
            _delay_ms(200);

            right_distance = apply_filter(take_measurement());

            snprintf(debug_buf, sizeof(debug_buf), "Seeking R: %.2fin", right_distance);
            uart_println(debug_buf);

            if (right_distance > 0.0 && right_distance < RIGHT_WALL_LOST_IN) {
                uart_println("Wall found!");
                bad_reading_count = 0;
                last_front_check = millis();
                state = STATE_RUNNING;
            }
            break;

        case STATE_EMERGENCY_STOP:
            // Back up and pivot away from the wall
            motor_stop_all();
            uart_println("EMERGENCY - backing up");
            _delay_ms(100);

            set_motor_speed(MOTOR_LEFT,  0.18, BACKWARD);
            set_motor_speed(MOTOR_RIGHT, 0.18, BACKWARD);
            _delay_ms(200);

            motor_stop_all();
            _delay_ms(50);

            uart_println("Turning away from wall");
            motor_turn_left_inplace(SPEED_TURN);
            _delay_ms(150);

            motor_stop_all();
            _delay_ms(50);

            right_distance = apply_filter(take_measurement());

            snprintf(debug_buf, sizeof(debug_buf), "After correction R: %.2fin", right_distance);
            uart_println(debug_buf);

            last_front_check = millis();
            state = STATE_RUNNING;
            break;

        default:
            state = STATE_STARTUP;
            break;
        }

        _delay_ms(10);
    }

    return 0;
}
