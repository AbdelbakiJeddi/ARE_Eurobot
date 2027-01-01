/*
 * Hardware-free port of robot_control.ino (setup/loop logic).
 *
 * The board layer feeds it time, received bytes and raw encoder counts, and
 * applies the motor PWM it returns. Everything here compiles on the host too,
 * so tests/ can check it against the Arduino behaviour.
 */
#ifndef ROBOT_H
#define ROBOT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "pid_v1.h"

typedef struct {
    float ks, kv;
} feedforward_t;

typedef struct {
    /* encoders (ticks) */
    int32_t last_left_ticks, last_right_ticks;
    int32_t current_left_ticks, current_right_ticks;

    /* timing */
    uint32_t last_control_time, last_feedback_time, last_command_time;

    /* setpoints and feedback (rad/s) */
    float left_target_vel, right_target_vel;
    float left_measured_vel, right_measured_vel;

    /* PID outputs (PWM units) */
    float left_pwm, right_pwm;

    pid_v1_t left_pid, right_pid;
    feedforward_t left_ff, right_ff;

    /* serial line assembler */
    char cmd_buf[CMD_BUFFER_SIZE];
    uint8_t cmd_idx;
    bool cmd_overflow; /* line longer than the buffer: drop it whole */
    uint32_t cmd_rejected; /* malformed lines seen (debug counter) */

    bool watchdog_tripped; /* for the status LED only */
} robot_t;

typedef struct {
    bool motors_updated;    /* true when the 50 Hz control step ran */
    float left_motor_pwm;   /* -255..255, pass to board_set_left_motor() */
    float right_motor_pwm;
    bool feedback_ready;    /* true when feedback[] holds a line to send */
    char feedback[64];
    size_t feedback_len;
} robot_output_t;

/* setup() */
void robot_init(robot_t *r, uint32_t now_ms);

/* readCommand(): feed one received byte. Returns true when a valid
 * "L:<v>,R:<v>" line was accepted. Lines must match that format exactly
 * (optional trailing spaces); anything else, NaN/inf, or a line longer
 * than the buffer is rejected and does NOT feed the watchdog. */
bool robot_rx_char(robot_t *r, char c, uint32_t now_ms);

/* Rest of loop(): watchdog, 50 Hz control, 50 Hz feedback.
 * raw_left/right = encoder counts as the Encoder library would return them
 * (before the LEFT/RIGHT_ENC_SIGN inversion). */
void robot_step(robot_t *r, uint32_t now_ms, int32_t raw_left, int32_t raw_right,
                robot_output_t *out);

/* Strict, allocation-free decimal parser: [+-]digits[.digits].
 * Returns pointer past the number, or NULL if no valid number. */
const char *parse_decimal(const char *s, float *out);

/* Arduino Serial.print(float, digits) formatting. Returns chars written. */
size_t arduino_format_float(char *dst, size_t cap, float number, uint8_t digits);
size_t arduino_format_long(char *dst, size_t cap, long number);

/* "L:<ticks>,<vel>,R:<ticks>,<vel>\n" exactly like sendFeedback(). */
size_t robot_format_feedback(const robot_t *r, char *dst, size_t cap);

#endif /* ROBOT_H */
