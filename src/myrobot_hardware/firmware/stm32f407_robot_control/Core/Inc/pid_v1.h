/*
 * C port of Brett Beauregard's Arduino PID_v1 library (v1.2.x), the one used
 * by robot_control.ino. Same math, same SampleTime gating, same clamping.
 * The only change: the current time is passed in instead of calling millis().
 */
#ifndef PID_V1_H
#define PID_V1_H

#include <stdbool.h>
#include <stdint.h>

#define PID_MANUAL 0
#define PID_AUTOMATIC 1
#define PID_DIRECT 0
#define PID_REVERSE 1
#define PID_P_ON_M 0
#define PID_P_ON_E 1

typedef struct {
    float disp_kp, disp_ki, disp_kd;
    float kp, ki, kd;
    int controller_direction;
    int p_on;
    bool p_on_e;

    float *input;
    float *output;
    float *setpoint;

    uint32_t last_time;
    float output_sum, last_input;

    uint32_t sample_time;
    float out_min, out_max;
    bool in_auto;
} pid_v1_t;

/* PID(&Input, &Output, &Setpoint, Kp, Ki, Kd, P_ON_E, Direction) */
void pid_init(pid_v1_t *p, float *input, float *output, float *setpoint,
              float kp, float ki, float kd, int p_on, int direction, uint32_t now_ms);

bool pid_compute(pid_v1_t *p, uint32_t now_ms);
void pid_set_mode(pid_v1_t *p, int mode);
void pid_set_output_limits(pid_v1_t *p, float min, float max);
void pid_set_tunings(pid_v1_t *p, float kp, float ki, float kd, int p_on);
void pid_set_sample_time(pid_v1_t *p, uint32_t new_sample_time_ms);
void pid_set_controller_direction(pid_v1_t *p, int direction);

#endif /* PID_V1_H */
