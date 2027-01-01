#include "robot.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float constrainf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* ================= setup() ================= */

void robot_init(robot_t *r, uint32_t now_ms)
{
    memset(r, 0, sizeof(*r));

    /* PID leftPID(&left_measured_vel, &left_pwm, &left_target_vel, Kp, Ki, Kd, DIRECT)
     * Global constructors run at boot, before setup(). */
    pid_init(&r->left_pid, &r->left_measured_vel, &r->left_pwm, &r->left_target_vel,
             KP_L, KI_L, KD_L, PID_P_ON_E, PID_DIRECT, now_ms);
    pid_init(&r->right_pid, &r->right_measured_vel, &r->right_pwm, &r->right_target_vel,
             KP_R, KI_R, KD_R, PID_P_ON_E, PID_DIRECT, now_ms);

    pid_set_sample_time(&r->left_pid, PID_SAMPLE_TIME_MS);
    pid_set_sample_time(&r->right_pid, PID_SAMPLE_TIME_MS);

    pid_set_mode(&r->left_pid, PID_AUTOMATIC);
    pid_set_mode(&r->right_pid, PID_AUTOMATIC);

    pid_set_output_limits(&r->left_pid, PID_OUT_MIN, PID_OUT_MAX);
    pid_set_output_limits(&r->right_pid, PID_OUT_MIN, PID_OUT_MAX);

    r->left_ff = (feedforward_t){.ks = KS_L, .kv = KV_L};
    r->right_ff = (feedforward_t){.ks = KS_R, .kv = KV_R};

    r->last_control_time = now_ms;
    r->last_feedback_time = now_ms;
    r->last_command_time = now_ms;
}

/* ================= readCommand() ================= */

const char *parse_decimal(const char *s, float *out)
{
    bool neg = false;
    if (*s == '+' || *s == '-') neg = (*s++ == '-');

    float val = 0.0f;
    int int_digits = 0, frac_digits = 0;
    while (*s >= '0' && *s <= '9') {
        if (++int_digits > 6) return NULL; /* > 999999: not a velocity */
        val = val * 10.0f + (float)(*s++ - '0');
    }
    if (*s == '.') {
        s++;
        float scale = 0.1f;
        while (*s >= '0' && *s <= '9') {
            if (++frac_digits <= 6) val += (float)(*s - '0') * scale;
            scale *= 0.1f;
            s++;
        }
    }
    if (int_digits + frac_digits == 0) return NULL; /* "", "-", ".", "nan", "inf" */
    *out = neg ? -val : val;
    return s;
}

/* Exact "L:<num>,R:<num>" with optional trailing spaces. */
static bool parse_command(const char *line, float *left, float *right)
{
    if (line[0] != 'L' || line[1] != ':') return false;
    const char *p = parse_decimal(line + 2, left);
    if (!p || p[0] != ',' || p[1] != 'R' || p[2] != ':') return false;
    p = parse_decimal(p + 3, right);
    if (!p) return false;
    while (*p == ' ' || *p == '\t') p++;
    return *p == '\0' && isfinite(*left) && isfinite(*right);
}

bool robot_rx_char(robot_t *r, char c, uint32_t now_ms)
{
    bool accepted = false;
    if (c == '\n' || c == '\r') {
        if (r->cmd_idx > 0 || r->cmd_overflow) {
            r->cmd_buf[r->cmd_idx] = '\0';
            float l, rv;
            if (!r->cmd_overflow && parse_command(r->cmd_buf, &l, &rv)) {
                r->left_target_vel = constrainf(l, -MAX_TARGET_VEL, MAX_TARGET_VEL);
                r->right_target_vel = constrainf(rv, -MAX_TARGET_VEL, MAX_TARGET_VEL);
                r->last_command_time = now_ms;
                accepted = true;
            } else {
                r->cmd_rejected++;
            }
            r->cmd_idx = 0;
            r->cmd_overflow = false;
        }
    } else if (r->cmd_idx < sizeof(r->cmd_buf) - 1) {
        r->cmd_buf[r->cmd_idx++] = c;
    } else {
        r->cmd_overflow = true; /* drop the whole line, not just the tail */
    }
    return accepted;
}

/* ================= calculateVelocity() ================= */

static void calculate_velocity(robot_t *r, float dt, int32_t raw_left, int32_t raw_right)
{
    if (dt <= 0.0001f) return;

    r->current_left_ticks = LEFT_ENC_SIGN * raw_left;
    r->current_right_ticks = RIGHT_ENC_SIGN * raw_right;

    int32_t d_left = r->current_left_ticks - r->last_left_ticks;
    int32_t d_right = r->current_right_ticks - r->last_right_ticks;

    r->last_left_ticks = r->current_left_ticks;
    r->last_right_ticks = r->current_right_ticks;

    float left_tps = (float)d_left / dt;
    float right_tps = (float)d_right / dt;

    float left_vel_raw = left_tps * 2.0f * (float)M_PI / TICKS_PER_REV;
    float right_vel_raw = right_tps * 2.0f * (float)M_PI / TICKS_PER_REV;

    r->left_measured_vel = VELOCITY_FILTER_ALPHA * left_vel_raw +
                           (1.0f - VELOCITY_FILTER_ALPHA) * r->left_measured_vel;
    r->right_measured_vel = VELOCITY_FILTER_ALPHA * right_vel_raw +
                            (1.0f - VELOCITY_FILTER_ALPHA) * r->right_measured_vel;
}

static float feedforward(const feedforward_t *ff, float target)
{
    if (fabsf(target) <= TARGET_EPSILON) return 0.0f;
    return (target > 0 ? ff->ks : -ff->ks) + (ff->kv * target);
}

/* One wheel's PI step.
 * - Stopped (target ~0): integrator held at 0 (PID_RESET_ON_STOP).
 * - Restart: PID re-initialised from 0 and computed right away, instead of
 *   waiting up to one PID period with a stale integral.
 * - Anti-windup: PID limits shrink so PID + feedforward never asks for more
 *   than +-PWM_MAX; the integral cannot wind up behind a saturated output. */
static void pid_wheel_update(pid_v1_t *pid, float *pid_out, float target, float ff,
                             uint32_t now)
{
#if PID_RESET_ON_STOP
    if (fabsf(target) < TARGET_EPSILON) {
        pid_set_mode(pid, PID_MANUAL);
        pid->output_sum = 0.0f;
        *pid_out = 0.0f;
        return;
    }
    if (!pid->in_auto) {
        *pid_out = 0.0f;
        pid_set_mode(pid, PID_AUTOMATIC); /* output_sum = 0, last_input = now */
        pid->last_time = now - pid->sample_time; /* compute this step */
    }
#endif
    float lo = PID_OUT_MIN, hi = PID_OUT_MAX;
    if (-PWM_MAX - ff > lo) lo = -PWM_MAX - ff;
    if (PWM_MAX - ff < hi) hi = PWM_MAX - ff;
    if (hi > lo) pid_set_output_limits(pid, lo, hi);
    pid_compute(pid, now);
}

/* ================= loop() minus readCommand() ================= */

void robot_step(robot_t *r, uint32_t now, int32_t raw_left, int32_t raw_right,
                robot_output_t *out)
{
    out->motors_updated = false;
    out->feedback_ready = false;
    out->feedback_len = 0;

    /* Watchdog: stop motors if command stream stops */
    r->watchdog_tripped = (now - r->last_command_time > CMD_TIMEOUT_MS);
    if (r->watchdog_tripped) {
        r->left_target_vel = 0.0f;
        r->right_target_vel = 0.0f;
    }

    /* 50 Hz control */
    if (now - r->last_control_time >= CONTROL_INTERVAL_MS) {
        float dt = (float)(now - r->last_control_time) / 1000.0f;
        r->last_control_time = now;

        calculate_velocity(r, dt, raw_left, raw_right);

        /* Feedforward: FF = kS * sign(v) + kV * v */
        float left_ff = feedforward(&r->left_ff, r->left_target_vel);
        float right_ff = feedforward(&r->right_ff, r->right_target_vel);

        pid_wheel_update(&r->left_pid, &r->left_pwm, r->left_target_vel, left_ff, now);
        pid_wheel_update(&r->right_pid, &r->right_pwm, r->right_target_vel, right_ff, now);

        float total_left_pwm = r->left_pwm + left_ff;
        float total_right_pwm = r->right_pwm + right_ff;

        if (fabsf(r->left_target_vel) < TARGET_EPSILON) {
            total_left_pwm = 0.0f;
            r->left_pwm = 0.0f;
        }
        if (fabsf(r->right_target_vel) < TARGET_EPSILON) {
            total_right_pwm = 0.0f;
            r->right_pwm = 0.0f;
        }

        out->left_motor_pwm = constrainf(total_left_pwm, -PWM_MAX, PWM_MAX);
        out->right_motor_pwm = constrainf(total_right_pwm, -PWM_MAX, PWM_MAX);
        out->motors_updated = true;
    }

    /* Feedback */
    if (now - r->last_feedback_time >= FEEDBACK_INTERVAL_MS) {
        out->feedback_len = robot_format_feedback(r, out->feedback, sizeof(out->feedback));
        out->feedback_ready = true;
        r->last_feedback_time = now;
    }
}

/* ================= Serial.print() helpers ================= */

static size_t put_str(char *dst, size_t cap, size_t pos, const char *s)
{
    while (*s && pos + 1 < cap) dst[pos++] = *s++;
    dst[pos < cap ? pos : cap - 1] = '\0';
    return pos;
}

static size_t put_ulong(char *dst, size_t cap, size_t pos, unsigned long v)
{
    char tmp[12];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10));
        v /= 10;
    } while (v && n < (int)sizeof(tmp));
    while (n > 0 && pos + 1 < cap) dst[pos++] = tmp[--n];
    dst[pos < cap ? pos : cap - 1] = '\0';
    return pos;
}

static size_t put_long(char *dst, size_t cap, size_t pos, long v)
{
    if (v < 0) {
        pos = put_str(dst, cap, pos, "-");
        return put_ulong(dst, cap, pos, (unsigned long)(-(v + 1)) + 1u);
    }
    return put_ulong(dst, cap, pos, (unsigned long)v);
}

/* Print::printFloat() from the Arduino core */
static size_t put_float(char *dst, size_t cap, size_t pos, float number, uint8_t digits)
{
    if (isnan(number)) return put_str(dst, cap, pos, "nan");
    if (isinf(number)) return put_str(dst, cap, pos, "inf");
    if (number > 4294967040.0f) return put_str(dst, cap, pos, "ovf");
    if (number < -4294967040.0f) return put_str(dst, cap, pos, "ovf");

    if (number < 0.0f) {
        pos = put_str(dst, cap, pos, "-");
        number = -number;
    }

    float rounding = 0.5f;
    for (uint8_t i = 0; i < digits; ++i) rounding /= 10.0f;
    number += rounding;

    unsigned long int_part = (unsigned long)number;
    float remainder = number - (float)int_part;
    pos = put_ulong(dst, cap, pos, int_part);

    if (digits > 0) pos = put_str(dst, cap, pos, ".");

    while (digits-- > 0) {
        remainder *= 10.0f;
        unsigned int to_print = (unsigned int)remainder;
        pos = put_ulong(dst, cap, pos, to_print);
        remainder -= (float)to_print;
    }
    return pos;
}

size_t arduino_format_float(char *dst, size_t cap, float number, uint8_t digits)
{
    if (cap == 0) return 0;
    dst[0] = '\0';
    return put_float(dst, cap, 0, number, digits);
}

size_t arduino_format_long(char *dst, size_t cap, long number)
{
    if (cap == 0) return 0;
    return put_long(dst, cap, 0, number);
}

size_t robot_format_feedback(const robot_t *r, char *dst, size_t cap)
{
    if (cap == 0) return 0;
    size_t p = 0;
    dst[0] = '\0';
    p = put_str(dst, cap, p, "L:");
    p = put_long(dst, cap, p, (long)r->current_left_ticks);
    p = put_str(dst, cap, p, ",");
    p = put_float(dst, cap, p, r->left_measured_vel, 3);
    p = put_str(dst, cap, p, ",R:");
    p = put_long(dst, cap, p, (long)r->current_right_ticks);
    p = put_str(dst, cap, p, ",");
    p = put_float(dst, cap, p, r->right_measured_vel, 3);
    p = put_str(dst, cap, p, "\n");
    return p;
}
