#include "tuning.h"

#include <string.h>

#define VALUE_COUNT 5

static const char *const NAMES[VALUE_COUNT] = {"P:", "I:", "D:", "KS:", "KV:"};
static const float LIMITS[VALUE_COUNT] = {TUNING_MAX_KP, TUNING_MAX_KI, TUNING_MAX_KD,
                                          TUNING_MAX_KS, TUNING_MAX_KV};

void tuning_init(tuning_t *t, uint32_t now_ms)
{
    t->last_values_time = now_ms;
    t->values_due = true;
}

static bool parse_values(const char *line, char side, float values[VALUE_COUNT])
{
    for (int i = 0; i < VALUE_COUNT; ++i) {
        size_t name_len = strlen(NAMES[i]);
        if (i > 0 && *line++ != ',') return false;
        if (*line++ != side || strncmp(line, NAMES[i], name_len) != 0) return false;
        line = parse_decimal(line + name_len, &values[i]);
        if (!line || !(values[i] >= 0.0f && values[i] <= LIMITS[i])) return false;
    }
    while (*line == ' ') line++;
    return *line == '\0';
}

static bool set_values(robot_t *r, const char *line)
{
    float v[VALUE_COUNT];
    bool left = line[0] == 'L';
    if (!parse_values(line, left ? 'L' : 'R', v)) return false;
    pid_set_tunings(left ? &r->left_pid : &r->right_pid, v[0], v[1], v[2], PID_P_ON_E);
    *(left ? &r->left_ff : &r->right_ff) = (feedforward_t){.ks = v[3], .kv = v[4]};
    return true;
}

bool tuning_rx_char(tuning_t *t, robot_t *r, char c, uint32_t now_ms)
{
    uint32_t rejected = r->cmd_rejected;
    bool overflow = r->cmd_overflow;
    bool accepted = robot_rx_char(r, c, now_ms);
    if (r->cmd_rejected != rejected && !overflow) {
        set_values(r, r->cmd_buf);
        t->values_due = true;
    }
    return accepted;
}

static size_t append(char *dst, size_t cap, size_t pos, char separator, float number,
                     uint8_t digits)
{
    if (pos + 1 >= cap) return pos;
    dst[pos++] = separator;
    return pos + arduino_format_float(dst + pos, cap - pos, number, digits);
}

static size_t append_wheel_log(char *dst, size_t cap, size_t pos, float wanted, float real,
                               float power, float pid)
{
    pos = append(dst, cap, pos, ',', wanted, 3);
    pos = append(dst, cap, pos, ',', real, 3);
    pos = append(dst, cap, pos, ',', power, 1);
    return append(dst, cap, pos, ',', power - pid, 1);
}

static size_t append_values(char *dst, size_t cap, size_t pos, char separator,
                            const pid_v1_t *pid, const feedforward_t *ff)
{
    pos = append(dst, cap, pos, separator, pid->disp_kp, 3);
    pos = append(dst, cap, pos, ',', pid->disp_ki, 3);
    pos = append(dst, cap, pos, ',', pid->disp_kd, 3);
    pos = append(dst, cap, pos, ',', ff->ks, 3);
    return append(dst, cap, pos, ',', ff->kv, 3);
}

static size_t finish(char *dst, size_t cap, size_t pos)
{
    if (pos + 1 >= cap) return 0;
    dst[pos++] = '\n';
    dst[pos] = '\0';
    return pos;
}

size_t tuning_step(tuning_t *t, const robot_t *r, const robot_output_t *out,
                   uint32_t now_ms, char *dst, size_t cap)
{
    if (out->motors_updated) {
        size_t pos = 2;
        memcpy(dst, "T:", pos);
        pos += arduino_format_long(dst + pos, cap - pos, (long)now_ms);
        pos = append_wheel_log(dst, cap, pos, r->left_target_vel, r->left_measured_vel,
                               out->left_motor_pwm, r->left_pwm);
        pos = append_wheel_log(dst, cap, pos, r->right_target_vel, r->right_measured_vel,
                               out->right_motor_pwm, r->right_pwm);
        return finish(dst, cap, pos);
    }
    if (t->values_due || now_ms - t->last_values_time >= TUNING_VALUES_INTERVAL_MS) {
        t->values_due = false;
        t->last_values_time = now_ms;
        dst[0] = 'G';
        size_t pos = append_values(dst, cap, 1, ':', &r->left_pid, &r->left_ff);
        pos = append_values(dst, cap, pos, ',', &r->right_pid, &r->right_ff);
        return finish(dst, cap, pos);
    }
    return 0;
}
