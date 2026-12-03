#include "pid_v1.h"

static void pid_initialize(pid_v1_t *p)
{
    p->output_sum = *p->output;
    p->last_input = *p->input;
    if (p->output_sum > p->out_max) p->output_sum = p->out_max;
    else if (p->output_sum < p->out_min) p->output_sum = p->out_min;
}

void pid_init(pid_v1_t *p, float *input, float *output, float *setpoint,
              float kp, float ki, float kd, int p_on, int direction, uint32_t now_ms)
{
    p->output = output;
    p->input = input;
    p->setpoint = setpoint;
    p->in_auto = false;
    p->output_sum = 0.0f;
    p->last_input = 0.0f;
    p->out_min = 0.0f;
    p->out_max = 0.0f;

    pid_set_output_limits(p, 0.0f, 255.0f); /* default limits, like Arduino */

    p->sample_time = 100; /* default Controller Sample Time is 0.1 seconds */

    p->controller_direction = PID_DIRECT;
    pid_set_controller_direction(p, direction);
    pid_set_tunings(p, kp, ki, kd, p_on);

    p->last_time = now_ms - p->sample_time;
}

bool pid_compute(pid_v1_t *p, uint32_t now_ms)
{
    if (!p->in_auto) return false;
    uint32_t time_change = now_ms - p->last_time;
    if (time_change >= p->sample_time) {
        float input = *p->input;
        float error = *p->setpoint - input;
        float d_input = input - p->last_input;
        p->output_sum += p->ki * error;

        if (!p->p_on_e) p->output_sum -= p->kp * d_input;

        if (p->output_sum > p->out_max) p->output_sum = p->out_max;
        else if (p->output_sum < p->out_min) p->output_sum = p->out_min;

        float output;
        if (p->p_on_e) output = p->kp * error;
        else output = 0.0f;

        output += p->output_sum - p->kd * d_input;

        if (output > p->out_max) output = p->out_max;
        else if (output < p->out_min) output = p->out_min;
        *p->output = output;

        p->last_input = input;
        p->last_time = now_ms;
        return true;
    }
    return false;
}

void pid_set_tunings(pid_v1_t *p, float kp, float ki, float kd, int p_on)
{
    if (kp < 0 || ki < 0 || kd < 0) return;

    p->p_on = p_on;
    p->p_on_e = (p_on == PID_P_ON_E);

    p->disp_kp = kp;
    p->disp_ki = ki;
    p->disp_kd = kd;

    float sample_time_in_sec = ((float)p->sample_time) / 1000.0f;
    p->kp = kp;
    p->ki = ki * sample_time_in_sec;
    p->kd = kd / sample_time_in_sec;

    if (p->controller_direction == PID_REVERSE) {
        p->kp = (0 - p->kp);
        p->ki = (0 - p->ki);
        p->kd = (0 - p->kd);
    }
}

void pid_set_sample_time(pid_v1_t *p, uint32_t new_sample_time_ms)
{
    if (new_sample_time_ms > 0) {
        float ratio = (float)new_sample_time_ms / (float)p->sample_time;
        p->ki *= ratio;
        p->kd /= ratio;
        p->sample_time = new_sample_time_ms;
    }
}

void pid_set_output_limits(pid_v1_t *p, float min, float max)
{
    if (min >= max) return;
    p->out_min = min;
    p->out_max = max;

    if (p->in_auto) {
        if (*p->output > p->out_max) *p->output = p->out_max;
        else if (*p->output < p->out_min) *p->output = p->out_min;

        if (p->output_sum > p->out_max) p->output_sum = p->out_max;
        else if (p->output_sum < p->out_min) p->output_sum = p->out_min;
    }
}

void pid_set_mode(pid_v1_t *p, int mode)
{
    bool new_auto = (mode == PID_AUTOMATIC);
    if (new_auto && !p->in_auto) {
        pid_initialize(p);
    }
    p->in_auto = new_auto;
}

void pid_set_controller_direction(pid_v1_t *p, int direction)
{
    if (p->in_auto && direction != p->controller_direction) {
        p->kp = (0 - p->kp);
        p->ki = (0 - p->ki);
        p->kd = (0 - p->kd);
    }
    p->controller_direction = direction;
}
