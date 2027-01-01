#ifndef TUNING_H
#define TUNING_H

#include "robot.h"

#define TUNING_MAX_KP 100.0f
#define TUNING_MAX_KI 200.0f
#define TUNING_MAX_KD 5.0f
#define TUNING_MAX_KS 100.0f
#define TUNING_MAX_KV 30.0f

#define TUNING_VALUES_INTERVAL_MS 1000u
#define TUNING_LINE_SIZE 112u

typedef struct {
    uint32_t last_values_time;
    bool values_due;
} tuning_t;

void tuning_init(tuning_t *t, uint32_t now_ms);

bool tuning_rx_char(tuning_t *t, robot_t *r, char c, uint32_t now_ms);

size_t tuning_step(tuning_t *t, const robot_t *r, const robot_output_t *out,
                   uint32_t now_ms, char *dst, size_t cap);

#endif
