#include <math.h>
#include <stdio.h>
#include <string.h>

#include "tuning.h"

static int failures = 0;
#define CHECK(cond)                                                  \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                              \
        }                                                            \
    } while (0)

static robot_t robot;
static tuning_t tuning;

static void start(void)
{
    robot_init(&robot, 0);
    tuning_init(&tuning, 0);
}

static void send(const char *s, uint32_t now)
{
    while (*s) tuning_rx_char(&tuning, &robot, *s++, now);
}

static void test_set_values(void)
{
    printf("new values change one wheel only\n");
    start();
    send("LP:12.5,LI:30,LD:0.1,LKS:22.5,LKV:5.6\n", 10);
    CHECK(robot.left_pid.disp_kp == 12.5f && robot.left_pid.disp_ki == 30.0f);
    CHECK(fabsf(robot.left_pid.disp_kd - 0.1f) < 1e-6f);
    CHECK(robot.left_ff.ks == 22.5f && fabsf(robot.left_ff.kv - 5.6f) < 1e-6f);
    CHECK(robot.right_pid.disp_kp == KP_R && robot.right_ff.ks == KS_R);
    send("RP:100.000,RI:200.000,RD:5.000,RKS:100.000,RKV:30.000\n", 20);
    CHECK(robot.right_pid.disp_ki == 200.0f && robot.right_ff.kv == 30.0f);
    CHECK(robot.left_pid.disp_kp == 12.5f);
    CHECK(robot.last_command_time == 0);
}

static void test_refuse_values(void)
{
    printf("values outside the limits or damaged lines change nothing\n");
    const char *bad[] = {
        "LP:101,LI:20,LD:0,LKS:32,LKV:7\n", "LP:15,LI:201,LD:0,LKS:32,LKV:7\n",
        "LP:15,LI:20,LD:6,LKS:32,LKV:7\n",  "LP:15,LI:20,LD:0,LKS:101,LKV:7\n",
        "LP:15,LI:20,LD:0,LKS:32,LKV:31\n", "LP:-1,LI:20,LD:0,LKS:32,LKV:7\n",
        "LP:nan,LI:20,LD:0,LKS:32,LKV:7\n", "LP:1,LI:1,LD:0,LKS:1\n",
        "LP:1,LI:1,LD:0,LKS:1,LKV:\n",      "LP:1,RI:1,LD:0,LKS:1,LKV:1\n",
        "LP:1,LI:1,LD:0,LKS:1,LKV:1,\n",    "P:1,I:1,D:0,KS:1,KV:1\n",
        "LP:1,LI:1,LD:0,LKS:1,LKV:0.00000000000000000000000000000000000000001\n"};
    start();
    robot_t before = robot;
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        send(bad[i], 10);
        CHECK(robot.left_pid.disp_kp == before.left_pid.disp_kp);
        CHECK(robot.left_pid.disp_ki == before.left_pid.disp_ki);
        CHECK(robot.left_ff.ks == before.left_ff.ks && robot.left_ff.kv == before.left_ff.kv);
    }
    CHECK(robot.last_command_time == 0);
    send("L:2.000,R:3.000\n", 30);
    CHECK(robot.left_target_vel == 2.0f && robot.last_command_time == 30);
}

static void test_messages(void)
{
    printf("log 50 times per second, values once per second\n");
    start();
    char line[TUNING_LINE_SIZE];
    robot_output_t out;
    int logs = 0, values = 0;
    for (uint32_t now = 1; now <= 2000; ++now) {
        if (now % 20 == 10) send("L:5.000,R:-5.000\n", now);
        robot_step(&robot, now, 0, 0, &out);
        size_t len = tuning_step(&tuning, &robot, &out, now, line, sizeof line);
        if (!len) continue;
        CHECK(len == strlen(line) && line[len - 1] == '\n');
        if (line[0] == 'T') {
            long ms;
            float v[8];
            CHECK(sscanf(line, "T:%ld,%f,%f,%f,%f,%f,%f,%f,%f", &ms, &v[0], &v[1], &v[2],
                         &v[3], &v[4], &v[5], &v[6], &v[7]) == 9);
            CHECK(ms == (long)now && v[0] == 5.0f && v[4] == -5.0f);
            CHECK(fabsf(v[2] - out.left_motor_pwm) < 0.06f && fabsf(v[3] - 67.0f) < 0.06f);
            CHECK(fabsf(v[6] - out.right_motor_pwm) < 0.06f && fabsf(v[7] + 67.0f) < 0.06f);
            CHECK(v[1] == 0.0f && v[5] == 0.0f);
            logs++;
        } else {
            CHECK(strcmp(line, "G:15.000,20.000,0.000,32.000,7.000,"
                               "15.000,20.000,0.000,32.000,7.000\n") == 0);
            values++;
        }
    }
    CHECK(logs == 100);
    CHECK(values == 2 || values == 3);
}

static void test_answer_after_change(void)
{
    printf("the values in use come back right after a change\n");
    start();
    char line[TUNING_LINE_SIZE];
    robot_output_t out;
    robot_step(&robot, 1, 0, 0, &out);
    CHECK(tuning_step(&tuning, &robot, &out, 1, line, sizeof line) > 0);
    CHECK(tuning_step(&tuning, &robot, &out, 2, line, sizeof line) == 0);
    send("RP:1,RI:2,RD:0,RKS:3,RKV:4\n", 3);
    robot_step(&robot, 3, 0, 0, &out);
    tuning_step(&tuning, &robot, &out, 3, line, sizeof line);
    CHECK(strstr(line, ",1.000,2.000,0.000,3.000,4.000\n"));
}

static void test_longest_lines_fit(void)
{
    printf("the longest lines fit\n");
    start();
    char line[TUNING_LINE_SIZE];
    robot_output_t out = {.motors_updated = true, .left_motor_pwm = -255.0f,
                          .right_motor_pwm = -255.0f};
    robot.left_target_vel = robot.right_target_vel = -20.0f;
    robot.left_measured_vel = robot.right_measured_vel = -123.456f;
    robot.left_pwm = robot.right_pwm = 150.0f;
    size_t log = tuning_step(&tuning, &robot, &out, 2147483647u, line, sizeof line);
    CHECK(log > 0);
    send("LP:100,LI:200,LD:5,LKS:100,LKV:30\nRP:100,RI:200,RD:5,RKS:100,RKV:30\n", 1);
    out.motors_updated = false;
    size_t values = tuning_step(&tuning, &robot, &out, 1, line, sizeof line);
    CHECK(values > 0);
    CHECK(log + values + sizeof out.feedback < 255);
}

static void test_same_motor_power_as_match(void)
{
    printf("both builds give exactly the same motor power\n");
    start();
    robot_t match;
    robot_init(&match, 0);
    char line[TUNING_LINE_SIZE];
    robot_output_t a, b;
    unsigned seed = 7;
    int32_t left = 0, right = 0;
    for (uint32_t now = 1; now <= 60000; ++now) {
        seed = seed * 1103515245u + 12345u;
        if (now % 20 == 0 && (now / 3000) % 5 != 4) {
            float l = (float)((seed >> 16) % 4000) / 100.0f - 20.0f;
            snprintf(line, sizeof line, "L:%.3f,R:%.3f\n", (double)l, (double)-l / 2);
            for (const char *c = line; *c; ++c) {
                tuning_rx_char(&tuning, &robot, *c, now);
                robot_rx_char(&match, *c, now);
            }
        }
        left += (int32_t)((seed >> 20) % 5) - 2;
        right += (int32_t)((seed >> 24) % 5) - 2;
        robot_step(&robot, now, left, right, &a);
        robot_step(&match, now, left, right, &b);
        tuning_step(&tuning, &robot, &a, now, line, sizeof line);
        CHECK(a.motors_updated == b.motors_updated && a.feedback_ready == b.feedback_ready);
        if (a.motors_updated) {
            CHECK(a.left_motor_pwm == b.left_motor_pwm);
            CHECK(a.right_motor_pwm == b.right_motor_pwm);
        }
        if (a.feedback_ready) CHECK(strcmp(a.feedback, b.feedback) == 0);
    }
}

int main(void)
{
    test_set_values();
    test_refuse_values();
    test_messages();
    test_answer_after_change();
    test_longest_lines_fit();
    test_same_motor_power_as_match();
    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nall checks passed\n");
    return 0;
}
