/*
 * Host tests: the STM32 port must behave like robot_control.ino and speak the
 * exact format the myrobot_hardware plugin reads/writes.
 *   ./run_tests.sh
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "robot.h"

static int failures = 0;
#define CHECK(cond)                                                       \
    do {                                                                  \
        if (!(cond)) {                                                    \
            printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);      \
            failures++;                                                   \
        }                                                                 \
    } while (0)
#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

static void send(robot_t *r, const char *s, uint32_t now)
{
    while (*s) robot_rx_char(r, *s++, now);
}

static void test_float_format(void)
{
    printf("float format (Arduino Serial.print(x, 3))\n");
    char b[32];
    arduino_format_float(b, sizeof b, 1.2345f, 3);
    CHECK(strcmp(b, "1.235") == 0 || strcmp(b, "1.234") == 0);
    arduino_format_float(b, sizeof b, 0.0f, 3);
    CHECK(strcmp(b, "0.000") == 0);
    arduino_format_float(b, sizeof b, -0.0001f, 3);
    CHECK(strcmp(b, "-0.000") == 0); /* Arduino prints the sign */
    arduino_format_float(b, sizeof b, -4.5f, 3);
    CHECK(strcmp(b, "-4.500") == 0);
    arduino_format_float(b, sizeof b, 12.0f, 3);
    CHECK(strcmp(b, "12.000") == 0);
}

static void test_command_from_plugin(void)
{
    printf("command parse (plugin write(): \"L:%%.3f,R:%%.3f\\n\")\n");
    robot_t r;
    robot_init(&r, 0);
    char msg[64];
    snprintf(msg, sizeof msg, "L:%.3f,R:%.3f\n", 1.5, -2.25); /* same as std::fixed setprecision(3) */
    send(&r, msg, 10);
    CHECK_NEAR(r.left_target_vel, 1.5f, 1e-6f);
    CHECK_NEAR(r.right_target_vel, -2.25f, 1e-6f);
    CHECK(r.last_command_time == 10);

    /* missing R: -> ignored */
    send(&r, "L:9.0\n", 20);
    CHECK_NEAR(r.left_target_vel, 1.5f, 1e-6f);
    CHECK(r.last_command_time == 10);

    /* \r also ends a line, empty lines ignored */
    send(&r, "\r\nL:0.5,R:0.5\r", 30);
    CHECK_NEAR(r.left_target_vel, 0.5f, 1e-6f);
    CHECK(r.last_command_time == 30);
}

static void test_overflow(void)
{
    printf("64-byte line buffer, extra chars dropped\n");
    robot_t r;
    robot_init(&r, 0);
    char line[128];
    memset(line, 'x', 70);
    strcpy(line + 70, "L:1,R:1\n"); /* L:/R: fall past byte 63 -> dropped */
    send(&r, line, 5);
    CHECK(r.last_command_time == 0);
    CHECK(r.cmd_idx == 0);
    send(&r, "L:1,R:2\n", 6);
    CHECK_NEAR(r.right_target_vel, 2.0f, 1e-6f);
}

static void test_feedback_matches_plugin_sscanf(void)
{
    printf("feedback line parses with the plugin sscanf()\n");
    robot_t r;
    robot_init(&r, 0);
    robot_output_t out;
    /* raw encoder counts: left wired inverted like the .ino */
    robot_step(&r, 20, 90, -45, &out);
    CHECK(out.feedback_ready);
    CHECK(out.feedback[out.feedback_len - 1] == '\n');

    long lt, rt;
    double lv, rv;
    int n = sscanf(out.feedback, "L:%ld,%lf,R:%ld,%lf", &lt, &lv, &rt, &rv);
    CHECK(n == 4);
    CHECK(lt == -90); /* LEFT_ENC_SIGN = -1 */
    CHECK(rt == -45);
    /* 90 ticks in 20 ms -> 4500 t/s -> 4500*2pi/900 = 31.416 rad/s */
    CHECK_NEAR(lv, -31.416, 0.002);
    CHECK_NEAR(rv, -15.708, 0.002);
    printf("  line: %s", out.feedback);
}

static void test_control_math(void)
{
    printf("PI + feedforward, PID_v1 100 ms gating\n");
    robot_t r;
    robot_init(&r, 0);
    robot_output_t out;

    send(&r, "L:5.000,R:-5.000\n", 0);

    /* t=20: first control step. PID_v1 lastTime = boot-100 -> computes now.
     * error 5: P = 15*5 = 75, I = Ki*0.1*5 = 10 -> 85
     * FF = 32 + 7*5 = 67 -> 152 */
    robot_step(&r, 20, 0, 0, &out);
    CHECK(out.motors_updated);
    CHECK_NEAR(out.left_motor_pwm, 152.0f, 1e-3f);
    CHECK_NEAR(out.right_motor_pwm, -152.0f, 1e-3f);

    /* t=40..100: PID output frozen (SampleTime 100 ms), FF unchanged */
    send(&r, "L:5.000,R:-5.000\n", 30);
    robot_step(&r, 40, 0, 0, &out);
    CHECK_NEAR(out.left_motor_pwm, 152.0f, 1e-3f);

    /* t=120: second compute. I = 10 + 10 = 20 -> 75+20+67 = 162 */
    for (uint32_t t = 60; t <= 120; t += 20) {
        send(&r, "L:5.000,R:-5.000\n", t);
        robot_step(&r, t, 0, 0, &out);
    }
    CHECK_NEAR(out.left_motor_pwm, 162.0f, 1e-3f);

    /* PID output clamps at 150, total at 255 */
    send(&r, "L:40.0,R:0.0\n", 130);
    robot_step(&r, 140, 0, 0, &out);
    robot_step(&r, 220, 0, 0, &out);
    CHECK_NEAR(out.left_motor_pwm, 255.0f, 1e-3f);
    CHECK(r.left_pwm <= 150.0f);
    /* zero target -> zero output on that wheel */
    CHECK_NEAR(out.right_motor_pwm, 0.0f, 1e-6f);
}

static void test_watchdog(void)
{
    printf("watchdog: no command for >500 ms -> stop\n");
    robot_t r;
    robot_init(&r, 0);
    robot_output_t out;
    send(&r, "L:3,R:3\n", 0);
    robot_step(&r, 20, 0, 0, &out);
    CHECK(out.left_motor_pwm > 0.0f);

    robot_step(&r, 500, 0, 0, &out); /* exactly 500: still alive (> not >=) */
    CHECK(!r.watchdog_tripped);
    robot_step(&r, 520, 0, 0, &out);
    CHECK(r.watchdog_tripped);
    CHECK_NEAR(out.left_motor_pwm, 0.0f, 1e-6f);
    CHECK_NEAR(out.right_motor_pwm, 0.0f, 1e-6f);

    send(&r, "L:1,R:1\n", 530);
    robot_step(&r, 540, 0, 0, &out);
    CHECK(!r.watchdog_tripped);
}

static void test_timing(void)
{
    printf("50 Hz control and feedback\n");
    robot_t r;
    robot_init(&r, 1000);
    robot_output_t out;
    robot_step(&r, 1019, 0, 0, &out);
    CHECK(!out.motors_updated && !out.feedback_ready);
    robot_step(&r, 1020, 0, 0, &out);
    CHECK(out.motors_updated && out.feedback_ready);
    robot_step(&r, 1021, 0, 0, &out);
    CHECK(!out.motors_updated && !out.feedback_ready);
}

static void test_parser_rejects_garbage(void)
{
    printf("parser: NaN/inf/truncated/merged lines rejected, watchdog not fed\n");
    robot_t r;
    robot_init(&r, 0);
    send(&r, "L:1.000,R:1.000\n", 10);
    const char *bad[] = {"L:nan,R:0\n", "L:inf,R:1\n", "L:5.0,R:\n", "L:,R:1\n",
                         "L:1,R:2L:3,R:4\n", "R:1,L:1\n", "L:1;R:1\n", "L:1e3,R:1\n",
                         "L:-,R:1\n", "xL:1,R:1\n"};
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        send(&r, bad[i], 20 + (uint32_t)i);
        CHECK_NEAR(r.left_target_vel, 1.0f, 1e-6f);
        CHECK_NEAR(r.right_target_vel, 1.0f, 1e-6f);
        CHECK(r.last_command_time == 10);
    }
    CHECK(r.cmd_rejected == sizeof bad / sizeof bad[0]);
    send(&r, "L:-0.250,R:+3 \n", 50); /* sign + trailing space ok */
    CHECK_NEAR(r.left_target_vel, -0.25f, 1e-6f);
    CHECK_NEAR(r.right_target_vel, 3.0f, 1e-6f);
    send(&r, "L:99,R:-99\n", 60); /* clamped to URDF limit */
    CHECK_NEAR(r.left_target_vel, MAX_TARGET_VEL, 1e-6f);
    CHECK_NEAR(r.right_target_vel, -MAX_TARGET_VEL, 1e-6f);
}

static void test_integrator_reset_on_stop(void)
{
    printf("integrator: reset while stopped, restart computes immediately\n");
    robot_t r;
    robot_init(&r, 0);
    robot_output_t out;
    /* wheel stalled (0 ticks) at 5 rad/s for 1 s: integral winds up */
    uint32_t t = 0;
    for (t = 20; t <= 1000; t += 20) {
        send(&r, "L:5.000,R:5.000\n", t);
        robot_step(&r, t, 0, 0, &out);
    }
    CHECK(r.left_pid.output_sum > 50.0f);

    /* stop, and the robot gets pushed backwards while stopped */
    int32_t ticks = 0;
    for (; t <= 1400; t += 20) {
        send(&r, "L:0.000,R:0.000\n", t);
        ticks += 30;
        robot_step(&r, t, -ticks, ticks, &out); /* left raw inverted */
        CHECK_NEAR(out.left_motor_pwm, 0.0f, 1e-6f);
    }
    CHECK_NEAR(r.left_pid.output_sum, 0.0f, 1e-6f);

    /* restart slowly: no stale integral, PID runs this very step */
    send(&r, "L:1.000,R:1.000\n", t);
    robot_step(&r, t, -ticks, ticks, &out);
    /* measured ~0 (no new ticks): P = 15*1, I = 2*1 -> 17, FF = 39 -> 56 */
    CHECK_NEAR(out.left_motor_pwm, 56.0f, 0.5f);
}

static void test_antiwindup(void)
{
    printf("anti-windup: PID + FF never exceeds 255, integral bounded\n");
    robot_t r;
    robot_init(&r, 0);
    robot_output_t out;
    for (uint32_t t = 20; t <= 2000; t += 20) {
        send(&r, "L:20.000,R:20.000\n", t);
        robot_step(&r, t, 0, 0, &out);
    }
    /* FF = 32 + 7*20 = 172 -> PID limited to 83 */
    CHECK_NEAR(out.left_motor_pwm, 255.0f, 1e-3f);
    CHECK(r.left_pid.output_sum <= 83.0f + 1e-3f);
}

int main(void)
{
    test_float_format();
    test_command_from_plugin();
    test_overflow();
    test_feedback_matches_plugin_sscanf();
    test_control_math();
    test_watchdog();
    test_timing();
    test_parser_rejects_garbage();
    test_integrator_reset_on_stop();
    test_antiwindup();
    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nall checks passed\n");
    return 0;
}
