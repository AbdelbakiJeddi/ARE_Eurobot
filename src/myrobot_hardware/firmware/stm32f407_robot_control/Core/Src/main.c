/*
 * STM32F407VG port of firmware/robot_control/robot_control.ino.
 *
 * Same serial protocol as the Arduino, so the myrobot_hardware base_node
 * works unchanged:
 *   host -> MCU  "L:<rad/s>,R:<rad/s>\n"
 *   MCU -> host  "L:<ticks>,<rad/s>,R:<ticks>,<rad/s>\n"  every 20 ms
 */
#include "board.h"
#include "robot.h"

#ifdef TUNING_BUILD
#include "tuning.h"
#define BLINK_MS 100u
static tuning_t tuning;
#else
#define BLINK_MS 500u
#endif

static robot_t robot;

static bool receive(char c)
{
#ifdef TUNING_BUILD
    return tuning_rx_char(&tuning, &robot, c, board_millis());
#else
    return robot_rx_char(&robot, c, board_millis());
#endif
}

int main(void)
{
    /* ================= setup() ================= */
    board_init();
    board_stop_motors();
    robot_init(&robot, board_millis());
#ifdef TUNING_BUILD
    tuning_init(&tuning, board_millis());
#endif
    board_watchdog_start();

    uint32_t last_blink = board_millis();
    uint32_t last_cmd_led = 0;
    bool blink = false;

    /* ================= loop() ================= */
    while (1) {
        board_watchdog_kick();

        /* readCommand() */
        char c;
        while (board_serial_read(&c)) {
            if (receive(c)) {
                last_cmd_led = board_millis();
            }
        }

        uint32_t now = board_millis();

        robot_output_t out;
        robot_step(&robot, now, board_encoder_left(), board_encoder_right(), &out);

        if (out.motors_updated) {
            board_set_left_motor(out.left_motor_pwm);
            board_set_right_motor(out.right_motor_pwm);
        }
        if (out.feedback_ready) {
            board_serial_write(out.feedback, out.feedback_len);
        }
#ifdef TUNING_BUILD
        char line[TUNING_LINE_SIZE];
        board_serial_write(line, tuning_step(&tuning, &robot, &out, now, line, sizeof(line)));
#endif

        /* status LEDs (not in the .ino, no effect on control) */
        if (now - last_blink >= BLINK_MS) {
            blink = !blink;
            board_led_heartbeat(blink);
            last_blink = now;
        }
        board_led_command(now - last_cmd_led < 50u);
        board_led_watchdog(robot.watchdog_tripped);
    }
}
