/*
 * Robot control configuration.
 *
 * Every value below is copied from firmware/robot_control/robot_control.ino
 * so the STM32F407VG port behaves exactly like the Arduino firmware.
 * Change gains here, not in the control code.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------------- Encoders ---------------- */
#define TICKS_PER_REV 900.0f /* same as the .ino (4x quadrature) */
#define LEFT_ENC_SIGN (-1)   /* .ino: currentLeftTicks = -leftEncoder.read() */
#define RIGHT_ENC_SIGN (+1)

/* ---------------- Timing (ms) ---------------- */
#define CONTROL_INTERVAL_MS 20u  /* 50 Hz control loop */
#define FEEDBACK_INTERVAL_MS 20u /* 50 Hz feedback */
#define CMD_TIMEOUT_MS 500u      /* watchdog */

/* alpha = 1.0 unfiltered, 0.2-0.4 low-pass */
#define VELOCITY_FILTER_ALPHA 1.0f

/* ---------------- Feedforward (PWM units, 0..255) ---------------- */
#define KS_L 32.0f
#define KV_L 7.0f
#define KS_R 32.0f
#define KV_R 7.0f

/* ---------------- PID (Arduino PID_v1 semantics) ---------------- */
#define KP_L 15.0f
#define KI_L 20.0f
#define KD_L 0.0f
#define KP_R 15.0f
#define KI_R 20.0f
#define KD_R 0.0f
#define PID_OUT_MIN (-150.0f)
#define PID_OUT_MAX (150.0f)
/* PID_v1 default SampleTime. The .ino never calls SetSampleTime(), so the
 * PID only recomputes every 100 ms even though the loop runs at 50 Hz.
 * Kept at 100 for .ino parity. Set 20u to compute every control step
 * (then consider VELOCITY_FILTER_ALPHA < 1: 1 tick of jitter = 0.35 rad/s). */
#define PID_SAMPLE_TIME_MS 100u

/* Reset each wheel's PI integrator while its target is 0 (stop or watchdog).
 * The .ino keeps the integrator running, so a stale integral comes back on
 * the next move. 1 = fixed behaviour, 0 = exact .ino behaviour. */
#define PID_RESET_ON_STOP 1

/* Command limits (rad/s): same as max_wheel_vel in src/myrobot_bringup/config/robot.yaml. */
#define MAX_TARGET_VEL 20.0f

/* ---------------- Output ---------------- */
#define PWM_MAX 255.0f       /* analogWrite() range */
#define TARGET_EPSILON 0.001f

/* ---------------- Serial ---------------- */
#define SERIAL_BAUD 115200u
#define CMD_BUFFER_SIZE 64u /* .ino: static char buffer[64] */

#endif /* CONFIG_H */
