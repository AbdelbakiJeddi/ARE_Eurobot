/*
 * STM32F407VG board layer (STM32F4DISCOVERY pinout, 8 MHz HSE).
 *
 *  Function            Pin    Peripheral        .ino equivalent
 *  ------------------  -----  ----------------  ---------------
 *  Right motor PWM     PE9    TIM1_CH1          L298N enA (D10)
 *  Left  motor PWM     PE11   TIM1_CH2          L298N enB (D9)
 *  Right IN1 / IN2     PE7 / PE8   GPIO         D7 / D8
 *  Left  IN3 / IN4     PE10 / PE12 GPIO         D6 / D5
 *  Left  encoder A/B   PA15 / PB3  TIM2 enc     D2 / A1
 *  Right encoder A/B   PB4  / PB5  TIM3 enc     D3 / D4
 *  Serial TX / RX      PA2  / PA3  USART2       USB serial
 *  LED green  PD12     heartbeat
 *  LED orange PD13     command received
 *  LED red    PD14     watchdog tripped (no command for 500 ms)
 */
#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* PWM frequency. The Arduino Uno runs pins 9/10 at ~490 Hz and the
 * feedforward gains (kS, kV) were measured at that frequency, so keep it. */
#define BOARD_PWM_FREQ_HZ 490u

/* Hardware watchdog: MCU resets if the main loop stalls this long. */
#define BOARD_IWDG_TIMEOUT_MS 100u

void board_init(void);
uint32_t board_millis(void);

/* setLeftMotor()/setRightMotor(): pwm in -255..255 */
void board_set_left_motor(float pwm);
void board_set_right_motor(float pwm);
void board_stop_motors(void);

/* Cumulative quadrature counts (4x), like Encoder::read() */
int32_t board_encoder_left(void);
int32_t board_encoder_right(void);

/* Interrupt-driven serial, non-blocking like Arduino Serial */
bool board_serial_read(char *c);
/* Returns bytes queued: len, or 0 if the line did not fit (dropped). */
size_t board_serial_write(const char *data, size_t len);

void board_led_heartbeat(bool on);
void board_led_command(bool on);
void board_led_watchdog(bool on);

/* Fail-safe: motors off using registers only (callable from fault handlers). */
void board_emergency_stop(void);
void board_watchdog_start(void);
void board_watchdog_kick(void);

/* called from stm32f4xx_it.c */
void board_usart2_irq(void);

#endif /* BOARD_H */
