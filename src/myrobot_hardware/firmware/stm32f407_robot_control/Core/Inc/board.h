#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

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
