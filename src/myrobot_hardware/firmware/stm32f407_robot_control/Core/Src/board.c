#include "board.h"

#include <stdlib.h>

#include "config.h"
#include "stm32f4xx_hal.h"

static TIM_HandleTypeDef htim_pwm;  /* TIM1 */
static TIM_HandleTypeDef htim_encl; /* TIM2 */
static TIM_HandleTypeDef htim_encr; /* TIM3 */

/* ================= clock: HSE 8 MHz -> 168 MHz ================= */

static void error_handler(void)
{
    __disable_irq();
    board_emergency_stop();
    while (1) { /* IWDG (if started) resets the MCU */
    }
}

static void clock_init(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 336;
    osc.PLL.PLLP = RCC_PLLP_DIV2; /* 168 MHz */
    osc.PLL.PLLQ = 7;             /* 48 MHz */
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) error_handler();

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 |
                    RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4; /* 42 MHz, timers 84 MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV2; /* 84 MHz, timers 168 MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) error_handler();
}

/* ================= GPIO ================= */

#define IN1_PIN GPIO_PIN_7  /* right */
#define IN2_PIN GPIO_PIN_8  /* right */
#define IN3_PIN GPIO_PIN_10 /* left */
#define IN4_PIN GPIO_PIN_12 /* left */
#define DIR_PORT GPIOE

#define LED_PORT GPIOD
#define LED_GREEN GPIO_PIN_12
#define LED_ORANGE GPIO_PIN_13
#define LED_RED GPIO_PIN_14

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    HAL_GPIO_WritePin(DIR_PORT, IN1_PIN | IN2_PIN | IN3_PIN | IN4_PIN, GPIO_PIN_RESET);
    g.Pin = IN1_PIN | IN2_PIN | IN3_PIN | IN4_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DIR_PORT, &g);

    HAL_GPIO_WritePin(LED_PORT, LED_GREEN | LED_ORANGE | LED_RED, GPIO_PIN_RESET);
    g.Pin = LED_GREEN | LED_ORANGE | LED_RED;
    HAL_GPIO_Init(LED_PORT, &g);
}

/* ================= PWM: TIM1 CH1 (PE9, enA) / CH2 (PE11, enB) ================= */

static uint32_t pwm_period; /* ARR + 1 */

static void pwm_init(void)
{
    GPIO_InitTypeDef g = {0};
    TIM_OC_InitTypeDef oc = {0};
    TIM_BreakDeadTimeConfigTypeDef bdt = {0};

    __HAL_RCC_TIM1_CLK_ENABLE();
    g.Pin = GPIO_PIN_9 | GPIO_PIN_11;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &g);

    /* TIM1 on APB2: 168 MHz. Prescale to 1 MHz, then ARR sets frequency. */
    uint32_t tim_clk = 2u * HAL_RCC_GetPCLK2Freq();
    pwm_period = 1000000u / BOARD_PWM_FREQ_HZ;

    htim_pwm.Instance = TIM1;
    htim_pwm.Init.Prescaler = tim_clk / 1000000u - 1u;
    htim_pwm.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim_pwm.Init.Period = pwm_period - 1u;
    htim_pwm.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim_pwm.Init.RepetitionCounter = 0;
    htim_pwm.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim_pwm) != HAL_OK) error_handler();

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim_pwm, &oc, TIM_CHANNEL_1) != HAL_OK) error_handler();
    if (HAL_TIM_PWM_ConfigChannel(&htim_pwm, &oc, TIM_CHANNEL_2) != HAL_OK) error_handler();

    bdt.OffStateRunMode = TIM_OSSR_DISABLE;
    bdt.OffStateIDLEMode = TIM_OSSI_DISABLE;
    bdt.LockLevel = TIM_LOCKLEVEL_OFF;
    bdt.DeadTime = 0;
    bdt.BreakState = TIM_BREAK_DISABLE;
    bdt.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    bdt.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim_pwm, &bdt) != HAL_OK) error_handler();

    HAL_TIM_PWM_Start(&htim_pwm, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim_pwm, TIM_CHANNEL_2);
}

/* analogWrite(pin, 0..255) */
static void analog_write(uint32_t channel, int value)
{
    if (value < 0) value = 0;
    if (value > 255) value = 255;
    uint32_t ccr = ((uint32_t)value * pwm_period) / 255u;
    __HAL_TIM_SET_COMPARE(&htim_pwm, channel, ccr);
}

void board_set_right_motor(float pwm)
{
    if (pwm >= 0) {
        HAL_GPIO_WritePin(DIR_PORT, IN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(DIR_PORT, IN2_PIN, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(DIR_PORT, IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(DIR_PORT, IN2_PIN, GPIO_PIN_SET);
    }
    analog_write(TIM_CHANNEL_1, abs((int)pwm));
}

void board_set_left_motor(float pwm)
{
    if (pwm >= 0) {
        HAL_GPIO_WritePin(DIR_PORT, IN3_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(DIR_PORT, IN4_PIN, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(DIR_PORT, IN3_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(DIR_PORT, IN4_PIN, GPIO_PIN_SET);
    }
    analog_write(TIM_CHANNEL_2, abs((int)pwm));
}

void board_stop_motors(void)
{
    analog_write(TIM_CHANNEL_1, 0);
    analog_write(TIM_CHANNEL_2, 0);
}

/* ================= Encoders: TIM2 (left), TIM3 (right), 4x quadrature ================= */

static int32_t enc_left_acc, enc_right_acc;
static uint32_t enc_left_last, enc_right_last;

static void encoder_timer_init(TIM_HandleTypeDef *h, TIM_TypeDef *inst, uint32_t period)
{
    TIM_Encoder_InitTypeDef e = {0};
    h->Instance = inst;
    h->Init.Prescaler = 0;
    h->Init.CounterMode = TIM_COUNTERMODE_UP;
    h->Init.Period = period;
    h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    e.EncoderMode = TIM_ENCODERMODE_TI12; /* count both edges of A and B = 4x */
    e.IC1Polarity = TIM_ICPOLARITY_RISING;
    e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC1Prescaler = TIM_ICPSC_DIV1;
    e.IC1Filter = 6; /* small glitch filter */
    e.IC2Polarity = TIM_ICPOLARITY_RISING;
    e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC2Prescaler = TIM_ICPSC_DIV1;
    e.IC2Filter = 6;
    if (HAL_TIM_Encoder_Init(h, &e) != HAL_OK) error_handler();
    HAL_TIM_Encoder_Start(h, TIM_CHANNEL_ALL);
}

static void encoder_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP; /* Hall encoder outputs are open collector on many boards */
    g.Speed = GPIO_SPEED_FREQ_LOW;

    g.Pin = GPIO_PIN_15; /* TIM2_CH1 */
    g.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_3; /* TIM2_CH2 */
    HAL_GPIO_Init(GPIOB, &g);

    g.Pin = GPIO_PIN_4 | GPIO_PIN_5; /* TIM3_CH1 / CH2 */
    g.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOB, &g);

    encoder_timer_init(&htim_encl, TIM2, 0xFFFFFFFFu);
    encoder_timer_init(&htim_encr, TIM3, 0xFFFFu);

    enc_left_last = __HAL_TIM_GET_COUNTER(&htim_encl);
    enc_right_last = __HAL_TIM_GET_COUNTER(&htim_encr);
}

int32_t board_encoder_left(void)
{
    uint32_t now = __HAL_TIM_GET_COUNTER(&htim_encl);
    enc_left_acc += (int32_t)(now - enc_left_last); /* 32-bit counter */
    enc_left_last = now;
    return enc_left_acc;
}

int32_t board_encoder_right(void)
{
    uint32_t now = __HAL_TIM_GET_COUNTER(&htim_encr);
    enc_right_acc += (int16_t)(uint16_t)(now - enc_right_last); /* 16-bit counter */
    enc_right_last = now;
    return enc_right_acc;
}

/* ================= USART2 (PA2 TX, PA3 RX), interrupt ring buffers ================= */

#define RX_SIZE 64u  /* Arduino HardwareSerial RX buffer */
#define TX_SIZE 256u

static volatile char rx_buf[RX_SIZE];
static volatile uint16_t rx_head, rx_tail;
static volatile char tx_buf[TX_SIZE];
static volatile uint16_t tx_head, tx_tail;

static void usart2_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_USART2_CLK_ENABLE();

    g.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);

    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    USART2->CR1 = 0;
    USART2->BRR = (pclk + SERIAL_BAUD / 2u) / SERIAL_BAUD; /* oversampling 16 */
    USART2->CR2 = 0;
    USART2->CR3 = 0;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;

    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void board_usart2_irq(void)
{
    uint32_t sr = USART2->SR;

    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        char c = (char)(USART2->DR & 0xFF); /* reading DR also clears ORE */
        uint16_t next = (uint16_t)((rx_head + 1u) % RX_SIZE);
        if (next != rx_tail) { /* drop byte when full, like Arduino */
            rx_buf[rx_head] = c;
            rx_head = next;
        }
    }

    if ((USART2->CR1 & USART_CR1_TXEIE) && (sr & USART_SR_TXE)) {
        if (tx_tail != tx_head) {
            USART2->DR = (uint8_t)tx_buf[tx_tail];
            tx_tail = (uint16_t)((tx_tail + 1u) % TX_SIZE);
        } else {
            ATOMIC_CLEAR_BIT(USART2->CR1, USART_CR1_TXEIE);
        }
    }
}

bool board_serial_read(char *c)
{
    if (rx_tail == rx_head) return false;
    *c = rx_buf[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1u) % RX_SIZE);
    return true;
}

size_t board_serial_write(const char *data, size_t len)
{
    /* Never blocks the control loop: if the whole line does not fit, drop it
     * (a torn line would only confuse the host parser). */
    uint16_t used = (uint16_t)((tx_head + TX_SIZE - tx_tail) % TX_SIZE);
    if (len > (size_t)(TX_SIZE - 1u - used)) return 0;
    for (size_t i = 0; i < len; ++i) {
        tx_buf[tx_head] = data[i];
        tx_head = (uint16_t)((tx_head + 1u) % TX_SIZE);
    }
    ATOMIC_SET_BIT(USART2->CR1, USART_CR1_TXEIE);
    return len;
}

/* ================= fail-safe ================= */

/* Register-only, safe from any fault handler. Drives EN (PE9/PE11) and
 * IN1..IN4 low as plain GPIO so the L298N is off even if TIM1 is broken.
 * (Clearing TIM1 MOE instead would leave EN floating.) */
void board_emergency_stop(void)
{
    const uint32_t en = GPIO_PIN_9 | GPIO_PIN_11;
    const uint32_t dir = IN1_PIN | IN2_PIN | IN3_PIN | IN4_PIN;
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    GPIOE->BSRR = (en | dir) << 16; /* output data low */
    /* PE9, PE11 -> general purpose output (MODER = 01) */
    GPIOE->MODER = (GPIOE->MODER & ~((3u << (9 * 2)) | (3u << (11 * 2)))) |
                   (1u << (9 * 2)) | (1u << (11 * 2));
}

void board_watchdog_start(void)
{
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP; /* don't reset while halted in debugger */
    IWDG->KR = 0xCCCC;  /* start (LSI ~32 kHz) */
    IWDG->KR = 0x5555;  /* unlock PR/RLR */
    IWDG->PR = 1;       /* /8 -> ~4 kHz */
    IWDG->RLR = (BOARD_IWDG_TIMEOUT_MS * 4u) - 1u;
    while (IWDG->SR != 0) {
    }
    IWDG->KR = 0xAAAA;
}

void board_watchdog_kick(void) { IWDG->KR = 0xAAAA; }

/* ================= misc ================= */

void board_led_heartbeat(bool on) { HAL_GPIO_WritePin(LED_PORT, LED_GREEN, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
void board_led_command(bool on) { HAL_GPIO_WritePin(LED_PORT, LED_ORANGE, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
void board_led_watchdog(bool on) { HAL_GPIO_WritePin(LED_PORT, LED_RED, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }

uint32_t board_millis(void) { return HAL_GetTick(); }

void board_init(void)
{
    HAL_Init(); /* SysTick 1 ms */
    clock_init();
    gpio_init();
    pwm_init();
    encoder_init();
    usart2_init();
}
