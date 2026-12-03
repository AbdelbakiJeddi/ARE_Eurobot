#include "board.h"
#include "stm32f4xx_hal.h"

void NMI_Handler(void) { board_emergency_stop(); }

void HardFault_Handler(void)
{
    board_emergency_stop();
    while (1) { /* IWDG resets the MCU */
    }
}

void MemManage_Handler(void)
{
    board_emergency_stop();
    while (1) { /* IWDG resets the MCU */
    }
}

void BusFault_Handler(void)
{
    board_emergency_stop();
    while (1) { /* IWDG resets the MCU */
    }
}

void UsageFault_Handler(void)
{
    board_emergency_stop();
    while (1) { /* IWDG resets the MCU */
    }
}

void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void) { HAL_IncTick(); }

void USART2_IRQHandler(void) { board_usart2_irq(); }
