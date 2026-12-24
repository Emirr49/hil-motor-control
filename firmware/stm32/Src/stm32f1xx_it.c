#include "stm32f1xx_hal.h"
#include "stm32f1xx_it.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart1;

void SysTick_Handler(void)   { HAL_IncTick(); }
void TIM2_IRQHandler(void)   { HAL_TIM_IRQHandler(&htim2); }
void TIM3_IRQHandler(void)   { HAL_TIM_IRQHandler(&htim3); }
void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&huart1); }
