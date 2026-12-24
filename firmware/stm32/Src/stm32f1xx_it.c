#include "stm32f1xx_hal.h"
#include "stm32f1xx_it.h"

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

void SysTick_Handler(void) { HAL_IncTick(); }
void TIM3_IRQHandler(void) { HAL_TIM_IRQHandler(&htim3); }
void TIM4_IRQHandler(void) { HAL_TIM_IRQHandler(&htim4); }
