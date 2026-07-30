#include "stm32h7xx_hal.h"

TIM_TypeDef g_tim2;
TIM_TypeDef g_tim3;
GPIO_TypeDef g_gpioa;
uint32_t g_primask;

uint32_t HAL_RCC_GetPCLK1Freq(void)
{
  return UINT32_C(137500000);
}

void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *clocks, uint32_t *flash_latency)
{
  clocks->APB1CLKDivider = RCC_APB1_DIV2;
  *flash_latency = 3U;
}

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio)
{
  (void)port;
  (void)gpio;
}

HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *timer)
{
  (void)timer;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *timer,
                                             TIM_OC_InitTypeDef *output,
                                             uint32_t channel)
{
  (void)timer;
  (void)output;
  (void)channel;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  (void)timer;
  (void)channel;
  return HAL_OK;
}
