#include "platform_motor.h"

#include "stm32h7xx_hal.h"

#include <stddef.h>

static TIM_HandleTypeDef s_htim2;
static TIM_HandleTypeDef s_htim3;
static uint32_t s_period_ticks;
static volatile bool s_initialized;
static volatile bool s_forced_off;

static uint32_t PlatformMotor_EnterCritical(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void PlatformMotor_ExitCritical(uint32_t primask)
{
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static uint32_t PlatformMotor_TimerClockHz(void)
{
  RCC_ClkInitTypeDef clocks = {0};
  uint32_t flash_latency = 0U;
  uint32_t timer_clock_hz = HAL_RCC_GetPCLK1Freq();

  HAL_RCC_GetClockConfig(&clocks, &flash_latency);
  if (clocks.APB1CLKDivider != RCC_APB1_DIV1)
  {
    timer_clock_hz *= 2U;
  }

  return timer_clock_hz;
}

static bool PlatformMotor_ConfigureTimer(TIM_HandleTypeDef *timer,
                                         TIM_TypeDef *instance,
                                         uint32_t prescaler,
                                         uint32_t period,
                                         uint32_t channel_count)
{
  TIM_OC_InitTypeDef output = {0};

  timer->Instance = instance;
  timer->Init.Prescaler = prescaler;
  timer->Init.CounterMode = TIM_COUNTERMODE_UP;
  timer->Init.Period = period;
  timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_PWM_Init(timer) != HAL_OK)
  {
    return false;
  }

  output.OCMode = TIM_OCMODE_PWM1;
  output.Pulse = 0U;
  output.OCPolarity = TIM_OCPOLARITY_HIGH;
  output.OCFastMode = TIM_OCFAST_DISABLE;

  if ((HAL_TIM_PWM_ConfigChannel(timer, &output, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_ConfigChannel(timer, &output, TIM_CHANNEL_2) != HAL_OK))
  {
    return false;
  }

  if (channel_count == 4U)
  {
    if ((HAL_TIM_PWM_ConfigChannel(timer, &output, TIM_CHANNEL_3) != HAL_OK) ||
        (HAL_TIM_PWM_ConfigChannel(timer, &output, TIM_CHANNEL_4) != HAL_OK))
    {
      return false;
    }
  }

  return true;
}

static bool PlatformMotor_StartTimerChannels(TIM_HandleTypeDef *timer,
                                              uint32_t channel_count)
{
  if ((HAL_TIM_PWM_Start(timer, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(timer, TIM_CHANNEL_2) != HAL_OK))
  {
    return false;
  }

  if (channel_count == 4U)
  {
    if ((HAL_TIM_PWM_Start(timer, TIM_CHANNEL_3) != HAL_OK) ||
        (HAL_TIM_PWM_Start(timer, TIM_CHANNEL_4) != HAL_OK))
    {
      return false;
    }
  }

  return true;
}

static uint32_t PlatformMotor_ToTicks(uint16_t duty)
{
  uint32_t limited = duty;

  if (limited > PLATFORM_MOTOR_DUTY_MAX)
  {
    limited = PLATFORM_MOTOR_DUTY_MAX;
  }

  return (limited * s_period_ticks) / PLATFORM_MOTOR_DUTY_MAX;
}

static void PlatformMotor_WriteZero(void)
{
  TIM2->CCR1 = 0U;
  TIM2->CCR2 = 0U;
  TIM2->CCR3 = 0U;
  TIM2->CCR4 = 0U;
  TIM3->CCR1 = 0U;
  TIM3->CCR2 = 0U;
  __DSB();
}

static void PlatformMotor_WritePair(volatile uint32_t *fi_compare,
                                    volatile uint32_t *bi_compare,
                                    PlatformMotorDrive drive)
{
  if (drive.fi_duty > 0U)
  {
    *bi_compare = 0U;
    *fi_compare = PlatformMotor_ToTicks(drive.fi_duty);
  }
  else if (drive.bi_duty > 0U)
  {
    *fi_compare = 0U;
    *bi_compare = PlatformMotor_ToTicks(drive.bi_duty);
  }
  else
  {
    *fi_compare = 0U;
    *bi_compare = 0U;
  }
}

bool PlatformMotor_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint32_t timer_clock_hz;
  uint32_t prescaler;
  uint32_t counter_hz;
  uint32_t period;

  s_initialized = false;
  s_forced_off = true;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();

  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &gpio);

  gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &gpio);

  timer_clock_hz = PlatformMotor_TimerClockHz();
  if (timer_clock_hz < PLATFORM_MOTOR_PWM_HZ)
  {
    return false;
  }

  prescaler = (timer_clock_hz / PLATFORM_MOTOR_PWM_HZ - 1U) / UINT32_C(65536);
  counter_hz = timer_clock_hz / (prescaler + 1U);
  period = counter_hz / PLATFORM_MOTOR_PWM_HZ;
  if ((period < 2U) || (period > UINT32_C(65536)))
  {
    return false;
  }

  s_period_ticks = period;

  if (!PlatformMotor_ConfigureTimer(&s_htim2, TIM2, prescaler, period - 1U, 4U) ||
      !PlatformMotor_ConfigureTimer(&s_htim3, TIM3, prescaler, period - 1U, 2U))
  {
    PlatformMotor_WriteZero();
    return false;
  }

  PlatformMotor_WriteZero();

  if (!PlatformMotor_StartTimerChannels(&s_htim2, 4U) ||
      !PlatformMotor_StartTimerChannels(&s_htim3, 2U))
  {
    PlatformMotor_WriteZero();
    return false;
  }

  s_initialized = true;
  s_forced_off = false;
  return true;
}

bool PlatformMotor_Apply(const PlatformMotorDrive drive[PLATFORM_MOTOR_COUNT])
{
  uint32_t primask;
  uint32_t motor;

  if ((drive == NULL) || !s_initialized)
  {
    return false;
  }

  for (motor = 0U; motor < PLATFORM_MOTOR_COUNT; ++motor)
  {
    if ((drive[motor].fi_duty > 0U) && (drive[motor].bi_duty > 0U))
    {
      PlatformMotor_StopAll();
      return false;
    }
  }

  primask = PlatformMotor_EnterCritical();
  if (s_forced_off)
  {
    PlatformMotor_WriteZero();
    PlatformMotor_ExitCritical(primask);
    return false;
  }

  /* The inactive input is cleared before the active input is updated. */
  PlatformMotor_WritePair(&TIM3->CCR2, &TIM3->CCR1,
                          drive[PLATFORM_MOTOR_1]);
  PlatformMotor_WritePair(&TIM2->CCR4, &TIM2->CCR3,
                          drive[PLATFORM_MOTOR_2]);
  PlatformMotor_WritePair(&TIM2->CCR2, &TIM2->CCR1,
                          drive[PLATFORM_MOTOR_3]);
  __DSB();

  PlatformMotor_ExitCritical(primask);
  return true;
}

void PlatformMotor_StopAll(void)
{
  uint32_t primask;

  if (!s_initialized)
  {
    return;
  }

  primask = PlatformMotor_EnterCritical();
  PlatformMotor_WriteZero();
  PlatformMotor_ExitCritical(primask);
}

void PlatformMotor_ForceOffFromISR(void)
{
  s_forced_off = true;
  if (s_initialized)
  {
    PlatformMotor_WriteZero();
  }
}

bool PlatformMotor_ClearForceOff(void)
{
  uint32_t primask;

  if (!s_initialized)
  {
    return false;
  }

  primask = PlatformMotor_EnterCritical();
  PlatformMotor_WriteZero();
  s_forced_off = false;
  PlatformMotor_ExitCritical(primask);
  return true;
}

bool PlatformMotor_IsForceOff(void)
{
  return s_forced_off;
}
