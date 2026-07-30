#include "platform.h"

#include "cmsis_os2.h"
#include "i2c.h"
#include "main.h"
#include "platform_crc.h"
#include "platform_i2c.h"
#include "platform_motor.h"

void Platform_Init(void)
{
  if (!PlatformI2c_RegisterBus(&hi2c1) ||
      !PlatformI2c_RegisterBus(&hi2c2))
  {
    Platform_Panic();
  }

  if (!Platform_Crc16ModbusSelfTest())
  {
    Platform_Panic();
  }
}

uint32_t Platform_TimeMilliseconds(void)
{
  return HAL_GetTick();
}

uint32_t Platform_MillisecondsToKernelTicks(uint32_t milliseconds)
{
  uint32_t tick_frequency = osKernelGetTickFreq();
  uint64_t ticks;

  if ((milliseconds == 0U) || (tick_frequency == 0U))
  {
    return 1U;
  }

  ticks = (((uint64_t)milliseconds * tick_frequency) + 999U) / 1000U;
  if (ticks > UINT32_MAX)
  {
    return UINT32_MAX;
  }

  return (ticks == 0U) ? 1U : (uint32_t)ticks;
}

void Platform_Panic(void)
{
  PlatformMotor_ForceOffFromISR();
  __disable_irq();
  for (;;)
  {
  }
}
