/**
 * @file platform.c
 * @brief 平台初始化、系统时间换算和启动失败停机实现。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明模块边界、状态流转和错误处理。
 */
#include "platform.h"

#include "cmsis_os2.h"
#include "i2c.h"
#include "gpio.h"
#include "main.h"
#include "platform_crc.h"
#include "platform_i2c.h"

/** @brief 未集成执行器板级模块时的安全停机默认实现。 */
__attribute__((weak)) void Platform_PanicStopOutputs(void)
{
}

/**
 * @brief 初始化五路 ToF I2C 总线和 CRC 自检。
 * @note 必须在任何依赖 I2C mutex 或协议 CRC 的服务启动前调用。
 */
void Platform_Init(void)
{
  if (!PlatformI2c_RegisterBus(&hi2c1) ||
      !PlatformI2c_RegisterBus(&hi2c2) ||
      !PlatformI2c_RegisterBus(&hi2c3) ||
      !PlatformI2c_RegisterBus(&hi2c4) ||
      !PlatformI2c_RegisterBus(&hi2c5))
  {
    Platform_Panic();
  }

  if (!Platform_Crc16ModbusSelfTest())
  {
    Platform_Panic();
  }
}

/** @brief 读取 HAL tick 作为平台统一的毫秒时间基准。 */
uint32_t Platform_TimeMilliseconds(void)
{
  return HAL_GetTick();
}

/**
 * @brief 将毫秒转换成 RTOS tick，并处理 0 tick 与 uint32_t 溢出边界。
 */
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

/**
 * @brief 关闭中断并停机，阻止平台自检失败后继续驱动执行器。
 */
void Platform_Panic(void)
{
  ChargeMos_EmergencyOff();
  Platform_PanicStopOutputs();
  __disable_irq();
  for (;;)
  {
  }
}
