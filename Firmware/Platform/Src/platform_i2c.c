/**
 * @file platform_i2c.c
 * @brief 五路 ToF I2C 总线的互斥、地址校验和有限超时 HAL 适配。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明模块边界、状态流转和错误处理。
 */
#include "platform_i2c.h"

#include <limits.h>
#include <stddef.h>

#include "cmsis_os2.h"

#define PLATFORM_I2C_MAX_BUSES       5U
#define PLATFORM_I2C_BASE_TIMEOUT_MS 20U
#define PLATFORM_I2C_MAX_TIMEOUT_MS  1000U

typedef struct
{
  I2C_HandleTypeDef *handle;
  osMutexId_t mutex;
} PlatformI2cBus;

static PlatformI2cBus buses[PLATFORM_I2C_MAX_BUSES];

/** @brief 从已注册表查找 I2C 句柄对应的 mutex。 */
static PlatformI2cBus *PlatformI2c_FindBus(I2C_HandleTypeDef *i2c_handle)
{
  uint32_t index;

  if (i2c_handle == NULL)
  {
    return NULL;
  }

  for (index = 0U; index < PLATFORM_I2C_MAX_BUSES; ++index)
  {
    if (buses[index].handle == i2c_handle)
    {
      return &buses[index];
    }
  }

  return NULL;
}

/** @brief 将毫秒超时向上换算为 CMSIS-RTOS tick，最小返回 1 tick。 */
static uint32_t PlatformI2c_MillisecondsToTicks(uint32_t milliseconds)
{
  uint32_t tick_frequency = osKernelGetTickFreq();
  uint64_t ticks;

  if ((milliseconds == 0U) || (tick_frequency == 0U))
  {
    return 1U;
  }

  ticks = (((uint64_t)milliseconds * tick_frequency) + 999U) / 1000U;
  return (ticks > UINT32_MAX) ? UINT32_MAX : (uint32_t)ticks;
}

/** @brief 根据传输字节数生成 20..1000 ms 的 HAL 超时上限。 */
static uint32_t PlatformI2c_TransferTimeout(uint32_t count)
{
  if (count > (PLATFORM_I2C_MAX_TIMEOUT_MS - PLATFORM_I2C_BASE_TIMEOUT_MS))
  {
    return PLATFORM_I2C_MAX_TIMEOUT_MS;
  }

  return PLATFORM_I2C_BASE_TIMEOUT_MS + count;
}

/** @brief 校验已注册总线、偶数 8 位地址、寄存器宽度和数据指针。 */
static bool PlatformI2c_ParametersValid(I2C_HandleTypeDef *i2c_handle,
                                        uint16_t device_address_8bit,
                                        uint16_t register_address_size,
                                        const void *data,
                                        uint32_t count)
{
  if ((PlatformI2c_FindBus(i2c_handle) == NULL) ||
      (device_address_8bit > 0xFEU) ||
      ((device_address_8bit & 1U) != 0U) ||
      ((register_address_size != I2C_MEMADD_SIZE_8BIT) &&
       (register_address_size != I2C_MEMADD_SIZE_16BIT)) ||
      (count > UINT16_MAX))
  {
    return false;
  }

  return (count == 0U) || (data != NULL);
}

/** @brief 为一条 I2C 总线创建优先级继承递归 mutex；重复注册视为成功。 */
bool PlatformI2c_RegisterBus(I2C_HandleTypeDef *i2c_handle)
{
  static const osMutexAttr_t mutex_attributes = {
    .name = "i2cBus",
    .attr_bits = osMutexRecursive | osMutexPrioInherit,
    .cb_mem = NULL,
    .cb_size = 0U
  };
  uint32_t index;

  if ((__get_IPSR() != 0U) || (i2c_handle == NULL))
  {
    return false;
  }

  if (PlatformI2c_FindBus(i2c_handle) != NULL)
  {
    return true;
  }

  for (index = 0U; index < PLATFORM_I2C_MAX_BUSES; ++index)
  {
    if (buses[index].handle == NULL)
    {
      buses[index].mutex = osMutexNew(&mutex_attributes);
      if (buses[index].mutex == NULL)
      {
        return false;
      }

      buses[index].handle = i2c_handle;
      return true;
    }
  }

  return false;
}

/** @brief 在任务上下文获取总线 mutex，防止多传感器交错访问。 */
bool PlatformI2c_Lock(I2C_HandleTypeDef *i2c_handle, uint32_t timeout_ms)
{
  PlatformI2cBus *bus;

  if ((__get_IPSR() != 0U) || (osKernelGetState() != osKernelRunning))
  {
    return false;
  }

  bus = PlatformI2c_FindBus(i2c_handle);
  if ((bus == NULL) || (bus->mutex == NULL))
  {
    return false;
  }

  return osMutexAcquire(bus->mutex,
                        PlatformI2c_MillisecondsToTicks(timeout_ms)) == osOK;
}

/** @brief 释放当前任务持有的 I2C 总线 mutex。 */
bool PlatformI2c_Unlock(I2C_HandleTypeDef *i2c_handle)
{
  PlatformI2cBus *bus = PlatformI2c_FindBus(i2c_handle);

  if ((__get_IPSR() != 0U) || (bus == NULL) || (bus->mutex == NULL))
  {
    return false;
  }

  return osMutexRelease(bus->mutex) == osOK;
}

/** @brief 在互斥保护和有限超时内探测一个 8 位地址是否应答。 */
bool PlatformI2c_IsDeviceReady(I2C_HandleTypeDef *i2c_handle,
                               uint16_t device_address_8bit,
                               uint32_t timeout_ms)
{
  HAL_StatusTypeDef status;

  if ((device_address_8bit > 0xFEU) ||
      ((device_address_8bit & 1U) != 0U) ||
      !PlatformI2c_Lock(i2c_handle, timeout_ms))
  {
    return false;
  }

  status = HAL_I2C_IsDeviceReady(i2c_handle,
                                 device_address_8bit,
                                 2U,
                                 timeout_ms);
  (void)PlatformI2c_Unlock(i2c_handle);
  return status == HAL_OK;
}

/** @brief 互斥执行 HAL_I2C_Mem_Write，count=0 时视为成功空操作。 */
bool PlatformI2c_MemWrite(I2C_HandleTypeDef *i2c_handle,
                          uint16_t device_address_8bit,
                          uint16_t register_address,
                          uint16_t register_address_size,
                          const uint8_t *data,
                          uint32_t count)
{
  HAL_StatusTypeDef status;
  uint32_t timeout_ms = PlatformI2c_TransferTimeout(count);

  if (!PlatformI2c_ParametersValid(i2c_handle,
                                   device_address_8bit,
                                   register_address_size,
                                   data,
                                   count))
  {
    return false;
  }

  if (count == 0U)
  {
    return true;
  }

  if (!PlatformI2c_Lock(i2c_handle, timeout_ms))
  {
    return false;
  }

  status = HAL_I2C_Mem_Write(i2c_handle,
                             device_address_8bit,
                             register_address,
                             register_address_size,
                             (uint8_t *)data,
                             (uint16_t)count,
                             timeout_ms);
  (void)PlatformI2c_Unlock(i2c_handle);
  return status == HAL_OK;
}

/** @brief 互斥执行 HAL_I2C_Mem_Read，count=0 时视为成功空操作。 */
bool PlatformI2c_MemRead(I2C_HandleTypeDef *i2c_handle,
                         uint16_t device_address_8bit,
                         uint16_t register_address,
                         uint16_t register_address_size,
                         uint8_t *data,
                         uint32_t count)
{
  HAL_StatusTypeDef status;
  uint32_t timeout_ms = PlatformI2c_TransferTimeout(count);

  if (!PlatformI2c_ParametersValid(i2c_handle,
                                   device_address_8bit,
                                   register_address_size,
                                   data,
                                   count))
  {
    return false;
  }

  if (count == 0U)
  {
    return true;
  }

  if (!PlatformI2c_Lock(i2c_handle, timeout_ms))
  {
    return false;
  }

  status = HAL_I2C_Mem_Read(i2c_handle,
                            device_address_8bit,
                            register_address,
                            register_address_size,
                            data,
                            (uint16_t)count,
                            timeout_ms);
  (void)PlatformI2c_Unlock(i2c_handle);
  return status == HAL_OK;
}
