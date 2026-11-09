/**
 * @file cmsis_os2.h
 * @brief 主机测试使用的最小 CMSIS-RTOS2 替身声明。
 *
 * 该文件只被 Tests/ 下的主机测试目标优先包含，不参与 STM32 正式固件构建。
 * 测试只需要线程句柄和线程标志通知，因此不复制完整 RTOS API。
 */
#ifndef JINGFANG_TEST_CMSIS_OS2_H
#define JINGFANG_TEST_CMSIS_OS2_H

#include <stdint.h>

typedef void *osThreadId_t;
typedef void *osMutexId_t;
typedef void *osSemaphoreId_t;
typedef int32_t osStatus_t;

typedef struct
{
  const char *name;
  uint32_t attr_bits;
  void *cb_mem;
  uint32_t cb_size;
} osMutexAttr_t;

typedef struct
{
  const char *name;
  uint32_t attr_bits;
  void *cb_mem;
  uint32_t cb_size;
} osSemaphoreAttr_t;

typedef struct
{
  const char *name;
  uint32_t attr_bits;
  void *cb_mem;
  uint32_t cb_size;
  void *stack_mem;
  uint32_t stack_size;
  int32_t priority;
  uintptr_t tz_module;
  uint32_t reserved;
} osThreadAttr_t;

#define osOK ((osStatus_t)0)
#define osError ((osStatus_t)-1)
#define osWaitForever UINT32_MAX
#define osPriorityAboveNormal 0
#define osPriorityLow (-2)
#define osMutexPrioInherit UINT32_C(0x00000001)
#define osFlagsWaitAny UINT32_C(0x00000000)
#define osFlagsError UINT32_C(0x80000000)
#define osFlagsErrorTimeout (osFlagsError | UINT32_C(0x00000001))

/** @brief 主机测试中由测试文件提供的线程标志通知桩。 */
osStatus_t osThreadFlagsSet(osThreadId_t thread_id, uint32_t flags);
uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options,
                           uint32_t timeout);
osThreadId_t osThreadNew(void (*func)(void *argument),
                         void *argument,
                         const osThreadAttr_t *attributes);
osMutexId_t osMutexNew(const osMutexAttr_t *attributes);
osStatus_t osMutexAcquire(osMutexId_t mutex_id, uint32_t timeout);
osStatus_t osMutexRelease(osMutexId_t mutex_id);
osStatus_t osMutexDelete(osMutexId_t mutex_id);
osStatus_t osDelay(uint32_t ticks);
osStatus_t osThreadTerminate(osThreadId_t thread_id);
osStatus_t osDelayUntil(uint32_t ticks);
uint32_t osKernelGetTickCount(void);
uint32_t osKernelGetTickFreq(void);
osSemaphoreId_t osSemaphoreNew(uint32_t max_count, uint32_t initial_count,
                               const osSemaphoreAttr_t *attributes);
osStatus_t osSemaphoreAcquire(osSemaphoreId_t semaphore_id, uint32_t timeout);
osStatus_t osSemaphoreRelease(osSemaphoreId_t semaphore_id);

#endif /* JINGFANG_TEST_CMSIS_OS2_H */
