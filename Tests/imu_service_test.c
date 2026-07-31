/**
 * @file imu_service_test.c
 * @brief USART2 IMU 服务生命周期和快照接口的主机测试。
 *
 * 测试不运行真实 IMU 任务，只验证配置参数边界、mutex/task 建立、重复启动
 * 幂等性和启动后的 latest snapshot 初态。协议帧解码与 provisioning 命令已在
 * hiwonder_imu_test 覆盖，DMA/串口恢复仍由目标机验证。
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "hiwonder_imu.h"
#include "imu.h"
#include "main.h"
#include "platform_uart_imu.h"
#include "robot_state.h"

/** @brief 测试断言失败时打印具体条件。 */
#define CHECK(condition)                                                        \
  do                                                                            \
  {                                                                             \
    if (!(condition))                                                           \
    {                                                                           \
      fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #condition,              \
              __FILE__, __LINE__);                                             \
      return 1;                                                                 \
    }                                                                           \
  } while (0)

static int test_mutex_token;
static uint32_t test_task_create_count;

/** @brief 模拟 IMU 任务创建，但不在主机测试中真正调度任务。 */
osThreadId_t osThreadNew(void (*func)(void *argument),
                         void *argument,
                         const osThreadAttr_t *attributes)
{
  (void)func;
  (void)argument;
  (void)attributes;
  test_task_create_count++;
  return (osThreadId_t)0x1U;
}

uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options,
                           uint32_t timeout)
{
  (void)flags;
  (void)options;
  (void)timeout;
  return osFlagsErrorTimeout;
}

osStatus_t osDelay(uint32_t ticks)
{
  (void)ticks;
  return osOK;
}

osMutexId_t osMutexNew(const osMutexAttr_t *attributes)
{
  (void)attributes;
  return &test_mutex_token;
}

osStatus_t osMutexAcquire(osMutexId_t mutex_id, uint32_t timeout)
{
  (void)timeout;
  return (mutex_id == &test_mutex_token) ? osOK : osError;
}

osStatus_t osMutexRelease(osMutexId_t mutex_id)
{
  return (mutex_id == &test_mutex_token) ? osOK : osError;
}

osStatus_t osMutexDelete(osMutexId_t mutex_id)
{
  return (mutex_id == &test_mutex_token) ? osOK : osError;
}

uint32_t Platform_TimeMilliseconds(void)
{
  return 100U;
}

uint32_t Platform_MillisecondsToKernelTicks(uint32_t milliseconds)
{
  return (milliseconds == 0U) ? 1U : milliseconds;
}

bool PlatformUartImu_Start(osThreadId_t owner_task)
{
  return owner_task != NULL;
}

bool PlatformUartImu_Recover(void)
{
  return true;
}

bool PlatformUartImu_SetBaudRate(uint32_t baudrate)
{
  return baudrate != 0U;
}

bool PlatformUartImu_Transmit(const uint8_t *data, size_t length,
                              uint32_t timeout_ms)
{
  (void)timeout_ms;
  return (data != NULL) && (length != 0U);
}

size_t PlatformUartImu_Available(void)
{
  return 0U;
}

bool PlatformUartImu_Peek(size_t offset, uint8_t *value)
{
  (void)offset;
  (void)value;
  return false;
}

bool PlatformUartImu_GetSpans(size_t offset, size_t length,
                              const uint8_t **first, size_t *first_length,
                              const uint8_t **second, size_t *second_length)
{
  (void)offset;
  (void)length;
  (void)first;
  (void)first_length;
  (void)second;
  (void)second_length;
  return false;
}

bool PlatformUartImu_Consume(size_t length)
{
  return length == 0U;
}

bool PlatformUartImu_TrimOverrun(size_t *dropped_bytes)
{
  if (dropped_bytes != NULL)
  {
    *dropped_bytes = 0U;
  }
  return false;
}

uint32_t PlatformUartImu_TakeErrors(void)
{
  return 0U;
}

bool PlatformUartImu_ErrorRequiresRecovery(uint32_t errors)
{
  return errors != 0U;
}

void RobotState_RaiseFault(RobotFaultMask faults)
{
  (void)faults;
}

void RobotState_ClearFaults(RobotFaultMask faults)
{
  (void)faults;
}

/** @brief 验证关键启动参数为零时服务拒绝创建任务。 */
static int TestInvalidConfig(void)
{
  ImuConfig config = {
    .target_baudrate = 921600U,
    .fallback_baudrate = 115200U,
    .boot_probe_ms = 300U,
    .retry_delay_ms = 1000U,
    .sample_timeout_ms = 100U,
    .command_timeout_ms = 20U,
    .report_flags = 0x1FU,
    .return_rate_code = 0x00U,
    .save_after_provision = true
  };

  config.target_baudrate = 0U;
  CHECK(!Imu_Start(&config));
  config.target_baudrate = 921600U;
  config.sample_timeout_ms = 0U;
  CHECK(!Imu_Start(&config));
  return 0;
}

/** @brief 验证默认 921600/250 Hz 配置可启动且初始快照为空。 */
static int TestStartAndInitialSnapshot(void)
{
  ImuSnapshot snapshot;
  ImuStats stats;

  CHECK(Imu_Start(NULL));
  CHECK(Imu_Start(NULL));
  CHECK(test_task_create_count == 1U);
  CHECK(Imu_GetSnapshot(&snapshot));
  CHECK(snapshot.sequence == 0U);
  CHECK(snapshot.sample_time_ms == 0U);
  CHECK(snapshot.frame_mask == 0U);
  stats = Imu_GetStats();
  CHECK(stats.uart_error_events == 0U);
  CHECK(stats.dma_overrun_bytes == 0U);
  CHECK(stats.provisioning_attempts == 0U);
  CHECK(stats.parser.valid_frames == 0U);
  return 0;
}

/** @brief 运行 IMU 服务生命周期主机回归测试。 */
int main(void)
{
  CHECK(!Imu_GetSnapshot(NULL));
  CHECK(TestInvalidConfig() == 0);
  CHECK(TestStartAndInitialSnapshot() == 0);
  puts("imu_service_test: PASS");
  return 0;
}
