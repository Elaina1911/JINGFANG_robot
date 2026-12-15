#include "battery.h"
#include <stddef.h>
#include <string.h>
#include "app_config.h"
#include "cmsis_os2.h"
#include "charge_control.h"
#include "platform.h"
#include "platform_battery.h"

static BatteryMonitor monitor;
static BatterySnapshot published;
static osMutexId_t snapshot_mutex;
static bool started;

static void Battery_Task(void *argument)
{
  bool calibrated[2] = {false, false};
  uint32_t retry_time[2] = {0U, 0U};
  bool retry_pending[2] = {false, false};
  uint32_t last_cycle_ms = Platform_TimeMilliseconds();
  (void)argument;
  for (;;)
  {
    BatteryRawSample sample = {0};
    uint32_t now = Platform_TimeMilliseconds();
    if ((uint32_t)(now - last_cycle_ms) >= APP_BATTERY_SAMPLE_TIMEOUT_MS)
    {
      /* 调度长停顿后重建整批数据，不将旧批次与恢复后的样本混合。 */
      memset(monitor.filter, 0, sizeof(monitor.filter));
      monitor.low_count = monitor.critical_count = 0U;
      monitor.snapshot.valid_mask = 0U;
      monitor.snapshot.rest_valid = false;
      monitor.token_seen = false;
    }
    last_cycle_ms = now;
    const uint32_t token_before = ChargeControl_GetSamplingToken(now);
    for (uint32_t i = 0U; i < 2U; ++i)
    {
      if (!calibrated[i] && (!retry_pending[i] ||
          ((uint32_t)(now - retry_time[i]) >= APP_BATTERY_RETRY_MS)))
      {
        retry_time[i] = now;
        retry_pending[i] = true;
        calibrated[i] = PlatformBattery_Calibrate(i);
      }
      if (calibrated[i])
      {
        if (PlatformBattery_Read(i, &sample.raw[i]))
        { sample.valid_mask |= (uint8_t)(1U << i); }
        else
        {
          calibrated[i] = false;
          retry_time[i] = now;
          retry_pending[i] = true;
        }
      }
    }
    now = Platform_TimeMilliseconds();
    const uint32_t token_after = ChargeControl_GetSamplingToken(now);
    sample.sampling_token = token_before == token_after ? token_after : token_after | 1U;
    BatteryMonitor_Update(&monitor, &sample, now);
    if (osMutexAcquire(snapshot_mutex, osWaitForever) == osOK)
    {
      published = monitor.snapshot;
      (void)osMutexRelease(snapshot_mutex);
    }
    (void)osDelay(Platform_MillisecondsToKernelTicks(APP_BATTERY_SAMPLE_PERIOD_MS));
  }
}

bool Battery_Start(const BatteryConfig *config)
{
  static const osMutexAttr_t mutex_attr = {
    .name = "batterySnapshot", .attr_bits = osMutexPrioInherit
  };
  static const osThreadAttr_t task_attr = {
    .name = "batteryTask", .priority = osPriorityLow, .stack_size = 1536U
  };
  if (started) { return true; }
  if (!BatteryMonitor_Init(&monitor, config)) { return false; }
  published = monitor.snapshot;
  snapshot_mutex = osMutexNew(&mutex_attr);
  if (snapshot_mutex == NULL) { return false; }
  if (osThreadNew(Battery_Task, NULL, &task_attr) == NULL)
  {
    (void)osMutexDelete(snapshot_mutex);
    snapshot_mutex = NULL;
    return false;
  }
  started = true;
  return true;
}

bool Battery_GetSnapshot(uint32_t now_ms, BatterySnapshot *snapshot)
{
  if (!started || (snapshot == NULL) ||
      (osMutexAcquire(snapshot_mutex, 0U) != osOK)) { return false; }
  *snapshot = published;
  (void)osMutexRelease(snapshot_mutex);
  const int32_t age = (int32_t)(now_ms - snapshot->rest_time_ms);
  if (age >= 0 && (uint32_t)age >= APP_BATTERY_REPORT_TIMEOUT_MS)
  {
    snapshot->rest_valid = false;
    snapshot->soc_x10 = UINT16_MAX;
  }
  BatterySnapshot_Expire(snapshot, now_ms, APP_BATTERY_SAMPLE_TIMEOUT_MS);
  return true;
}
