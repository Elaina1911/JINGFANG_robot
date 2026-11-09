/**
 * @file tof_vl53l1x.c
 * @brief VL53L1X wrapper 的 boot 轮询、连续测距和 ST 错误归一化实现。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明硬件绑定、数据转换和故障边界。
 */
#include "tof_vl53l1x.h"

#include <string.h>

#include "VL53L1X_api.h"
#include "cmsis_os2.h"
#include "platform_i2c.h"
#include "vl53l1_error_codes.h"
#include "vl53l1_platform.h"

#define TOF_VL53L1X_BOOT_TIMEOUT_MS 100U
#define TOF_VL53L1X_BOOT_POLL_MS      2U

/** @brief 将 ST VL53L1X 错误码归一化为应用层 ToF 状态并保存原码。 */
static TofStatus TofVl53l1x_MapError(TofVl53l1x *sensor, int8_t error)
{
  sensor->last_api_error = error;
  sensor->trace.api_error = error;
  if (error == VL53L1_ERROR_NONE)
  {
    return TOF_STATUS_OK;
  }
  if (error == VL53L1_ERROR_TIME_OUT)
  {
    return TOF_STATUS_TIMEOUT;
  }
  if (error == VL53L1_ERROR_CONTROL_INTERFACE)
  {
    return TOF_STATUS_BUS_ERROR;
  }
  return TOF_STATUS_API_ERROR;
}

/** @brief 在任务上下文延时，供启动轮询避免忙等占满 CPU。 */
static void TofVl53l1x_Delay(uint32_t milliseconds)
{
  uint32_t ticks = (osKernelGetTickFreq() * milliseconds + 999U) / 1000U;
  (void)osDelay((ticks == 0U) ? 1U : ticks);
}

/**
 * @brief 轮询 boot state，最多等待 100 ms。
 * @return 启动完成、API/总线错误或超时状态。
 */
static TofStatus TofVl53l1x_WaitForBoot(TofVl53l1x *sensor)
{
  uint32_t start_ms = HAL_GetTick();
  uint8_t boot_state = 0U;
  int8_t error;

  do
  {
    error = VL53L1X_BootState(sensor->address_8bit, &boot_state);
    if (error != VL53L1_ERROR_NONE)
    {
      return TofVl53l1x_MapError(sensor, error);
    }
    if (boot_state != 0U)
    {
      return TOF_STATUS_OK;
    }
    TofVl53l1x_Delay(TOF_VL53L1X_BOOT_POLL_MS);
  } while ((uint32_t)(HAL_GetTick() - start_ms) < TOF_VL53L1X_BOOT_TIMEOUT_MS);

  return TofVl53l1x_MapError(sensor, VL53L1_ERROR_TIME_OUT);
}

TofStatus TofVl53l1x_Init(TofVl53l1x *sensor,
                          I2C_HandleTypeDef *i2c_handle,
                          uint8_t address_7bit,
                          TofVl53l1xDistanceMode distance_mode,
                          uint16_t timing_budget_ms,
                          uint32_t inter_measurement_ms)
{
  TofStatus status;
  int8_t error;

  if ((sensor == NULL) ||
      (i2c_handle == NULL) ||
      (address_7bit > 0x7FU) ||
      ((distance_mode != TOF_VL53L1X_DISTANCE_SHORT) &&
       (distance_mode != TOF_VL53L1X_DISTANCE_LONG)) ||
      (timing_budget_ms == 0U) ||
      (inter_measurement_ms <= timing_budget_ms))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }

  (void)memset(sensor, 0, sizeof(*sensor));
  sensor->i2c_handle = i2c_handle;
  sensor->address_8bit = (uint16_t)address_7bit << 1U;

  if (!PlatformI2c_IsDeviceReady(i2c_handle, sensor->address_8bit, 50U))
  {
    return TOF_STATUS_NOT_PRESENT;
  }

  error = VL53L1X_PlatformBindI2C(i2c_handle);
  if (error != VL53L1_ERROR_NONE)
  {
    return TofVl53l1x_MapError(sensor, error);
  }

  status = TofVl53l1x_WaitForBoot(sensor);
  if (status != TOF_STATUS_OK)
  {
    return status;
  }

  error = VL53L1X_SensorInit(sensor->address_8bit);
  if (error == VL53L1_ERROR_NONE)
  {
    error = VL53L1X_SetDistanceMode(sensor->address_8bit,
                                    (uint16_t)distance_mode);
  }
  if (error == VL53L1_ERROR_NONE)
  {
    error = VL53L1X_SetTimingBudgetInMs(sensor->address_8bit,
                                        timing_budget_ms);
  }
  if (error == VL53L1_ERROR_NONE)
  {
    error = VL53L1X_SetInterMeasurementInMs(sensor->address_8bit,
                                             inter_measurement_ms);
  }
  if (error == VL53L1_ERROR_NONE)
  {
    error = VL53L1X_StartRanging(sensor->address_8bit);
  }
  if (error != VL53L1_ERROR_NONE)
  {
    return TofVl53l1x_MapError(sensor, error);
  }

  sensor->initialized = true;
  sensor->ranging = true;
  return TofVl53l1x_MapError(sensor, VL53L1_ERROR_NONE);
}

/**
 * @brief 读取一条 VL53L1X 测量并清除 data-ready 中断。
 * @note 同一结果块读取序号/距离/状态；序号变化或已观察 ready 周期才算新数据。
 *       range status 非 0 时保留原始距离供诊断，但 valid 必须为 false。
 */
TofStatus TofVl53l1x_Read(TofVl53l1x *sensor, TofSample *sample)
{
  VL53L1X_Result_t result = {0};
  uint8_t data_ready;
  int8_t error;

  if ((sensor == NULL) || (sample == NULL))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }
  if (!sensor->initialized || !sensor->ranging)
  {
    return TOF_STATUS_NOT_INITIALIZED;
  }

  (void)memset(sample, 0, sizeof(*sample));
  sensor->trace.ready = false;
  error = VL53L1X_CheckForDataReady(sensor->address_8bit, &data_ready);
  if (error != VL53L1_ERROR_NONE)
  {
    return TofVl53l1x_MapError(sensor, error);
  }
  if (data_ready == 0U)
  {
    sensor->ready_rearmed = true;
    sensor->trace.ready_rearmed = true;
    (void)TofVl53l1x_MapError(sensor, VL53L1_ERROR_NONE);
    return TOF_STATUS_NOT_READY;
  }
  sensor->trace.ready = true;
  const bool new_ready_cycle = sensor->ready_rearmed;

  error = VL53L1X_GetResult(sensor->address_8bit, &result);
  if (error == VL53L1_ERROR_NONE)
  {
    sensor->trace.result_count++;
    sensor->trace.observed_stream_count = result.StreamCount;
    if (sensor->has_stream_count && sensor->last_stream_count == result.StreamCount)
    { sensor->trace.duplicate_count++; }
  }
  if (error == VL53L1_ERROR_NONE)
  {
    error = VL53L1X_ClearInterrupt(sensor->address_8bit);
  }
  if (error != VL53L1_ERROR_NONE)
  {
    return TofVl53l1x_MapError(sensor, error);
  }

  /* Confirm ACK deasserted ready before the next conversion. No delay or polling loop. */
  sensor->ready_rearmed = false;
  error = VL53L1X_CheckForDataReady(sensor->address_8bit, &data_ready);
  if (error != VL53L1_ERROR_NONE)
  {
    sensor->trace.ready_rearmed = false;
    return TofVl53l1x_MapError(sensor, error);
  }
  sensor->ready_rearmed = data_ready == 0U;
  sensor->trace.ready_rearmed = sensor->ready_rearmed;
  if (sensor->has_stream_count && sensor->last_stream_count == result.StreamCount && !new_ready_cycle)
  {
    /* Neither a new hardware count nor an observed ready cycle: do not renew freshness. */
    (void)TofVl53l1x_MapError(sensor, VL53L1_ERROR_NONE);
    return TOF_STATUS_NOT_READY;
  }
  sensor->last_stream_count = result.StreamCount;
  sensor->has_stream_count = true;
  sensor->trace.accepted_stream_count = result.StreamCount;
  sensor->trace.has_accepted_count = true;
  sample->distance_mm = result.Distance;
  sample->range_status = result.Status;
  sample->valid = result.Status == 0U;
  return TofVl53l1x_MapError(sensor, VL53L1_ERROR_NONE);
}

/**
 * @brief 停止 VL53L1X 连续测距并更新 wrapper 生命周期标志。
 */
TofStatus TofVl53l1x_Stop(TofVl53l1x *sensor)
{
  int8_t error;

  if (sensor == NULL)
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }
  if (!sensor->initialized)
  {
    return TOF_STATUS_NOT_INITIALIZED;
  }
  if (!sensor->ranging)
  {
    return TOF_STATUS_OK;
  }

  error = VL53L1X_StopRanging(sensor->address_8bit);
  if (error == VL53L1_ERROR_NONE)
  {
    sensor->ranging = false;
  }
  return TofVl53l1x_MapError(sensor, error);
}
