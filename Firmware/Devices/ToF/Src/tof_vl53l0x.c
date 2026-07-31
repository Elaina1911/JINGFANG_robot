/**
 * @file tof_vl53l0x.c
 * @brief VL53L0X wrapper 的 7 位地址转换、校准启动和有效性映射实现。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明硬件绑定、数据转换和故障边界。
 */
#include "tof_vl53l0x.h"

#include <string.h>

#include "platform_i2c.h"

/** @brief 检查 7 位 I2C 地址是否落在保留地址之外的合法范围。 */
static bool TofVl53l0x_AddressValid(uint8_t address_7bit)
{
  return (address_7bit >= 0x08U) && (address_7bit <= 0x77U);
}

static TofStatus TofVl53l0x_MapError(TofVl53l0x *sensor,
                                     VL53L0X_Error error)
{
  sensor->last_api_error = error;
  if (error == VL53L0X_ERROR_NONE)
  {
    return TOF_STATUS_OK;
  }
  if (error == VL53L0X_ERROR_CONTROL_INTERFACE)
  {
    return TOF_STATUS_BUS_ERROR;
  }
  return TOF_STATUS_API_ERROR;
}

TofStatus TofVl53l0x_AssignAddress(I2C_HandleTypeDef *i2c_handle,
                                   uint8_t current_address_7bit,
                                   uint8_t new_address_7bit)
{
  VL53L0X_Dev_t device;
  VL53L0X_Error error;
  uint16_t current_address_8bit;
  uint16_t new_address_8bit;

  if ((i2c_handle == NULL) ||
      !TofVl53l0x_AddressValid(current_address_7bit) ||
      !TofVl53l0x_AddressValid(new_address_7bit))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }

  current_address_8bit = (uint16_t)current_address_7bit << 1U;
  new_address_8bit = (uint16_t)new_address_7bit << 1U;
  if (!PlatformI2c_IsDeviceReady(i2c_handle, current_address_8bit, 50U))
  {
    return TOF_STATUS_NOT_PRESENT;
  }
  if (current_address_7bit == new_address_7bit)
  {
    return TOF_STATUS_OK;
  }

  (void)memset(&device, 0, sizeof(device));
  device.I2cHandle = i2c_handle;
  device.I2cDevAddr = (uint8_t)current_address_8bit;
  device.comms_type = 1U;
  device.comms_speed_khz = 400U;

  error = VL53L0X_SetDeviceAddress(&device, (uint8_t)new_address_8bit);
  if (error == VL53L0X_ERROR_CONTROL_INTERFACE)
  {
    return TOF_STATUS_BUS_ERROR;
  }
  if (error != VL53L0X_ERROR_NONE)
  {
    return TOF_STATUS_API_ERROR;
  }

  return PlatformI2c_IsDeviceReady(i2c_handle, new_address_8bit, 50U)
           ? TOF_STATUS_OK
           : TOF_STATUS_BUS_ERROR;
}

TofStatus TofVl53l0x_Init(TofVl53l0x *sensor,
                          I2C_HandleTypeDef *i2c_handle,
                          uint8_t address_7bit,
                          uint32_t timing_budget_us)
{
  VL53L0X_Error error;
  uint8_t vhv_settings;
  uint8_t phase_cal;
  uint32_t ref_spad_count;
  uint8_t is_aperture_spads;

  if ((sensor == NULL) ||
      (i2c_handle == NULL) ||
      !TofVl53l0x_AddressValid(address_7bit) ||
      (timing_budget_us == 0U))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }

  (void)memset(sensor, 0, sizeof(*sensor));
  sensor->api_device.I2cHandle = i2c_handle;
  sensor->api_device.I2cDevAddr = (uint8_t)(address_7bit << 1U);
  sensor->api_device.comms_type = 1U;
  sensor->api_device.comms_speed_khz = 400U;

  if (!PlatformI2c_IsDeviceReady(i2c_handle,
                                 sensor->api_device.I2cDevAddr,
                                 50U))
  {
    return TOF_STATUS_NOT_PRESENT;
  }

  error = VL53L0X_DataInit(&sensor->api_device);
  if (error == VL53L0X_ERROR_NONE)
  {
    error = VL53L0X_StaticInit(&sensor->api_device);
  }
  if (error == VL53L0X_ERROR_NONE)
  {
    error = VL53L0X_PerformRefCalibration(&sensor->api_device,
                                          &vhv_settings,
                                          &phase_cal);
  }
  if (error == VL53L0X_ERROR_NONE)
  {
    error = VL53L0X_PerformRefSpadManagement(&sensor->api_device,
                                             &ref_spad_count,
                                             &is_aperture_spads);
  }
  if (error == VL53L0X_ERROR_NONE)
  {
    error = VL53L0X_SetDeviceMode(&sensor->api_device,
                                  VL53L0X_DEVICEMODE_CONTINUOUS_RANGING);
  }
  if (error == VL53L0X_ERROR_NONE)
  {
    error = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(
      &sensor->api_device,
      timing_budget_us);
  }
  if (error == VL53L0X_ERROR_NONE)
  {
    error = VL53L0X_StartMeasurement(&sensor->api_device);
  }
  if (error != VL53L0X_ERROR_NONE)
  {
    return TofVl53l0x_MapError(sensor, error);
  }

  sensor->initialized = true;
  sensor->ranging = true;
  return TofVl53l0x_MapError(sensor, VL53L0X_ERROR_NONE);
}

/**
 * @brief 读取一条 VL53L0X 测量。
 *
 * 先轮询 data-ready，再读取距离并清中断；range status 非 0 时仍返回 OK，
 * 但把 sample->valid 置 false，防止无效距离进入避障决策。
 */
TofStatus TofVl53l0x_Read(TofVl53l0x *sensor, TofSample *sample)
{
  VL53L0X_RangingMeasurementData_t measurement;
  VL53L0X_Error error;
  uint8_t data_ready;

  if ((sensor == NULL) || (sample == NULL))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }
  if (!sensor->initialized || !sensor->ranging)
  {
    return TOF_STATUS_NOT_INITIALIZED;
  }

  (void)memset(sample, 0, sizeof(*sample));
  error = VL53L0X_GetMeasurementDataReady(&sensor->api_device, &data_ready);
  if (error != VL53L0X_ERROR_NONE)
  {
    return TofVl53l0x_MapError(sensor, error);
  }
  if (data_ready == 0U)
  {
    return TOF_STATUS_NOT_READY;
  }

  error = VL53L0X_GetRangingMeasurementData(&sensor->api_device,
                                             &measurement);
  if (error == VL53L0X_ERROR_NONE)
  {
    error = VL53L0X_ClearInterruptMask(&sensor->api_device, 0U);
  }
  if (error != VL53L0X_ERROR_NONE)
  {
    return TofVl53l0x_MapError(sensor, error);
  }

  sample->distance_mm = measurement.RangeMilliMeter;
  sample->range_status = measurement.RangeStatus;
  sample->valid = measurement.RangeStatus == 0U;
  return TofVl53l0x_MapError(sensor, VL53L0X_ERROR_NONE);
}

/**
 * @brief 停止 VL53L0X 连续测距。
 * @note 只有 ST API 成功后才清除 ranging 标志，失败时保留状态供恢复路径诊断。
 */
TofStatus TofVl53l0x_Stop(TofVl53l0x *sensor)
{
  VL53L0X_Error error;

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

  error = VL53L0X_StopMeasurement(&sensor->api_device);
  if (error == VL53L0X_ERROR_NONE)
  {
    sensor->ranging = false;
  }
  return TofVl53l0x_MapError(sensor, error);
}
