/**
 * @file tof_vl53l1x.h
 * @brief VL53L1X ST ULD API 的启动等待、预算配置和测量封装。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef TOF_VL53L1X_H
#define TOF_VL53L1X_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"
#include "tof_sensor.h"
#include "tof_read_trace.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief VL53L1X 默认 7 位 I2C 地址；ST API 使用左移后的 8 位值。 */
#define TOF_VL53L1X_DEFAULT_ADDRESS_7BIT 0x29U

/** @brief VL53L1X 测距模式；长距离模式对环境光更敏感。 */
typedef enum
{
  TOF_VL53L1X_DISTANCE_SHORT = 1,
  TOF_VL53L1X_DISTANCE_LONG = 2
} TofVl53l1xDistanceMode;

/**
 * @brief VL53L1X 自有 wrapper 的生命周期状态。
 * @param address_8bit 传给 ST API 的 8 位地址。
 * @param last_api_error 最近一次 API 错误码，便于区分超时与总线失败。
 */
typedef struct
{
  /** 该传感器使用的 HAL I2C 句柄。 */
  I2C_HandleTypeDef *i2c_handle;
  /** 传给 ST API 的 8 位 I2C 地址。 */
  uint16_t address_8bit;
  /** 最近一次 ULD API 错误码，便于区分初始化/测量失败。 */
  int8_t last_api_error;
  /** 是否完成初始化和测量预算配置。 */
  bool initialized;
  /** 是否已开启连续测距。 */
  bool ranging;
  /** 最近已成功读取并确认中断的硬件测量序号（允许 8 位回绕）。 */
  uint8_t last_stream_count;
  bool has_stream_count;
  bool ready_rearmed; /**< Observed not-ready after the preceding acknowledged result. */
  TofReadTrace trace;
} TofVl53l1x;

/**
 * @brief 等待传感器启动、配置预算/周期并开始连续测距。
 * @param timing_budget_ms 单次测量预算，单位 ms。
 * @param inter_measurement_ms 连续测量间隔，必须严格大于预算，单位 ms。
 */
TofStatus TofVl53l1x_Init(TofVl53l1x *sensor,
                          I2C_HandleTypeDef *i2c_handle,
                          uint8_t address_7bit,
                          TofVl53l1xDistanceMode distance_mode,
                          uint16_t timing_budget_ms,
                          uint32_t inter_measurement_ms);
/** @brief 读取已就绪的 VL53L1X 距离、状态并清除数据就绪中断。 */
TofStatus TofVl53l1x_Read(TofVl53l1x *sensor, TofSample *sample);
/** @brief 停止 VL53L1X 连续测距并更新 wrapper 状态。 */
TofStatus TofVl53l1x_Stop(TofVl53l1x *sensor);

#ifdef __cplusplus
}
#endif

#endif /* TOF_VL53L1X_H */
