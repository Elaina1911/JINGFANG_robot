/**
 * @file tof_vl53l0x.h
 * @brief VL53L0X ST API 的地址、初始化、连续测距和错误映射封装。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef TOF_VL53L0X_H
#define TOF_VL53L0X_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"
#include "tof_sensor.h"
#include "vl53l0x_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief VL53L0X 上电后的默认 7 位 I2C 地址；HAL 调用时需左移一位。 */
#define TOF_VL53L0X_DEFAULT_ADDRESS_7BIT 0x29U

/**
 * @brief VL53L0X 自有封装状态，不向 ST vendor core 暴露 HAL 细节。
 * @param api_device ST API 使用的设备对象，I2cDevAddr 为 8 位地址。
 * @param last_api_error 最近一次 ST API 错误码，用于故障诊断。
 * @param initialized 是否完成 DataInit、校准和测量预算配置。
 * @param ranging 是否已启动连续测距。
 */
typedef struct
{
  /** 传给 ST API 的设备对象，包含 HAL I2C 绑定和 8 位地址。 */
  VL53L0X_Dev_t api_device;
  /** 最近一次 ST API 返回的错误码。 */
  VL53L0X_Error last_api_error;
  /** 是否已完成 DataInit、校准和测量预算配置。 */
  bool initialized;
  /** 是否已经启动连续测距。 */
  bool ranging;
} TofVl53l0x;

/**
 * @brief 将当前唯一上电的 VL53L0X 改到新的 7 位地址。
 * @note 只有同一 I2C 总线上其他同型号器件均处于 XSHUT 低电平时才安全。
 */
TofStatus TofVl53l0x_AssignAddress(I2C_HandleTypeDef *i2c_handle,
                                   uint8_t current_address_7bit,
                                   uint8_t new_address_7bit);
/**
 * @brief 初始化并启动 VL53L0X 连续测距。
 * @param timing_budget_us 单次测量预算，单位 us；0 或非法地址返回参数错误。
 */
TofStatus TofVl53l0x_Init(TofVl53l0x *sensor,
                          I2C_HandleTypeDef *i2c_handle,
                          uint8_t address_7bit,
                          uint32_t timing_budget_us);
/** @brief 读取一条已就绪的 VL53L0X 测量并映射 range status。 */
TofStatus TofVl53l0x_Read(TofVl53l0x *sensor, TofSample *sample);
/** @brief 停止连续测距；重复停止视为成功。 */
TofStatus TofVl53l0x_Stop(TofVl53l0x *sensor);

#ifdef __cplusplus
}
#endif

#endif /* TOF_VL53L0X_H */
