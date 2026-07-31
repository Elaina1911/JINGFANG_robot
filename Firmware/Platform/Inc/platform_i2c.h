/**
 * @file platform_i2c.h
 * @brief 多传感器 I2C 总线互斥与有限超时访问接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef PLATFORM_I2C_H
#define PLATFORM_I2C_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 注册 I2C 句柄并创建共享 mutex。 */
bool PlatformI2c_RegisterBus(I2C_HandleTypeDef *i2c_handle);
/** @brief 获取总线 mutex。 */
bool PlatformI2c_Lock(I2C_HandleTypeDef *i2c_handle, uint32_t timeout_ms);
/** @brief 释放总线 mutex。 */
bool PlatformI2c_Unlock(I2C_HandleTypeDef *i2c_handle);
/** @brief 探测 8 位地址是否应答。 */
bool PlatformI2c_IsDeviceReady(I2C_HandleTypeDef *i2c_handle,
                               uint16_t device_address_8bit,
                               uint32_t timeout_ms);
/** @brief 互斥执行寄存器写事务。 */
bool PlatformI2c_MemWrite(I2C_HandleTypeDef *i2c_handle,
                          uint16_t device_address_8bit,
                          uint16_t register_address,
                          uint16_t register_address_size,
                          const uint8_t *data,
                          uint32_t count);
/** @brief 互斥执行寄存器读事务。 */
bool PlatformI2c_MemRead(I2C_HandleTypeDef *i2c_handle,
                         uint16_t device_address_8bit,
                         uint16_t register_address,
                         uint16_t register_address_size,
                         uint8_t *data,
                         uint32_t count);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_I2C_H */
