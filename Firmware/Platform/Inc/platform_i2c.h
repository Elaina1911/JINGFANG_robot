#ifndef PLATFORM_I2C_H
#define PLATFORM_I2C_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

bool PlatformI2c_RegisterBus(I2C_HandleTypeDef *i2c_handle);
bool PlatformI2c_Lock(I2C_HandleTypeDef *i2c_handle, uint32_t timeout_ms);
bool PlatformI2c_Unlock(I2C_HandleTypeDef *i2c_handle);
bool PlatformI2c_IsDeviceReady(I2C_HandleTypeDef *i2c_handle,
                               uint16_t device_address_8bit,
                               uint32_t timeout_ms);
bool PlatformI2c_MemWrite(I2C_HandleTypeDef *i2c_handle,
                          uint16_t device_address_8bit,
                          uint16_t register_address,
                          uint16_t register_address_size,
                          const uint8_t *data,
                          uint32_t count);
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
