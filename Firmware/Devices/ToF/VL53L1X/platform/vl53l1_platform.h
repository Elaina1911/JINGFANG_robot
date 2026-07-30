/**
 * @file  vl53l1_platform.h
 * @brief STM32H723 platform functions for the ST VL53L1X ULD API.
 */

#ifndef _VL53L1_PLATFORM_H_
#define _VL53L1_PLATFORM_H_

#include "vl53l1_types.h"
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

int8_t VL53L1X_PlatformBindI2C(I2C_HandleTypeDef *i2c_handle);

int8_t VL53L1_WriteMulti(uint16_t deviceAddress,
                         uint16_t registerAddress,
                         uint8_t *pdata,
                         uint32_t count);
int8_t VL53L1_ReadMulti(uint16_t deviceAddress,
                        uint16_t registerAddress,
                        uint8_t *pdata,
                        uint32_t count);
int8_t VL53L1_WrByte(uint16_t deviceAddress,
                     uint16_t registerAddress,
                     uint8_t data);
int8_t VL53L1_WrWord(uint16_t deviceAddress,
                     uint16_t registerAddress,
                     uint16_t data);
int8_t VL53L1_WrDWord(uint16_t deviceAddress,
                      uint16_t registerAddress,
                      uint32_t data);
int8_t VL53L1_RdByte(uint16_t deviceAddress,
                     uint16_t registerAddress,
                     uint8_t *pdata);
int8_t VL53L1_RdWord(uint16_t deviceAddress,
                     uint16_t registerAddress,
                     uint16_t *pdata);
int8_t VL53L1_RdDWord(uint16_t deviceAddress,
                      uint16_t registerAddress,
                      uint32_t *pdata);

#ifdef __cplusplus
}
#endif

#endif /* _VL53L1_PLATFORM_H_ */
