/*
 * This file is part of the VL53L1 platform adaptation.
 * Copyright (c) 2016, STMicroelectronics - All Rights Reserved.
 * License terms: BSD 3-clause "New" or "Revised" License.
 * Adapted for STM32H723 HAL I2C and CMSIS-RTOS2.
 */

#include "vl53l1_platform.h"

#include <limits.h>

#include "../core/vl53l1_error_codes.h"
#include "platform_i2c.h"

static I2C_HandleTypeDef *vl53l1x_i2c_handle;

static bool VL53L1X_ParametersValid(uint16_t device_address,
                                    const void *data,
                                    uint32_t count)
{
  return (vl53l1x_i2c_handle != NULL) &&
         (device_address <= 0xFEU) &&
         ((device_address & 1U) == 0U) &&
         (count <= UINT16_MAX) &&
         ((count == 0U) || (data != NULL));
}

int8_t VL53L1X_PlatformBindI2C(I2C_HandleTypeDef *i2c_handle)
{
  if (i2c_handle == NULL)
  {
    return VL53L1_ERROR_INVALID_PARAMS;
  }

  vl53l1x_i2c_handle = i2c_handle;
  return VL53L1_ERROR_NONE;
}

int8_t VL53L1_WriteMulti(uint16_t deviceAddress,
                         uint16_t registerAddress,
                         uint8_t *pdata,
                         uint32_t count)
{
  if (!VL53L1X_ParametersValid(deviceAddress, pdata, count))
  {
    return VL53L1_ERROR_INVALID_PARAMS;
  }

  return PlatformI2c_MemWrite(vl53l1x_i2c_handle,
                              deviceAddress,
                              registerAddress,
                              I2C_MEMADD_SIZE_16BIT,
                              pdata,
                              count)
           ? VL53L1_ERROR_NONE
           : VL53L1_ERROR_CONTROL_INTERFACE;
}

int8_t VL53L1_ReadMulti(uint16_t deviceAddress,
                        uint16_t registerAddress,
                        uint8_t *pdata,
                        uint32_t count)
{
  if (!VL53L1X_ParametersValid(deviceAddress, pdata, count))
  {
    return VL53L1_ERROR_INVALID_PARAMS;
  }

  return PlatformI2c_MemRead(vl53l1x_i2c_handle,
                             deviceAddress,
                             registerAddress,
                             I2C_MEMADD_SIZE_16BIT,
                             pdata,
                             count)
           ? VL53L1_ERROR_NONE
           : VL53L1_ERROR_CONTROL_INTERFACE;
}

int8_t VL53L1_WrByte(uint16_t deviceAddress,
                     uint16_t registerAddress,
                     uint8_t data)
{
  return VL53L1_WriteMulti(deviceAddress, registerAddress, &data, 1U);
}

int8_t VL53L1_WrWord(uint16_t deviceAddress,
                     uint16_t registerAddress,
                     uint16_t data)
{
  uint8_t bytes[2] = {
    (uint8_t)(data >> 8U),
    (uint8_t)data
  };

  return VL53L1_WriteMulti(deviceAddress,
                           registerAddress,
                           bytes,
                           sizeof(bytes));
}

int8_t VL53L1_WrDWord(uint16_t deviceAddress,
                      uint16_t registerAddress,
                      uint32_t data)
{
  uint8_t bytes[4] = {
    (uint8_t)(data >> 24U),
    (uint8_t)(data >> 16U),
    (uint8_t)(data >> 8U),
    (uint8_t)data
  };

  return VL53L1_WriteMulti(deviceAddress,
                           registerAddress,
                           bytes,
                           sizeof(bytes));
}

int8_t VL53L1_RdByte(uint16_t deviceAddress,
                     uint16_t registerAddress,
                     uint8_t *pdata)
{
  return VL53L1_ReadMulti(deviceAddress, registerAddress, pdata, 1U);
}

int8_t VL53L1_RdWord(uint16_t deviceAddress,
                     uint16_t registerAddress,
                     uint16_t *pdata)
{
  uint8_t bytes[2];
  int8_t status;

  if (pdata == NULL)
  {
    return VL53L1_ERROR_INVALID_PARAMS;
  }

  status = VL53L1_ReadMulti(deviceAddress,
                            registerAddress,
                            bytes,
                            sizeof(bytes));
  if (status == VL53L1_ERROR_NONE)
  {
    *pdata = ((uint16_t)bytes[0] << 8U) | bytes[1];
  }
  return status;
}

int8_t VL53L1_RdDWord(uint16_t deviceAddress,
                      uint16_t registerAddress,
                      uint32_t *pdata)
{
  uint8_t bytes[4];
  int8_t status;

  if (pdata == NULL)
  {
    return VL53L1_ERROR_INVALID_PARAMS;
  }

  status = VL53L1_ReadMulti(deviceAddress,
                            registerAddress,
                            bytes,
                            sizeof(bytes));
  if (status == VL53L1_ERROR_NONE)
  {
    *pdata = ((uint32_t)bytes[0] << 24U) |
             ((uint32_t)bytes[1] << 16U) |
             ((uint32_t)bytes[2] << 8U) |
             bytes[3];
  }
  return status;
}
