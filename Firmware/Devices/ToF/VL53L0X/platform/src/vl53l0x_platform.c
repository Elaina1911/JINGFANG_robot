/*******************************************************************************
Copyright (C) 2015, STMicroelectronics International N.V.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the conditions in the ST source
headers are retained. This platform implementation is adapted for STM32H723,
STM32 HAL I2C and CMSIS-RTOS2.
*******************************************************************************/

#include "vl53l0x_platform.h"

#include <limits.h>

#include "cmsis_os2.h"
#include "platform_i2c.h"

#define VL53L0X_BUS_LOCK_TIMEOUT_MS 100U
#define VL53L0X_POLL_DELAY_MS         2U

static bool VL53L0X_DeviceValid(VL53L0X_DEV Dev)
{
  return (Dev != NULL) &&
         (Dev->I2cHandle != NULL) &&
         ((Dev->I2cDevAddr & 1U) == 0U);
}

static VL53L0X_Error VL53L0X_I2cResult(bool success)
{
  return success ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV Dev)
{
  if (!VL53L0X_DeviceValid(Dev))
  {
    return VL53L0X_ERROR_INVALID_PARAMS;
  }

  return VL53L0X_I2cResult(PlatformI2c_Lock(Dev->I2cHandle,
                                            VL53L0X_BUS_LOCK_TIMEOUT_MS));
}

VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV Dev)
{
  if (!VL53L0X_DeviceValid(Dev))
  {
    return VL53L0X_ERROR_INVALID_PARAMS;
  }

  return VL53L0X_I2cResult(PlatformI2c_Unlock(Dev->I2cHandle));
}

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev,
                                 uint8_t index,
                                 uint8_t *pdata,
                                 uint32_t count)
{
  if (!VL53L0X_DeviceValid(Dev) ||
      ((count > 0U) && (pdata == NULL)) ||
      (count > UINT16_MAX))
  {
    return VL53L0X_ERROR_INVALID_PARAMS;
  }

  return VL53L0X_I2cResult(PlatformI2c_MemWrite(Dev->I2cHandle,
                                                Dev->I2cDevAddr,
                                                index,
                                                I2C_MEMADD_SIZE_8BIT,
                                                pdata,
                                                count));
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev,
                                uint8_t index,
                                uint8_t *pdata,
                                uint32_t count)
{
  if (!VL53L0X_DeviceValid(Dev) ||
      ((count > 0U) && (pdata == NULL)) ||
      (count > UINT16_MAX))
  {
    return VL53L0X_ERROR_INVALID_PARAMS;
  }

  return VL53L0X_I2cResult(PlatformI2c_MemRead(Dev->I2cHandle,
                                               Dev->I2cDevAddr,
                                               index,
                                               I2C_MEMADD_SIZE_8BIT,
                                               pdata,
                                               count));
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV Dev, uint8_t index, uint8_t data)
{
  return VL53L0X_WriteMulti(Dev, index, &data, 1U);
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV Dev, uint8_t index, uint16_t data)
{
  uint8_t bytes[2] = {
    (uint8_t)(data >> 8U),
    (uint8_t)data
  };

  return VL53L0X_WriteMulti(Dev, index, bytes, sizeof(bytes));
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t data)
{
  uint8_t bytes[4] = {
    (uint8_t)(data >> 24U),
    (uint8_t)(data >> 16U),
    (uint8_t)(data >> 8U),
    (uint8_t)data
  };

  return VL53L0X_WriteMulti(Dev, index, bytes, sizeof(bytes));
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV Dev, uint8_t index, uint8_t *data)
{
  return VL53L0X_ReadMulti(Dev, index, data, 1U);
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV Dev, uint8_t index, uint16_t *data)
{
  uint8_t bytes[2];
  VL53L0X_Error status;

  if (data == NULL)
  {
    return VL53L0X_ERROR_INVALID_PARAMS;
  }

  status = VL53L0X_ReadMulti(Dev, index, bytes, sizeof(bytes));
  if (status == VL53L0X_ERROR_NONE)
  {
    *data = ((uint16_t)bytes[0] << 8U) | bytes[1];
  }
  return status;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t *data)
{
  uint8_t bytes[4];
  VL53L0X_Error status;

  if (data == NULL)
  {
    return VL53L0X_ERROR_INVALID_PARAMS;
  }

  status = VL53L0X_ReadMulti(Dev, index, bytes, sizeof(bytes));
  if (status == VL53L0X_ERROR_NONE)
  {
    *data = ((uint32_t)bytes[0] << 24U) |
            ((uint32_t)bytes[1] << 16U) |
            ((uint32_t)bytes[2] << 8U) |
            bytes[3];
  }
  return status;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV Dev,
                                 uint8_t index,
                                 uint8_t AndData,
                                 uint8_t OrData)
{
  VL53L0X_Error status;
  uint8_t data;

  status = VL53L0X_LockSequenceAccess(Dev);
  if (status != VL53L0X_ERROR_NONE)
  {
    return status;
  }

  status = VL53L0X_RdByte(Dev, index, &data);
  if (status == VL53L0X_ERROR_NONE)
  {
    data = (data & AndData) | OrData;
    status = VL53L0X_WrByte(Dev, index, data);
  }

  if (VL53L0X_UnlockSequenceAccess(Dev) != VL53L0X_ERROR_NONE)
  {
    status = VL53L0X_ERROR_CONTROL_INTERFACE;
  }
  return status;
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev)
{
  (void)Dev;

  if ((osKernelGetState() == osKernelRunning) && (__get_IPSR() == 0U))
  {
    uint32_t ticks = (osKernelGetTickFreq() * VL53L0X_POLL_DELAY_MS + 999U) / 1000U;
    (void)osDelay((ticks == 0U) ? 1U : ticks);
  }
  else
  {
    HAL_Delay(VL53L0X_POLL_DELAY_MS);
  }

  return VL53L0X_ERROR_NONE;
}
