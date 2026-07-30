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

#define TOF_VL53L0X_DEFAULT_ADDRESS_7BIT 0x29U

typedef struct
{
  VL53L0X_Dev_t api_device;
  VL53L0X_Error last_api_error;
  bool initialized;
  bool ranging;
} TofVl53l0x;

TofStatus TofVl53l0x_AssignAddress(I2C_HandleTypeDef *i2c_handle,
                                   uint8_t current_address_7bit,
                                   uint8_t new_address_7bit);
TofStatus TofVl53l0x_Init(TofVl53l0x *sensor,
                          I2C_HandleTypeDef *i2c_handle,
                          uint8_t address_7bit,
                          uint32_t timing_budget_us);
TofStatus TofVl53l0x_Read(TofVl53l0x *sensor, TofSample *sample);
TofStatus TofVl53l0x_Stop(TofVl53l0x *sensor);

#ifdef __cplusplus
}
#endif

#endif /* TOF_VL53L0X_H */
