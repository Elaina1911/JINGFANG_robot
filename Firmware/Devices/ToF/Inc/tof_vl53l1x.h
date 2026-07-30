#ifndef TOF_VL53L1X_H
#define TOF_VL53L1X_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"
#include "tof_sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TOF_VL53L1X_DEFAULT_ADDRESS_7BIT 0x29U

typedef enum
{
  TOF_VL53L1X_DISTANCE_SHORT = 1,
  TOF_VL53L1X_DISTANCE_LONG = 2
} TofVl53l1xDistanceMode;

typedef struct
{
  I2C_HandleTypeDef *i2c_handle;
  uint16_t address_8bit;
  int8_t last_api_error;
  bool initialized;
  bool ranging;
} TofVl53l1x;

TofStatus TofVl53l1x_Init(TofVl53l1x *sensor,
                          I2C_HandleTypeDef *i2c_handle,
                          uint8_t address_7bit,
                          TofVl53l1xDistanceMode distance_mode,
                          uint16_t timing_budget_ms,
                          uint32_t inter_measurement_ms);
TofStatus TofVl53l1x_Read(TofVl53l1x *sensor, TofSample *sample);
TofStatus TofVl53l1x_Stop(TofVl53l1x *sensor);

#ifdef __cplusplus
}
#endif

#endif /* TOF_VL53L1X_H */
