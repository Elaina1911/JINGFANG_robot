#ifndef TOF_SENSOR_H
#define TOF_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  TOF_STATUS_OK = 0,
  TOF_STATUS_NOT_READY,
  TOF_STATUS_INVALID_ARGUMENT,
  TOF_STATUS_NOT_INITIALIZED,
  TOF_STATUS_NOT_PRESENT,
  TOF_STATUS_TIMEOUT,
  TOF_STATUS_BUS_ERROR,
  TOF_STATUS_API_ERROR
} TofStatus;

typedef struct
{
  uint16_t distance_mm;
  uint8_t range_status;
  bool valid;
} TofSample;

#endif /* TOF_SENSOR_H */
