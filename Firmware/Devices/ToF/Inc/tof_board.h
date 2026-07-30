#ifndef TOF_BOARD_H
#define TOF_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "tof_sensor.h"
#include "tof_vl53l0x.h"
#include "tof_vl53l1x.h"

typedef enum
{
  TOF_BOARD_SENSOR_FRONT = 0,
  TOF_BOARD_SENSOR_LEFT,
  TOF_BOARD_SENSOR_RIGHT,
  TOF_BOARD_SENSOR_COUNT
} TofBoardSensor;

#define TOF_BOARD_SENSOR_MASK(sensor) (UINT32_C(1) << (uint32_t)(sensor))
#define TOF_BOARD_ALL_SENSORS_MASK \
  ((UINT32_C(1) << (uint32_t)TOF_BOARD_SENSOR_COUNT) - UINT32_C(1))

typedef struct
{
  TofVl53l0x left;
  TofVl53l0x right;
  TofVl53l1x front;
  bool initialized[TOF_BOARD_SENSOR_COUNT];
} TofBoard;

bool TofBoard_Init(TofBoard *board);
void TofBoard_ShutdownAll(TofBoard *board);
void TofBoard_ShutdownSensor(TofBoard *board, TofBoardSensor sensor);
TofStatus TofBoard_StartSensor(TofBoard *board, TofBoardSensor sensor);
TofStatus TofBoard_Read(TofBoard *board, TofBoardSensor sensor,
                        TofSample *sample);
bool TofBoard_IsInitialized(const TofBoard *board, TofBoardSensor sensor);

#endif /* TOF_BOARD_H */
