/**
 * @file tof_board.h
 * @brief 避障服务主机测试使用的三路 ToF 板级契约替身。
 *
 * 该头文件只复现 obstacle.c 依赖的方向、状态、样本和函数签名，不包含
 * VL53L0X/VL53L1X vendor API；实际型号与 I2C/XSHUT 绑定由正式设备层负责。
 */
#ifndef JINGFANG_TEST_TOF_BOARD_H
#define JINGFANG_TEST_TOF_BOARD_H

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

typedef enum
{
  TOF_BOARD_SENSOR_FRONT = 0,
  TOF_BOARD_SENSOR_LEFT,
  TOF_BOARD_SENSOR_RIGHT,
  TOF_BOARD_SENSOR_COUNT
} TofBoardSensor;

#define TOF_BOARD_SENSOR_MASK(sensor) \
  (UINT32_C(1) << (uint32_t)(sensor))
#define TOF_BOARD_ALL_SENSORS_MASK \
  ((UINT32_C(1) << (uint32_t)TOF_BOARD_SENSOR_COUNT) - UINT32_C(1))

typedef struct
{
  bool initialized[TOF_BOARD_SENSOR_COUNT];
} TofBoard;

bool TofBoard_Init(TofBoard *board);
void TofBoard_ShutdownAll(TofBoard *board);
void TofBoard_ShutdownSensor(TofBoard *board, TofBoardSensor sensor);
TofStatus TofBoard_StartSensor(TofBoard *board, TofBoardSensor sensor);
TofStatus TofBoard_Read(TofBoard *board, TofBoardSensor sensor,
                        TofSample *sample);
bool TofBoard_IsInitialized(const TofBoard *board, TofBoardSensor sensor);

#endif /* JINGFANG_TEST_TOF_BOARD_H */
