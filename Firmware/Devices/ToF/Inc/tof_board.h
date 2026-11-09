/**
 * @file tof_board.h
 * @brief 1 路 VL53L1X 加 4 路 VL53L0X 的 XSHUT、总线和采样编排接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef TOF_BOARD_H
#define TOF_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "tof_sensor.h"
#include "tof_read_trace.h"
#include "tof_vl53l0x.h"
#include "tof_vl53l1x.h"

/** @brief 五路传感器按车体视场从左到右排列。 */
typedef enum
{
  TOF_BOARD_SENSOR_LEFT_SIDE = 0,
  TOF_BOARD_SENSOR_LEFT_FRONT,
  TOF_BOARD_SENSOR_FRONT_CENTER,
  TOF_BOARD_SENSOR_RIGHT_FRONT,
  TOF_BOARD_SENSOR_RIGHT_SIDE,
  TOF_BOARD_SENSOR_COUNT
} TofBoardSensor;

#define TOF_BOARD_L0_SENSOR_COUNT 4U

/** @brief 将单路枚举转换成状态位掩码。 */
#define TOF_BOARD_SENSOR_MASK(sensor) (UINT32_C(1) << (uint32_t)(sensor))
#define TOF_BOARD_ALL_SENSORS_MASK \
  ((UINT32_C(1) << (uint32_t)TOF_BOARD_SENSOR_COUNT) - UINT32_C(1))
#define TOF_BOARD_FRONT_SECTOR_MASK \
  (TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_LEFT_FRONT) | \
   TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_FRONT_CENTER) | \
   TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_RIGHT_FRONT))
#define TOF_BOARD_SIDE_SENSORS_MASK \
  (TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_LEFT_SIDE) | \
   TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_RIGHT_SIDE))

/**
 * @brief ToF 板级资源及各路初始化状态。
 *
 * 当前板级绑定为：TOF1/I2C4 是中前 VL53L1X；TOF2/I2C2、TOF3/I2C1
 * 是左前/右前 VL53L0X；TOF4/I2C5、TOF5/I2C3 是左侧/右侧 VL53L0X。
 * 五路总线独立，所以都使用默认 7 位地址 0x29。
 */
typedef struct
{
  /** 四路 VL53L0X 实例；空间方向到实例的映射由板级绑定表统一维护。 */
  TofVl53l0x l0[TOF_BOARD_L0_SENSOR_COUNT];
  /** 中前 VL53L1X 实例，使用当前板级 I2C4/TOF1。 */
  TofVl53l1x front_center;
  /** 各路是否已完成地址配置和测距启动。 */
  bool initialized[TOF_BOARD_SENSOR_COUNT];
} TofBoard;

/** @brief 清零板级状态并关闭五路 XSHUT，建立安全初态。 */
bool TofBoard_Init(TofBoard *board);
/** @brief 关闭所有 XSHUT 并清除五路 initialized 标志。 */
void TofBoard_ShutdownAll(TofBoard *board);
/** @brief 关闭指定方向传感器，使其不再占用 I2C 地址。 */
void TofBoard_ShutdownSensor(TofBoard *board, TofBoardSensor sensor);
/** @brief 按型号、总线和地址策略启动指定方向传感器。 */
TofStatus TofBoard_StartSensor(TofBoard *board, TofBoardSensor sensor);
/** @brief 读取指定方向的一条统一 ToF 样本。 */
TofStatus TofBoard_Read(TofBoard *board, TofBoardSensor sensor,
                        TofSample *sample);
/** @brief 查询指定方向最近一次初始化是否成功且未被关闭。 */
bool TofBoard_IsInitialized(const TofBoard *board, TofBoardSensor sensor);
/** Called only by the board owner; communication reads the published snapshot. */
bool TofBoard_GetFrontCenterTrace(const TofBoard *board, TofReadTrace *trace);

#endif /* TOF_BOARD_H */
