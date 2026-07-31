/**
 * @file obstacle.h
 * @brief 三路 ToF 避障服务配置和快照接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef OBSTACLE_H
#define OBSTACLE_H

#include <stdbool.h>
#include <stdint.h>

#include "tof_board.h"

typedef struct
{
  /** 轮询周期和样本新鲜度，单位 ms。 */
  uint32_t poll_period_ms;
  uint32_t sample_timeout_ms;
  uint32_t recovery_initial_delay_ms;
  uint32_t recovery_max_delay_ms;
  /** 每路停止/释放阈值，单位 mm；索引为 front/left/right。 */
  uint16_t stop_distance_mm[TOF_BOARD_SENSOR_COUNT];
  uint16_t release_distance_mm[TOF_BOARD_SENSOR_COUNT];
} ObstacleConfig;

typedef struct
{
  /** 快照序号和发布时间。 */
  uint32_t sequence;
  uint32_t published_time_ms;
  uint32_t initialized_mask;
  uint32_t valid_mask;
  uint32_t blocked_mask;
  uint32_t unavailable_mask;
  /** front/left/right 的距离，单位 mm。 */
  uint16_t distance_mm[TOF_BOARD_SENSOR_COUNT];
  uint8_t range_status[TOF_BOARD_SENSOR_COUNT];
  uint32_t sample_time_ms[TOF_BOARD_SENSOR_COUNT];
  TofStatus status[TOF_BOARD_SENSOR_COUNT];
} ObstacleSnapshot;

/** @brief 创建 ToF 轮询任务并先置安全禁止位。 */
bool Obstacle_Start(const ObstacleConfig *config);
/** @brief 非阻塞读取三路距离、阻挡和可用性位图。 */
bool Obstacle_GetSnapshot(ObstacleSnapshot *snapshot);

#endif /* OBSTACLE_H */
