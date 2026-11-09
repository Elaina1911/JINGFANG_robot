/**
 * @file obstacle.h
 * @brief 五路 ToF 避障服务配置和快照接口。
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
  /** 轮询任务两次读取之间的目标间隔，单位 ms。 */
  uint32_t poll_period_ms;
  /** 单路样本超过该年龄即视为不可用，单位 ms。 */
  uint32_t sample_timeout_ms;
  /** 启动/读取失败后的首次重试延迟，单位 ms。 */
  uint32_t recovery_initial_delay_ms;
  /** 指数退避的最大重试延迟，单位 ms。 */
  uint32_t recovery_max_delay_ms;
  /** 每路停止/释放阈值，单位 mm；索引按车体视场从左到右。 */
  uint16_t stop_distance_mm[TOF_BOARD_SENSOR_COUNT];
  uint16_t release_distance_mm[TOF_BOARD_SENSOR_COUNT];
} ObstacleConfig;

typedef struct
{
  /** 服务发布序号，每次复制完整五路快照递增。 */
  uint32_t sequence;
  /** 本次完整快照发布的本地时间，单位 ms。 */
  uint32_t published_time_ms;
  /** 已完成至少一次初始化的传感器位图。 */
  uint32_t initialized_mask;
  /** 本次样本通过距离/状态校验的传感器位图。 */
  uint32_t valid_mask;
  /** 当前距离低于停止阈值的传感器位图。 */
  uint32_t blocked_mask;
  /** 初始化失败、读失败或样本超时的传感器位图。 */
  uint32_t unavailable_mask;
  /** 左侧/左前/中前/右前/右侧的距离，单位 mm。 */
  uint16_t distance_mm[TOF_BOARD_SENSOR_COUNT];
  /** 厂商范围状态码，原样保留供诊断使用。 */
  uint8_t range_status[TOF_BOARD_SENSOR_COUNT];
  /** 各路样本采集时间，单位 ms。 */
  uint32_t sample_time_ms[TOF_BOARD_SENSOR_COUNT];
  /** 各路最近一次底层 API 返回状态。 */
  TofStatus status[TOF_BOARD_SENSOR_COUNT];
  TofReadTrace front_center_trace;
  uint32_t front_center_start_count;
  uint32_t front_center_max_poll_gap_ms;
  uint32_t front_center_last_measurement_ms;
  uint8_t front_center_error_count;
  uint8_t front_center_recovery_reason; /**< 0=none, 1=no new result, 2=API errors. */
} ObstacleSnapshot;

/** @brief 创建 ToF 轮询任务并先置安全禁止位。 */
bool Obstacle_Start(const ObstacleConfig *config);
/** @brief 非阻塞读取五路距离、阻挡和可用性位图。 */
bool Obstacle_GetSnapshot(ObstacleSnapshot *snapshot);

#endif /* OBSTACLE_H */
