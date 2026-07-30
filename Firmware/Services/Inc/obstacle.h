#ifndef OBSTACLE_H
#define OBSTACLE_H

#include <stdbool.h>
#include <stdint.h>

#include "tof_board.h"

typedef struct
{
  uint32_t poll_period_ms;
  uint32_t sample_timeout_ms;
  uint32_t recovery_initial_delay_ms;
  uint32_t recovery_max_delay_ms;
  uint16_t stop_distance_mm[TOF_BOARD_SENSOR_COUNT];
  uint16_t release_distance_mm[TOF_BOARD_SENSOR_COUNT];
} ObstacleConfig;

typedef struct
{
  uint32_t sequence;
  uint32_t published_time_ms;
  uint32_t initialized_mask;
  uint32_t valid_mask;
  uint32_t blocked_mask;
  uint32_t unavailable_mask;
  uint16_t distance_mm[TOF_BOARD_SENSOR_COUNT];
  uint8_t range_status[TOF_BOARD_SENSOR_COUNT];
  uint32_t sample_time_ms[TOF_BOARD_SENSOR_COUNT];
  TofStatus status[TOF_BOARD_SENSOR_COUNT];
} ObstacleSnapshot;

bool Obstacle_Start(const ObstacleConfig *config);
bool Obstacle_GetSnapshot(ObstacleSnapshot *snapshot);

#endif /* OBSTACLE_H */
