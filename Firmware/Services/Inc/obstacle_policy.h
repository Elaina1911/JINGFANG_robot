#ifndef OBSTACLE_POLICY_H
#define OBSTACLE_POLICY_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint16_t stop_distance_mm;
  uint16_t release_distance_mm;
  uint32_t sample_timeout_ms;
  bool blocked;
} ObstaclePolicy;

typedef struct
{
  bool blocked;
  bool unavailable;
} ObstaclePolicyResult;

bool ObstaclePolicy_Init(ObstaclePolicy *policy,
                         uint16_t stop_distance_mm,
                         uint16_t release_distance_mm,
                         uint32_t sample_timeout_ms);
void ObstaclePolicy_Reset(ObstaclePolicy *policy);
ObstaclePolicyResult ObstaclePolicy_Evaluate(ObstaclePolicy *policy,
                                             bool has_valid_sample,
                                             uint16_t distance_mm,
                                             uint32_t sample_time_ms,
                                             uint32_t now_ms);

#endif /* OBSTACLE_POLICY_H */
