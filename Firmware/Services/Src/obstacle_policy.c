#include "obstacle_policy.h"

#include <stddef.h>

bool ObstaclePolicy_Init(ObstaclePolicy *policy,
                         uint16_t stop_distance_mm,
                         uint16_t release_distance_mm,
                         uint32_t sample_timeout_ms)
{
  if ((policy == NULL) || (stop_distance_mm == 0U) ||
      (release_distance_mm <= stop_distance_mm) ||
      (sample_timeout_ms == 0U))
  {
    return false;
  }

  policy->stop_distance_mm = stop_distance_mm;
  policy->release_distance_mm = release_distance_mm;
  policy->sample_timeout_ms = sample_timeout_ms;
  policy->blocked = false;
  return true;
}

void ObstaclePolicy_Reset(ObstaclePolicy *policy)
{
  if (policy != NULL)
  {
    policy->blocked = false;
  }
}

ObstaclePolicyResult ObstaclePolicy_Evaluate(ObstaclePolicy *policy,
                                             bool has_valid_sample,
                                             uint16_t distance_mm,
                                             uint32_t sample_time_ms,
                                             uint32_t now_ms)
{
  ObstaclePolicyResult result = {
    .blocked = false,
    .unavailable = true
  };

  if (policy == NULL)
  {
    return result;
  }

  result.blocked = policy->blocked;
  if (!has_valid_sample ||
      ((uint32_t)(now_ms - sample_time_ms) >= policy->sample_timeout_ms))
  {
    return result;
  }

  result.unavailable = false;
  if (!policy->blocked && (distance_mm <= policy->stop_distance_mm))
  {
    policy->blocked = true;
  }
  else if (policy->blocked &&
           (distance_mm >= policy->release_distance_mm))
  {
    policy->blocked = false;
  }

  result.blocked = policy->blocked;
  return result;
}
