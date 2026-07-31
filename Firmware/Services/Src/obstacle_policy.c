/**
 * @file obstacle_policy.c
 * @brief 单路 ToF 距离有效性与停止/释放滞回策略。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明模块边界、状态流转和错误处理。
 */
#include "obstacle_policy.h"

#include <stddef.h>

/**
 * @brief 配置单路停止距离、释放距离和样本超时。
 * @note release_distance_mm 必须大于 stop_distance_mm，避免阈值附近抖动。
 */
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

/** @brief 清除 blocked 锁存；传感器重新初始化后调用。 */
void ObstaclePolicy_Reset(ObstaclePolicy *policy)
{
  if (policy != NULL)
  {
    policy->blocked = false;
  }
}

/**
 * @brief 根据最近有效距离更新滞回状态并报告是否可用。
 *
 * 无效样本或年龄达到 sample_timeout_ms 时返回 unavailable=true，并保留已有
 * blocked 锁存；有效距离低于 stop 置位，高于 release 才解除。
 */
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
