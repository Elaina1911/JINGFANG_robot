/**
 * @file obstacle_policy.h
 * @brief 单路 ToF 停止/释放滞回策略接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef OBSTACLE_POLICY_H
#define OBSTACLE_POLICY_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  /** 低于或等于该距离时置 blocked，单位 mm。 */
  uint16_t stop_distance_mm;
  /** 高于或等于该距离时解除 blocked，单位 mm。 */
  uint16_t release_distance_mm;
  /** 样本最大允许年龄，单位 ms。 */
  uint32_t sample_timeout_ms;
  /** 被阻挡锁存状态。 */
  bool blocked;
} ObstaclePolicy;

typedef struct
{
  /** 当前是否阻挡。 */
  bool blocked;
  /** 当前是否没有新鲜有效样本。 */
  bool unavailable;
} ObstaclePolicyResult;

/** @brief 初始化停止/释放阈值和样本超时。 */
bool ObstaclePolicy_Init(ObstaclePolicy *policy,
                         uint16_t stop_distance_mm,
                         uint16_t release_distance_mm,
                         uint32_t sample_timeout_ms);
/** @brief 清除阻挡锁存。 */
void ObstaclePolicy_Reset(ObstaclePolicy *policy);
/** @brief 评估样本新鲜度并推进滞回状态。 */
ObstaclePolicyResult ObstaclePolicy_Evaluate(ObstaclePolicy *policy,
                                             bool has_valid_sample,
                                             uint16_t distance_mm,
                                             uint32_t sample_time_ms,
                                             uint32_t now_ms);

#endif /* OBSTACLE_POLICY_H */
