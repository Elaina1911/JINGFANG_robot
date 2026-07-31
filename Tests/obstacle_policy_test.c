/**
 * @file obstacle_policy_test.c
 * @brief JINGFANG 巡检机器人 obstacle_policy_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "obstacle_policy.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

/** @brief 验证停止/释放距离滞回避免障碍边界抖动。 */
static void Test_Hysteresis(void)
{
  ObstaclePolicy policy;
  ObstaclePolicyResult result;

  assert(ObstaclePolicy_Init(&policy, 300U, 400U, 150U));

  result = ObstaclePolicy_Evaluate(&policy, true, 500U, 100U, 100U);
  assert(!result.blocked && !result.unavailable);

  result = ObstaclePolicy_Evaluate(&policy, true, 300U, 110U, 110U);
  assert(result.blocked && !result.unavailable);

  result = ObstaclePolicy_Evaluate(&policy, true, 350U, 120U, 120U);
  assert(result.blocked && !result.unavailable);

  result = ObstaclePolicy_Evaluate(&policy, true, 400U, 130U, 130U);
  assert(!result.blocked && !result.unavailable);
}

/** @brief 验证缺失或超时样本进入不可用状态。 */
static void Test_MissingAndStaleSamples(void)
{
  ObstaclePolicy policy;
  ObstaclePolicyResult result;

  assert(ObstaclePolicy_Init(&policy, 200U, 300U, 100U));
  result = ObstaclePolicy_Evaluate(&policy, false, 0U, 0U, 0U);
  assert(result.unavailable);

  result = ObstaclePolicy_Evaluate(&policy, true, 150U, 10U, 10U);
  assert(result.blocked && !result.unavailable);

  result = ObstaclePolicy_Evaluate(&policy, true, 150U, 10U, 110U);
  assert(result.blocked && result.unavailable);
}

/** @brief 验证毫秒 tick 回绕不破坏样本年龄判断。 */
static void Test_TimeWraparound(void)
{
  ObstaclePolicy policy;
  ObstaclePolicyResult result;
  const uint32_t sample_time = UINT32_MAX - 20U;

  assert(ObstaclePolicy_Init(&policy, 300U, 400U, 100U));
  result = ObstaclePolicy_Evaluate(&policy, true, 500U, sample_time, 10U);
  assert(!result.blocked && !result.unavailable);
}

/** @brief 验证无效距离不能错误释放已阻挡状态。 */
static void Test_InvalidMeasurementCannotChangeBlockedState(void)
{
  ObstaclePolicy policy;
  ObstaclePolicyResult result;

  assert(ObstaclePolicy_Init(&policy, 300U, 400U, 150U));

  result = ObstaclePolicy_Evaluate(&policy, true, 250U, 10U, 10U);
  assert(result.blocked && !result.unavailable);

  result = ObstaclePolicy_Evaluate(&policy, false, 600U, 20U, 20U);
  assert(result.blocked && result.unavailable);

  ObstaclePolicy_Reset(&policy);
  result = ObstaclePolicy_Evaluate(&policy, true, 500U, 30U, 30U);
  assert(!result.blocked && !result.unavailable);

  result = ObstaclePolicy_Evaluate(&policy, false, 100U, 40U, 40U);
  assert(!result.blocked && result.unavailable);
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_Hysteresis();
  Test_MissingAndStaleSamples();
  Test_TimeWraparound();
  Test_InvalidMeasurementCannotChangeBlockedState();
  puts("obstacle_policy_test: PASS");
  return 0;
}
