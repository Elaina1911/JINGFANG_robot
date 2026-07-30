#include "obstacle_policy.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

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

static void Test_TimeWraparound(void)
{
  ObstaclePolicy policy;
  ObstaclePolicyResult result;
  const uint32_t sample_time = UINT32_MAX - 20U;

  assert(ObstaclePolicy_Init(&policy, 300U, 400U, 100U));
  result = ObstaclePolicy_Evaluate(&policy, true, 500U, sample_time, 10U);
  assert(!result.blocked && !result.unavailable);
}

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

int main(void)
{
  Test_Hysteresis();
  Test_MissingAndStaleSamples();
  Test_TimeWraparound();
  Test_InvalidMeasurementCannotChangeBlockedState();
  puts("obstacle_policy_test: PASS");
  return 0;
}
