#include "wheel_speed_estimator.h"

#include <assert.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>

static WheelSpeedEstimator NewEstimator(void)
{
  WheelSpeedEstimator estimator;
  WheelSpeedEstimatorConfig config = {
    .counts_per_revolution = 52U,
    .stop_timeout_ms = 300U,
    .window_min_counts = 2U
  };

  assert(WheelSpeedEstimator_Init(&estimator, &config));
  return estimator;
}

static WheelSpeedEstimatorInput Input(int32_t count,
                                      uint32_t edge_count,
                                      int8_t last_delta,
                                      uint32_t last_edge_time_ms,
                                      uint32_t last_edge_period_ms)
{
  WheelSpeedEstimatorInput input = {
    .count = count,
    .edge_count = edge_count,
    .last_delta = last_delta,
    .last_edge_time_ms = last_edge_time_ms,
    .last_edge_period_ms = last_edge_period_ms
  };

  return input;
}

static bool Update(WheelSpeedEstimator *estimator,
                   int32_t count,
                   uint32_t edge_count,
                   int8_t last_delta,
                   uint32_t last_edge_time_ms,
                   uint32_t last_edge_period_ms,
                   uint32_t now_ms,
                   WheelSpeedEstimate *estimate)
{
  WheelSpeedEstimatorInput input = Input(count, edge_count, last_delta,
                                         last_edge_time_ms,
                                         last_edge_period_ms);

  return WheelSpeedEstimator_Update(estimator, &input, now_ms, estimate);
}

static void Test_HighSpeedWindowAverage(void)
{
  WheelSpeedEstimator estimator = NewEstimator();
  WheelSpeedEstimate estimate;

  assert(Update(&estimator, 0, 0U, 0, 0U, 0U, 0U, &estimate));
  assert(Update(&estimator, 26, 26U, 1, 500U, 19U, 500U, &estimate));
  assert(estimate.delta_count == 26);
  assert(estimate.rpm_milli == 60000);
  assert(estimate.moving);
}

static void Test_LowSpeedPeriodEstimate(void)
{
  WheelSpeedEstimator estimator = NewEstimator();
  WheelSpeedEstimate estimate;

  assert(Update(&estimator, 0, 0U, 0, 0U, 0U, 0U, &estimate));
  assert(Update(&estimator, 1, 1U, 1, 1000U, 1000U, 1000U, &estimate));
  assert(estimate.delta_count == 1);
  assert(estimate.rpm_milli == 1153);
}

static void Test_ReversePeriodEstimate(void)
{
  WheelSpeedEstimator estimator = NewEstimator();
  WheelSpeedEstimate estimate;

  assert(Update(&estimator, 0, 0U, 0, 0U, 0U, 0U, &estimate));
  assert(Update(&estimator, -1, 1U, -1, 500U, 500U, 500U, &estimate));
  assert(estimate.rpm_milli == -2307);
}

static void Test_StopTimeout(void)
{
  WheelSpeedEstimator estimator = NewEstimator();
  WheelSpeedEstimate estimate;

  assert(Update(&estimator, 0, 0U, 0, 0U, 0U, 0U, &estimate));
  assert(Update(&estimator, 1, 1U, 1, 100U, 100U, 100U, &estimate));
  assert(estimate.rpm_milli == 11538);

  assert(Update(&estimator, 1, 1U, 1, 100U, 100U, 399U, &estimate));
  assert(estimate.rpm_milli == 11538);
  assert(!estimate.timed_out);

  assert(Update(&estimator, 1, 1U, 1, 100U, 100U, 400U, &estimate));
  assert(estimate.rpm_milli == 0);
  assert(estimate.timed_out);
}

static void Test_CountWraparound(void)
{
  WheelSpeedEstimator estimator = NewEstimator();
  WheelSpeedEstimate estimate;

  assert(Update(&estimator, INT32_MAX - 1, 10U, 1,
                100U, 20U, 100U, &estimate));
  assert(Update(&estimator, INT32_MIN + 2, 14U, 1,
                200U, 25U, 200U, &estimate));
  assert(estimate.delta_count == 4);
  assert(estimate.rpm_milli == 46153);
}

static void Test_InvalidConfig(void)
{
  WheelSpeedEstimator estimator;
  WheelSpeedEstimatorConfig config = {
    .counts_per_revolution = 0U,
    .stop_timeout_ms = 300U,
    .window_min_counts = 2U
  };

  assert(!WheelSpeedEstimator_Init(&estimator, &config));
}

int main(void)
{
  Test_HighSpeedWindowAverage();
  Test_LowSpeedPeriodEstimate();
  Test_ReversePeriodEstimate();
  Test_StopTimeout();
  Test_CountWraparound();
  Test_InvalidConfig();
  puts("wheel_speed_estimator_test: ok");
  return 0;
}
