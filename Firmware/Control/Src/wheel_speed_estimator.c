#include "wheel_speed_estimator.h"

#include <limits.h>
#include <stddef.h>

#define WHEEL_SPEED_RPM_MILLI_PER_COUNT_MS 60000000LL

static uint32_t WheelSpeedEstimator_AbsInt32(int32_t value)
{
  if (value >= 0)
  {
    return (uint32_t)value;
  }
  if (value == INT32_MIN)
  {
    return ((uint32_t)INT32_MAX) + 1U;
  }
  return (uint32_t)(-value);
}

static int32_t WheelSpeedEstimator_CountDelta(int32_t current,
                                              int32_t previous)
{
  uint32_t difference = ((uint32_t)current) - ((uint32_t)previous);

  if (difference <= (uint32_t)INT32_MAX)
  {
    return (int32_t)difference;
  }

  difference = 0U - difference;
  if (difference > (uint32_t)INT32_MAX)
  {
    return INT32_MIN;
  }
  return -(int32_t)difference;
}

static int32_t WheelSpeedEstimator_ClampInt64(int64_t value)
{
  if (value > (int64_t)INT32_MAX)
  {
    return INT32_MAX;
  }
  if (value < (int64_t)INT32_MIN)
  {
    return INT32_MIN;
  }
  return (int32_t)value;
}

static int32_t WheelSpeedEstimator_FromWindow(int32_t delta_count,
                                             uint32_t elapsed_ms,
                                             uint16_t counts_per_revolution)
{
  int64_t numerator;
  uint64_t denominator;

  if ((delta_count == 0) || (elapsed_ms == 0U) ||
      (counts_per_revolution == 0U))
  {
    return 0;
  }

  numerator = (int64_t)delta_count * WHEEL_SPEED_RPM_MILLI_PER_COUNT_MS;
  denominator = (uint64_t)counts_per_revolution * elapsed_ms;
  return WheelSpeedEstimator_ClampInt64(
    numerator / (int64_t)denominator);
}

static int32_t WheelSpeedEstimator_FromPeriod(int8_t last_delta,
                                             uint32_t period_ms,
                                             uint16_t counts_per_revolution)
{
  int64_t numerator;
  uint64_t denominator;

  if ((last_delta == 0) || (period_ms == 0U) ||
      (counts_per_revolution == 0U))
  {
    return 0;
  }

  numerator = (last_delta > 0) ?
                WHEEL_SPEED_RPM_MILLI_PER_COUNT_MS :
                -WHEEL_SPEED_RPM_MILLI_PER_COUNT_MS;
  denominator = (uint64_t)counts_per_revolution * period_ms;
  return WheelSpeedEstimator_ClampInt64(
    numerator / (int64_t)denominator);
}

bool WheelSpeedEstimator_Init(WheelSpeedEstimator *estimator,
                              const WheelSpeedEstimatorConfig *config)
{
  if ((estimator == NULL) || (config == NULL) ||
      (config->counts_per_revolution == 0U) ||
      (config->stop_timeout_ms == 0U) ||
      (config->window_min_counts == 0U))
  {
    return false;
  }

  estimator->config = *config;
  estimator->last_count = 0;
  estimator->last_edge_count = 0U;
  estimator->last_update_ms = 0U;
  estimator->last_rpm_milli = 0;
  estimator->initialized = false;
  return true;
}

bool WheelSpeedEstimator_Update(WheelSpeedEstimator *estimator,
                                const WheelSpeedEstimatorInput *input,
                                uint32_t now_ms,
                                WheelSpeedEstimate *estimate)
{
  int32_t delta_count = 0;
  uint32_t elapsed_ms = 0U;
  uint32_t new_edges = 0U;
  bool timed_out;
  int32_t rpm_milli;

  if ((estimator == NULL) || (input == NULL) || (estimate == NULL))
  {
    return false;
  }

  estimate->total_count = input->count;
  estimate->delta_count = 0;
  estimate->rpm_milli = 0;
  estimate->elapsed_ms = 0U;
  estimate->moving = false;
  estimate->timed_out = true;

  if (!estimator->initialized)
  {
    estimator->last_count = input->count;
    estimator->last_edge_count = input->edge_count;
    estimator->last_update_ms = now_ms;
    estimator->last_rpm_milli = 0;
    estimator->initialized = true;
    return true;
  }

  elapsed_ms = now_ms - estimator->last_update_ms;
  delta_count = WheelSpeedEstimator_CountDelta(input->count,
                                               estimator->last_count);
  new_edges = input->edge_count - estimator->last_edge_count;
  if (elapsed_ms == 0U)
  {
    estimate->delta_count = delta_count;
    estimate->rpm_milli = estimator->last_rpm_milli;
    estimate->moving = estimator->last_rpm_milli != 0;
    estimate->timed_out = false;
    return true;
  }

  timed_out = (input->edge_count == 0U) ||
              ((uint32_t)(now_ms - input->last_edge_time_ms) >=
               estimator->config.stop_timeout_ms);
  if (timed_out)
  {
    rpm_milli = 0;
  }
  else if (new_edges != 0U)
  {
    uint32_t abs_delta = WheelSpeedEstimator_AbsInt32(delta_count);

    if (abs_delta >= (uint32_t)estimator->config.window_min_counts)
    {
      rpm_milli = WheelSpeedEstimator_FromWindow(
        delta_count, elapsed_ms,
        estimator->config.counts_per_revolution);
    }
    else if (input->last_edge_period_ms != 0U)
    {
      rpm_milli = WheelSpeedEstimator_FromPeriod(
        input->last_delta, input->last_edge_period_ms,
        estimator->config.counts_per_revolution);
    }
    else
    {
      rpm_milli = WheelSpeedEstimator_FromWindow(
        delta_count, elapsed_ms,
        estimator->config.counts_per_revolution);
    }
  }
  else
  {
    rpm_milli = estimator->last_rpm_milli;
  }

  estimator->last_count = input->count;
  estimator->last_edge_count = input->edge_count;
  estimator->last_update_ms = now_ms;
  estimator->last_rpm_milli = rpm_milli;

  estimate->total_count = input->count;
  estimate->delta_count = delta_count;
  estimate->elapsed_ms = elapsed_ms;
  estimate->rpm_milli = rpm_milli;
  estimate->moving = rpm_milli != 0;
  estimate->timed_out = timed_out;
  return true;
}
