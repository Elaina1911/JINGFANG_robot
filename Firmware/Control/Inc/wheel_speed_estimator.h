#ifndef WHEEL_SPEED_ESTIMATOR_H
#define WHEEL_SPEED_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint16_t counts_per_revolution;
  uint32_t stop_timeout_ms;
  uint8_t window_min_counts;
} WheelSpeedEstimatorConfig;

typedef struct
{
  int32_t count;
  uint32_t edge_count;
  int8_t last_delta;
  uint32_t last_edge_time_ms;
  uint32_t last_edge_period_ms;
} WheelSpeedEstimatorInput;

typedef struct
{
  int32_t total_count;
  int32_t delta_count;
  int32_t rpm_milli;
  uint32_t elapsed_ms;
  bool moving;
  bool timed_out;
} WheelSpeedEstimate;

typedef struct
{
  WheelSpeedEstimatorConfig config;
  int32_t last_count;
  uint32_t last_edge_count;
  uint32_t last_update_ms;
  int32_t last_rpm_milli;
  bool initialized;
} WheelSpeedEstimator;

bool WheelSpeedEstimator_Init(WheelSpeedEstimator *estimator,
                              const WheelSpeedEstimatorConfig *config);
bool WheelSpeedEstimator_Update(WheelSpeedEstimator *estimator,
                                const WheelSpeedEstimatorInput *input,
                                uint32_t now_ms,
                                WheelSpeedEstimate *estimate);

#ifdef __cplusplus
}
#endif

#endif /* WHEEL_SPEED_ESTIMATOR_H */
