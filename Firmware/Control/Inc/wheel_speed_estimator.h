/**
 * @file wheel_speed_estimator.h
 * @brief 编码器累计计数/边沿时间到 milli-rpm 的测速接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef WHEEL_SPEED_ESTIMATOR_H
#define WHEEL_SPEED_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /** 每机械圈计数，AB 霍尔通常为极对数×4，单位 count/rev。 */
  uint16_t counts_per_revolution;
  /** 无新边沿后判定停止的超时，单位 ms。 */
  uint32_t stop_timeout_ms;
  /** 窗口测速与周期测速的最小计数差阈值。 */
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
/**
 * @brief 根据计数差和边沿周期估算 milli-rpm，覆盖高速窗口、低速周期和回绕。
 */
bool WheelSpeedEstimator_Update(WheelSpeedEstimator *estimator,
                                const WheelSpeedEstimatorInput *input,
                                uint32_t now_ms,
                                WheelSpeedEstimate *estimate);

#ifdef __cplusplus
}
#endif

#endif /* WHEEL_SPEED_ESTIMATOR_H */
