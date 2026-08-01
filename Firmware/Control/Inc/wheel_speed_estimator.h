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
  /** 编码器当前累计位置，带符号 count；由板级快照提供。 */
  int32_t count;
  /** 最近统计窗口内的有效边沿数量，用于低速/高速测速切换。 */
  uint32_t edge_count;
  /** 最近一次四倍频状态跳变的方向增量，通常为 -1/0/+1。 */
  int8_t last_delta;
  /** 最近一次有效边沿发生的本地 tick，单位 ms。 */
  uint32_t last_edge_time_ms;
  /** 最近两次有效边沿的周期，单位 ms；0 表示尚未形成周期。 */
  uint32_t last_edge_period_ms;
} WheelSpeedEstimatorInput;

typedef struct
{
  /** 本次输入对应的累计位置，单位 count。 */
  int32_t total_count;
  /** 相对上一次 Update 的位置增量，单位 count。 */
  int32_t delta_count;
  /** 估算机械转速，带方向，单位 milli-rpm。 */
  int32_t rpm_milli;
  /** 本次测速使用的时间跨度，单位 ms。 */
  uint32_t elapsed_ms;
  /** 当前是否判断为运动状态。 */
  bool moving;
  /** 是否因无边沿超过 stop_timeout_ms 而将速度置零。 */
  bool timed_out;
} WheelSpeedEstimate;

typedef struct
{
  /** 启动时复制的每圈计数、停止超时和窗口阈值。 */
  WheelSpeedEstimatorConfig config;
  /** 上一次成功计算时的累计位置。 */
  int32_t last_count;
  /** 上一次成功计算时的边沿计数，用于判断新边沿。 */
  uint32_t last_edge_count;
  /** 上一次 Update 的时间，单位 ms。 */
  uint32_t last_update_ms;
  /** 上一次输出的 milli-rpm，用于无新样本时保持/衰减。 */
  int32_t last_rpm_milli;
  /** 初始化成功后才允许 Update。 */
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
