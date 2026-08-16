/**
 * @file wheel_speed_estimator.c
 * @brief 编码器计数到 milli-rpm 的混合窗口/周期测速实现。
 *
 * 高速时一个控制窗口内计数足够，使用计数差提高抗抖；低速时计数稀疏，改用
 * 最近相邻边沿周期提高分辨率。counts_per_revolution 由上层根据 12 极对、
 * AB 四倍频或 MT6701 每圈刻度配置，本模块不绑定具体引脚或传感器类型。
 */
#include "wheel_speed_estimator.h"

#include <limits.h>
#include <stddef.h>

#define WHEEL_SPEED_RPM_MILLI_PER_COUNT_MS 60000000LL

/** @brief 无未定义行为地计算 int32_t 的无符号绝对值，覆盖 INT32_MIN。 */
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

/**
 * @brief 计算有符号 32 位累计计数差，并正确处理 INT32_MAX/MIN 回绕。
 */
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

/** @brief 将转速计算中间量饱和到 int32_t。 */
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

/** @brief 根据窗口计数差、窗口毫秒数和每圈计数换算 milli-rpm。 */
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

/** @brief 根据最近单个有效边沿的方向和周期换算低速 milli-rpm。 */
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

/** @brief 校验每圈计数、停车超时和窗口切换阈值，并建立未采样初态。 */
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

/**
 * @brief 根据累计计数与边沿时间估算本周期轮速。
 *
 * 首次调用只建立基准。达到 stop_timeout_ms 无新边沿时立即输出 0；本周期有
 * 新边沿且计数差达到 window_min_counts 时走窗口法，否则优先使用最近边沿周期；
 * 无新边沿但尚未超时时保持上次速度，避免低速轮速在两个边沿之间跳零。
 */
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
