/**
 * @file incremental_pid.c
 * @brief 定点增量式 PID 控制器实现。
 *
 * 增益按 INCREMENTAL_PID_GAIN_SCALE=10000 缩放。控制器保存最近两次误差和
 * 上一次输出，不保存独立积分和；适合轮速等固定周期控制，复位时可直接指定
 * 安全初始输出。
 */
#include "incremental_pid.h"

#include <limits.h>
#include <stddef.h>

/** @brief 将 64 位中间量饱和转换为 int32_t，避免窄化回绕。 */
static int32_t IncrementalPid_ClampInt64(int64_t value)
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

/** @brief 将 PID 输出限制在配置的执行器范围内。 */
static int32_t IncrementalPid_ClampOutput(const IncrementalPidConfig *config,
                                          int64_t value)
{
  if (value > (int64_t)config->output_max)
  {
    return config->output_max;
  }
  if (value < (int64_t)config->output_min)
  {
    return config->output_min;
  }
  return IncrementalPid_ClampInt64(value);
}

/**
 * @brief 保存增益和输出范围，并以零输出、零误差历史初始化控制器。
 * @return 指针有效且 output_min 不大于 output_max 时返回 true。
 */
bool IncrementalPid_Init(IncrementalPid *pid,
                         const IncrementalPidConfig *config)
{
  if ((pid == NULL) || (config == NULL) ||
      (config->output_min > config->output_max))
  {
    return false;
  }

  pid->config = *config;
  IncrementalPid_Reset(pid, 0);
  return true;
}

/**
 * @brief 清除最近两周期误差，并把当前输出设置为给定的限幅值。
 * @note 停车、反馈失效和控制模式切换时调用，避免恢复后出现历史增量突跳。
 */
void IncrementalPid_Reset(IncrementalPid *pid, int32_t output)
{
  if (pid == NULL)
  {
    return;
  }

  pid->previous_error = 0;
  pid->previous_previous_error = 0;
  pid->output = IncrementalPid_ClampOutput(&pid->config, output);
  pid->initialized = true;
}

/**
 * @brief 计算一次增量式 PID 更新。
 *
 * 使用公式：
 * `du = Kp*(e[k]-e[k-1]) + Ki*e[k] + Kd*(e[k]-2e[k-1]+e[k-2])`，
 * `u[k] = clamp(u[k-1] + du)`。乘加使用 int64_t 中间量，最后按增益比例缩放
 * 并执行输出饱和；第一次更新以 Reset 建立的两个零误差作为历史。
 *
 * @param setpoint 目标值，与 feedback 使用相同单位。
 * @param feedback 当前反馈值。
 * @param[out] output 本周期限幅后的累计输出。
 * @return 控制器已初始化且输出指针有效时返回 true。
 */
bool IncrementalPid_Update(IncrementalPid *pid,
                           int32_t setpoint,
                           int32_t feedback,
                           int32_t *output)
{
  int64_t error;
  int64_t delta;
  int64_t next_output;

  if ((pid == NULL) || (output == NULL) || !pid->initialized)
  {
    return false;
  }

  error = (int64_t)setpoint - feedback;
  /* previous_error/previous_previous_error 分别对应 e[k-1] 和 e[k-2]。 */
  delta = ((int64_t)pid->config.kp *
           (error - pid->previous_error)) +
          ((int64_t)pid->config.ki * error) +
          ((int64_t)pid->config.kd *
           (error - (2LL * pid->previous_error) +
            pid->previous_previous_error));
  delta /= INCREMENTAL_PID_GAIN_SCALE;

  /* 输出饱和发生在累加后，保证传给电机层的值始终在配置范围内。 */
  next_output = (int64_t)pid->output + delta;
  pid->output = IncrementalPid_ClampOutput(&pid->config, next_output);
  pid->previous_previous_error = pid->previous_error;
  pid->previous_error = IncrementalPid_ClampInt64(error);
  *output = pid->output;
  return true;
}
