/**
 * @file wheel_speed_controller.c
 * @brief 左右轮独立增量 PID 速度闭环实现。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明控制计算、限幅和安全边界。
 */
#include "wheel_speed_controller.h"

#include <limits.h>
#include <stddef.h>

/** @brief 校验反馈超时和两路 PID 输出是否可安全窄化为 int16_t 占空比。 */
static bool WheelSpeedController_ConfigValid(
  const WheelSpeedControllerConfig *config)
{
  if ((config == NULL) || (config->feedback_timeout_ms == 0U))
  {
    return false;
  }

  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    const IncrementalPidConfig *pid = &config->pid[index];

    if ((pid->output_min < (int32_t)INT16_MIN) ||
        (pid->output_min > (int32_t)INT16_MAX) ||
        (pid->output_max < (int32_t)INT16_MIN) ||
        (pid->output_max > (int32_t)INT16_MAX))
    {
      return false;
    }

    if ((config->start_duty < 0) ||
        (config->start_duty > pid->output_max) ||
        (-config->start_duty < pid->output_min))
    {
      return false;
    }
  }

  return true;
}

/** @brief 清零双轮占空比并把反馈状态标记为无效。 */
static void WheelSpeedController_ZeroOutput(WheelSpeedControllerOutput *output)
{
  if (output == NULL)
  {
    return;
  }

  output->feedback_valid = false;
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    output->duty[index] = 0;
    output->measured_rpm_milli[index] = 0;
    output->source[index] = WHEEL_SPEED_FEEDBACK_SOURCE_NONE;
  }
}

/** @brief 初始化左右轮两个相互独立的增量 PID。 */
bool WheelSpeedController_Init(WheelSpeedController *controller,
                               const WheelSpeedControllerConfig *config)
{
  IncrementalPid initialized_pid[WHEEL_ID_COUNT];

  if ((controller == NULL) || !WheelSpeedController_ConfigValid(config))
  {
    return false;
  }

  /* 先在局部对象中完成两个 PID 校验，避免第二路失败留下半初始化控制器。 */
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    if (!IncrementalPid_Init(&initialized_pid[index],
                             &config->pid[index]))
    {
      return false;
    }
  }

  controller->config = *config;
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    controller->pid[index] = initialized_pid[index];
    controller->target_direction[index] = 0;
  }
  controller->initialized = true;
  return true;
}

/** @brief 将两路 PID 输出和误差历史复位为零。 */
void WheelSpeedController_Reset(WheelSpeedController *controller)
{
  if (controller == NULL)
  {
    return;
  }

  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    IncrementalPid_Reset(&controller->pid[index], 0);
    controller->target_direction[index] = 0;
  }
}

/**
 * @brief 用统一编码器反馈计算左右轮有符号 PWM 占空比。
 *
 * setpoint 与 feedback 均使用 milli-rpm。只有左右轮 valid_mask 全部有效且快照
 * 未超过 feedback_timeout_ms 才更新 PID；任一路失败会同时复位两路并返回零
 * 输出，避免单轮继续驱动导致车辆突然偏转。
 */
bool WheelSpeedController_Update(WheelSpeedController *controller,
                                 const WheelSpeedSetpoint *setpoint,
                                 const WheelSpeedFeedbackSnapshot *feedback,
                                 uint32_t now_ms,
                                 WheelSpeedControllerOutput *output)
{
  /* 输出对象有效时先清零，保证空输入/未初始化等所有失败路径都是安全零值。 */
  WheelSpeedController_ZeroOutput(output);
  if ((controller == NULL) || (setpoint == NULL) ||
      (feedback == NULL) || (output == NULL) ||
      !controller->initialized)
  {
    return false;
  }

  if (((feedback->valid_mask & WHEEL_ID_ALL_MASK) != WHEEL_ID_ALL_MASK) ||
      ((uint32_t)(now_ms - feedback->sample_time_ms) >=
       controller->config.feedback_timeout_ms))
  {
    WheelSpeedController_Reset(controller);
    return false;
  }

  output->feedback_valid = true;
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    int32_t duty;
    int8_t direction;

    if (setpoint->rpm_milli[index] > 0)
    {
      direction = 1;
    }
    else if (setpoint->rpm_milli[index] < 0)
    {
      direction = -1;
    }
    else
    {
      direction = 0;
    }

    /* 零速必须主动清除累计输出，防止 PI 残留造成停车后缓慢爬行。 */
    if (direction == 0)
    {
      IncrementalPid_Reset(&controller->pid[index], 0);
      controller->target_direction[index] = 0;
      output->duty[index] = 0;
      output->measured_rpm_milli[index] = feedback->rpm_milli[index];
      output->source[index] = feedback->source[index];
      continue;
    }

    /* 从停止起步或目标换向时注入实测可启动占空比，再由增量 PI 闭环修正。 */
    if (direction != controller->target_direction[index])
    {
      IncrementalPid_Reset(&controller->pid[index],
                           direction * controller->config.start_duty);
      controller->target_direction[index] = direction;
    }

    if (!IncrementalPid_Update(&controller->pid[index],
                               setpoint->rpm_milli[index],
                               feedback->rpm_milli[index],
                               &duty))
    {
      WheelSpeedController_Reset(controller);
      WheelSpeedController_ZeroOutput(output);
      return false;
    }

    output->duty[index] = (int16_t)duty;
    output->measured_rpm_milli[index] = feedback->rpm_milli[index];
    output->source[index] = feedback->source[index];
  }

  return true;
}
