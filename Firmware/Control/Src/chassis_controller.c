/**
 * @file chassis_controller.c
 * @brief 差速底盘速度整形、航向保持和双轮闭环控制器。
 *
 * 输入线速度单位为 mm/s、角速度为 mrad/s；IMU 航向反馈单位为 mdeg。
 * 控制器只计算左右轮目标和 PWM 占空比，不直接驱动硬件，最终安全闸门位于
 * MotorOutput/RobotState。
 */
#include "chassis_controller.h"

#include <limits.h>
#include <string.h>

/** @brief 将本周期输出清零，保证任何提前返回都留下安全的零目标。 */
static void ChassisController_ZeroOutput(ChassisControllerOutput *output)
{
  if (output == NULL)
  {
    return;
  }

  memset(output, 0, sizeof(*output));
}

/** @brief 将 32 位控制量饱和限制在闭区间 [minimum, maximum]。 */
static int32_t Chassis_ClampInt32(int32_t value,
                                  int32_t minimum,
                                  int32_t maximum)
{
  if (value < minimum)
  {
    return minimum;
  }

  if (value > maximum)
  {
    return maximum;
  }

  return value;
}

/** @brief 无溢出计算 int32_t 绝对值，INT32_MIN 映射为 2147483648。 */
static uint32_t Chassis_AbsInt32(int32_t value)
{
  return (value < 0) ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
}

/** @brief 将线速度和角速度限制在底盘机械配置允许的最大范围内。 */
static ChassisTwist ChassisController_ClampTwist(
    const ChassisController *controller,
    const ChassisTwist *requested)
{
  ChassisTwist clamped;

  clamped = *requested;
  clamped.linear_mm_per_s = Chassis_ClampInt32(
      clamped.linear_mm_per_s,
      -controller->config.max_linear_mm_per_s,
      controller->config.max_linear_mm_per_s);
  clamped.angular_mrad_per_s = Chassis_ClampInt32(
      clamped.angular_mrad_per_s,
      -controller->config.max_angular_mrad_per_s,
      controller->config.max_angular_mrad_per_s);
  return clamped;
}

/**
 * @brief 将左右轮目标按同一比例压缩到单轮机械转速上限内。
 *
 * 线速度和角速度分别限幅后，差速叠加仍可能让外侧轮超过电机额定最高转速。
 * 因此在运动学换算完成后再检查左右轮峰值；若任一路超限，两路同时按相同比例
 * 缩小，既保证任一电机不超过 max_wheel_rpm_milli，又尽量保持原来的转弯曲率。
 */
static void ChassisController_LimitWheelSetpoint(
    const ChassisController *controller,
    WheelSpeedSetpoint *setpoint)
{
  uint32_t left_abs;
  uint32_t right_abs;
  uint32_t peak_abs;
  uint32_t limit;

  if ((controller == NULL) || (setpoint == NULL) ||
      (controller->config.max_wheel_rpm_milli <= 0))
  {
    return;
  }

  left_abs = Chassis_AbsInt32(setpoint->rpm_milli[WHEEL_ID_LEFT]);
  right_abs = Chassis_AbsInt32(setpoint->rpm_milli[WHEEL_ID_RIGHT]);
  peak_abs = (left_abs > right_abs) ? left_abs : right_abs;
  limit = (uint32_t)controller->config.max_wheel_rpm_milli;

  if ((peak_abs == 0U) || (peak_abs <= limit))
  {
    return;
  }

  setpoint->rpm_milli[WHEEL_ID_LEFT] = (int32_t)(
      ((int64_t)setpoint->rpm_milli[WHEEL_ID_LEFT] * (int64_t)limit) /
      (int64_t)peak_abs);
  setpoint->rpm_milli[WHEEL_ID_RIGHT] = (int32_t)(
      ((int64_t)setpoint->rpm_milli[WHEEL_ID_RIGHT] * (int64_t)limit) /
      (int64_t)peak_abs);
}

/**
 * @brief 计算本条命令生效的加速度上限。
 * @note 命令只能收紧全局限制；传 0 或负数表示使用全局配置，不能放宽机械上限。
 */
static uint32_t ChassisController_EffectiveAccelLimit(uint32_t config_limit,
                                                      int32_t requested_limit)
{
  uint32_t effective_limit;

  effective_limit = config_limit;
  if (requested_limit > 0)
  {
    uint32_t requested = (uint32_t)requested_limit;

    if (requested < effective_limit)
    {
      effective_limit = requested;
    }
  }

  return effective_limit;
}

/**
 * @brief 按经过时间和最大变化率对单个速度分量执行斜率限制。
 * @param previous 上周期已输出速度。
 * @param target 本周期目标速度。
 * @param elapsed_ms 两次控制更新间隔，单位 ms。
 * @param max_rate_per_s 每秒最大变化量，单位与速度分量对应。
 */
static int32_t ChassisController_ApplySlew(int32_t previous,
                                           int32_t target,
                                           uint32_t elapsed_ms,
                                           uint32_t max_rate_per_s)
{
  int64_t max_step;
  int64_t delta;

  max_step = ((int64_t)max_rate_per_s * (int64_t)elapsed_ms) / 1000;
  delta = (int64_t)target - (int64_t)previous;
  if (delta > max_step)
  {
    delta = max_step;
  }
  else if (delta < -max_step)
  {
    delta = -max_step;
  }

  return previous + (int32_t)delta;
}

/**
 * @brief 同时执行速度饱和与线/角加速度斜率限制，并保存本周期输出。
 * @note 第一次收到有效命令时以零速度为历史值，避免使能瞬间跳变到全速；随后
 *       每个控制周期按配置的最大加速度推进到目标。
 */
static ChassisTwist ChassisController_LimitTwist(
    ChassisController *controller,
    const ChassisTwist *requested,
    uint32_t now_ms)
{
  ChassisTwist clamped;
  ChassisTwist limited;
  uint32_t elapsed_ms;
  uint32_t linear_limit;
  uint32_t angular_limit;

  clamped = ChassisController_ClampTwist(controller, requested);
  if (!controller->limited_twist_valid)
  {
    controller->last_limited_twist.linear_mm_per_s = 0;
    controller->last_limited_twist.angular_mrad_per_s = 0;
    controller->last_limited_twist_ms = now_ms;
    controller->limited_twist_valid = true;
  }

  elapsed_ms = (uint32_t)(now_ms - controller->last_limited_twist_ms);
  linear_limit = ChassisController_EffectiveAccelLimit(
      controller->config.max_linear_accel_mm_per_s2,
      requested->linear_accel_mm_per_s2);
  angular_limit = ChassisController_EffectiveAccelLimit(
      controller->config.max_angular_accel_mrad_per_s2,
      requested->angular_accel_mrad_per_s2);
  limited.linear_mm_per_s = ChassisController_ApplySlew(
      controller->last_limited_twist.linear_mm_per_s,
      clamped.linear_mm_per_s,
      elapsed_ms,
      linear_limit);
  limited.angular_mrad_per_s = ChassisController_ApplySlew(
      controller->last_limited_twist.angular_mrad_per_s,
      clamped.angular_mrad_per_s,
      elapsed_ms,
      angular_limit);
  /* previous 与 target 均已在机械范围内，斜率限制结果必位于两者之间。 */
  controller->last_limited_twist = limited;
  controller->last_limited_twist_ms = now_ms;
  controller->limited_twist_valid = true;
  return limited;
}

/** @brief 判断异步发布的时间戳是否仍新鲜，并把微小未来值视为 0 ms。 */
static bool ChassisController_TimestampFresh(uint32_t now_ms,
                                             uint32_t sample_time_ms,
                                             uint32_t timeout_ms)
{
  int32_t elapsed_ms = (int32_t)(now_ms - sample_time_ms);

  return (elapsed_ms <= 0) || ((uint32_t)elapsed_ms < timeout_ms);
}

/** @brief 判断 IMU 航向反馈有效且年龄小于 heading_feedback_timeout_ms。 */
static bool ChassisController_HeadingFeedbackFresh(
    const ChassisController *controller,
    const ChassisHeadingFeedback *heading_feedback,
    uint32_t now_ms)
{
  if ((controller == NULL) || (heading_feedback == NULL) ||
      !heading_feedback->valid ||
      (controller->config.heading_feedback_timeout_ms == 0U))
  {
    return false;
  }

  return ChassisController_TimestampFresh(
      now_ms, heading_feedback->sample_time_ms,
      controller->config.heading_feedback_timeout_ms);
}

/**
 * @brief 判断当前命令是否满足航向保持的启用条件。
 *
 * 必须显式设置 HOLD_YAW，前进或倒车速度绝对值需超过阈值，同时驾驶员给出的
 * 角速度需落在死区内；主动转向时不与上位机争夺角速度控制权。
 */
static bool ChassisController_ShouldHoldHeading(
    const ChassisController *controller,
    const ChassisCommand *command)
{
  if ((controller == NULL) || (command == NULL) ||
      !controller->config.heading_hold_enabled)
  {
    return false;
  }

  if ((command->twist.flags & CHASSIS_COMMAND_FLAG_HOLD_YAW) == 0U)
  {
    return false;
  }

  if (Chassis_AbsInt32(command->twist.linear_mm_per_s) <=
      (uint32_t)controller->config.heading_hold_linear_threshold_mm_per_s)
  {
    return false;
  }

  if (Chassis_AbsInt32(command->twist.angular_mrad_per_s) >
      (uint32_t)controller->config.heading_hold_angular_deadband_mrad_per_s)
  {
    return false;
  }

  return true;
}

/**
 * @brief 使用 IMU yaw 和增量 PID 给目标角速度叠加航向修正。
 *
 * 首次进入保持时锁存当前 yaw 为目标。退出条件、IMU 超时或 PID 失败都会清除
 * 目标并复位误差历史，避免下次重新进入时继承旧积分/微分状态。
 */
static ChassisTwist ChassisController_ApplyHeadingHold(
    ChassisController *controller,
    const ChassisCommand *command,
    const ChassisHeadingFeedback *heading_feedback,
    uint32_t now_ms,
    ChassisControllerOutput *output)
{
  ChassisTwist corrected_twist;
  int32_t correction;

  corrected_twist = command->twist;
  output->heading_correction_mrad_per_s = 0;
  output->heading_hold_active = false;

  if (!ChassisController_ShouldHoldHeading(controller, command) ||
      !ChassisController_HeadingFeedbackFresh(controller, heading_feedback,
                                              now_ms))
  {
    controller->heading_target_valid = false;
    controller->heading_hold_active = false;
    IncrementalPid_Reset(&controller->heading_pid, 0);
    return corrected_twist;
  }

  if (!controller->heading_hold_active || !controller->heading_target_valid)
  {
    /* 进入保持的瞬间以当前航向为目标，不制造角速度阶跃。 */
    controller->heading_target_yaw_mdeg = heading_feedback->yaw_mdeg;
    controller->heading_target_valid = true;
    IncrementalPid_Reset(&controller->heading_pid, 0);
  }
  else if ((command->twist.flags & CHASSIS_COMMAND_FLAG_RESET_INTEGRATOR) != 0U)
  {
    IncrementalPid_Reset(&controller->heading_pid, 0);
  }

  correction = 0;
  if (!IncrementalPid_Update(&controller->heading_pid,
                             controller->heading_target_yaw_mdeg,
                             heading_feedback->yaw_mdeg,
                             &correction))
  {
    controller->heading_target_valid = false;
    controller->heading_hold_active = false;
    IncrementalPid_Reset(&controller->heading_pid, 0);
    return corrected_twist;
  }

  controller->heading_hold_active = true;
  output->heading_correction_mrad_per_s = correction;
  output->heading_hold_active = true;
  corrected_twist.angular_mrad_per_s += correction;
  return corrected_twist;
}

/**
 * @brief 将 SOFT_STOP 一次性请求转换为零线速度和零角速度目标。
 * @note 这里只改目标，随后仍经过 slew limiter，因此车辆按加速度限制柔性减速。
 */
static ChassisTwist ChassisController_ApplySoftStop(
    const ChassisCommand *command,
    ChassisTwist twist)
{
  if ((command != NULL) &&
      ((command->twist.flags & CHASSIS_COMMAND_FLAG_SOFT_STOP) != 0U))
  {
    twist.linear_mm_per_s = 0;
    twist.angular_mrad_per_s = 0;
  }

  return twist;
}

/**
 * @brief 判断命令已使能且未超过全局超时与命令 TTL 中较小者。
 * @note ttl_ms 为 0 表示不额外收紧全局通信超时。
 */
static bool ChassisController_CommandFresh(const ChassisController *controller,
                                           const ChassisCommand *command,
                                           uint32_t now_ms)
{
  uint32_t timeout_ms;

  if ((controller == NULL) || (command == NULL))
  {
    return false;
  }

  if (!command->enabled)
  {
    return false;
  }

  timeout_ms = controller->config.command_timeout_ms;
  if ((command->twist.ttl_ms != 0U) &&
      (command->twist.ttl_ms < timeout_ms))
  {
    timeout_ms = command->twist.ttl_ms;
  }

  return ChassisController_TimestampFresh(now_ms, command->sample_time_ms,
                                          timeout_ms);
}

/**
 * @brief 校验机械/控制参数并初始化运动学、双轮 PID 和航向 PID 状态。
 * @return 全部子控制器成功初始化时返回 true。
 */
bool ChassisController_Init(ChassisController *controller,
                            const ChassisControllerConfig *config)
{
  if ((controller == NULL) || (config == NULL) ||
      !ChassisKinematics_IsValid(&config->kinematics) ||
      (config->command_timeout_ms == 0U) ||
      (config->max_linear_mm_per_s <= 0) ||
      (config->max_angular_mrad_per_s <= 0) ||
      (config->max_wheel_rpm_milli <= 0) ||
      (config->max_linear_accel_mm_per_s2 == 0U) ||
      (config->max_angular_accel_mrad_per_s2 == 0U) ||
      (config->heading_feedback_timeout_ms == 0U) ||
      (config->heading_hold_linear_threshold_mm_per_s < 0) ||
      (config->heading_hold_angular_deadband_mrad_per_s < 0))
  {
    return false;
  }

  controller->config = *config;
  if (!WheelSpeedController_Init(&controller->wheel_controller,
                                &config->wheel_controller))
  {
    return false;
  }

  if (!IncrementalPid_Init(&controller->heading_pid, &config->heading_pid))
  {
    return false;
  }

  controller->last_limited_twist.linear_mm_per_s = 0;
  controller->last_limited_twist.angular_mrad_per_s = 0;
  controller->last_limited_twist_ms = 0U;
  controller->limited_twist_valid = false;
  controller->heading_target_yaw_mdeg = 0;
  controller->heading_target_valid = false;
  controller->heading_hold_active = false;
  controller->initialized = true;
  return true;
}

/**
 * @brief 清除轮速 PID、航向 PID、斜率限制历史和航向锁存目标。
 * @note 命令超时、反馈失效或运动学计算失败均调用本函数，禁止保留旧输出。
 */
void ChassisController_Reset(ChassisController *controller)
{
  if (controller == NULL)
  {
    return;
  }

  WheelSpeedController_Reset(&controller->wheel_controller);
  IncrementalPid_Reset(&controller->heading_pid, 0);
  controller->last_limited_twist.linear_mm_per_s = 0;
  controller->last_limited_twist.angular_mrad_per_s = 0;
  controller->last_limited_twist_ms = 0U;
  controller->limited_twist_valid = false;
  controller->heading_target_yaw_mdeg = 0;
  controller->heading_target_valid = false;
  controller->heading_hold_active = false;
}

/**
 * @brief 完成一次底盘控制周期并生成左右轮闭环输出。
 *
 * 顺序为：命令 TTL/使能校验 -> IMU 航向保持 -> SOFT_STOP 置零目标 -> 速度与
 * 加速度限制 -> 差速运动学 -> 双轮增量 PID。任一步失败都会清零输出并复位
 * 控制器，调用者必须把 false 视为禁止沿用上一周期 PWM。
 *
 * @return 命令与轮速反馈均有效、完整计算成功时返回 true。
 */
bool ChassisController_Update(ChassisController *controller,
                              const ChassisCommand *command,
                              const WheelSpeedFeedbackSnapshot *feedback,
                              const ChassisHeadingFeedback *heading_feedback,
                              uint32_t now_ms,
                              ChassisControllerOutput *output)
{
  WheelSpeedSetpoint wheel_setpoint;
  ChassisTwist corrected_twist;

  /* output 由调用者持有；只要地址有效，任何失败都不得遗留上一周期结果。 */
  ChassisController_ZeroOutput(output);
  if ((controller == NULL) || (command == NULL) || (feedback == NULL) ||
      (output == NULL) || !controller->initialized)
  {
    return false;
  }

  output->command = *command;
  /* 普通命令超时属于立即失效，不走 SOFT_STOP 的缓降语义。 */
  if (!ChassisController_CommandFresh(controller, command, now_ms))
  {
    ChassisController_Reset(controller);
    return false;
  }

  corrected_twist = ChassisController_ApplyHeadingHold(controller, command,
                                                       heading_feedback,
                                                       now_ms, output);
  corrected_twist = ChassisController_ApplySoftStop(command, corrected_twist);
  output->limited_twist = ChassisController_LimitTwist(controller,
                                                       &corrected_twist,
                                                       now_ms);
  if (!ChassisKinematics_TwistToWheelSetpoint(&controller->config.kinematics,
                                              &output->limited_twist,
                                              &wheel_setpoint))
  {
    ChassisController_Reset(controller);
    return false;
  }

  /*
   * 底盘线/角速度各自合法，不代表差速叠加后的单轮目标仍低于电机上限。
   * 在进入轮速 PID 前做最后一道 160 rpm 机械限幅。
   */
  ChassisController_LimitWheelSetpoint(controller, &wheel_setpoint);

  output->command_valid = true;
  output->wheel_setpoint = wheel_setpoint;
  if (!WheelSpeedController_Update(&controller->wheel_controller,
                                   &wheel_setpoint, feedback, now_ms,
                                   &output->wheel_output))
  {
    output->feedback_valid = false;
    ChassisController_Reset(controller);
    return false;
  }

  output->feedback_valid = output->wheel_output.feedback_valid;
  return true;
}
