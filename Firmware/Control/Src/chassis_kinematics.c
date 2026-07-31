/**
 * @file chassis_kinematics.c
 * @brief 两动力轮差速底盘的速度正逆运动学。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明控制计算、限幅和安全边界。
 */
#include "chassis_kinematics.h"

#include <stddef.h>

/** @brief 对有符号整数做最近整数除法，避免负数 C 截断偏差。 */
static int32_t Chassis_RoundDiv(int64_t numerator, int32_t denominator)
{
  int64_t magnitude;
  int64_t rounded;

  if (denominator <= 0)
  {
    return 0;
  }

  magnitude = (numerator >= 0) ? numerator : -numerator;
  rounded = (magnitude + (denominator / 2)) / denominator;
  return (numerator >= 0) ? (int32_t)rounded : -(int32_t)rounded;
}

/** @brief 将双轮 rpm 目标清零，供参数错误路径保持安全输出。 */
static void Chassis_ZeroSetpoint(WheelSpeedSetpoint *setpoint)
{
  if (setpoint == NULL)
  {
    return;
  }

  setpoint->rpm_milli[WHEEL_ID_LEFT] = 0;
  setpoint->rpm_milli[WHEEL_ID_RIGHT] = 0;
}

/** @brief 将底盘线/角速度估计清零。 */
static void Chassis_ZeroTwist(ChassisTwist *twist)
{
  if (twist == NULL)
  {
    return;
  }

  twist->linear_mm_per_s = 0;
  twist->angular_mrad_per_s = 0;
}

/** @brief 检查轮周长和轮距是否为正，单位均为 mm。 */
bool ChassisKinematics_IsValid(const ChassisKinematicsConfig *config)
{
  return (config != NULL) &&
         (config->wheel_circumference_mm > 0) &&
         (config->track_width_mm > 0);
}

/**
 * @brief 将线速度 mm/s、角速度 mrad/s 转换为左右轮 milli-rpm。
 *
 * 差速模型为 `vL = v - ωL/2`、`vR = v + ωL/2`，其中 ω 使用 mrad/s，
 * 因而分母 2000 将 mrad 和两倍轮距一起换算为 mm/s。轮周长由配置给出，
 * 不在此处使用浮点 π；参数非法时先清零 setpoint。
 */
bool ChassisKinematics_TwistToWheelSetpoint(const ChassisKinematicsConfig *config,
                                            const ChassisTwist *twist,
                                            WheelSpeedSetpoint *setpoint)
{
  int32_t turn_component_mm_per_s;
  int32_t left_mm_per_s;
  int32_t right_mm_per_s;

  if ((twist == NULL) || (setpoint == NULL))
  {
    return false;
  }

  Chassis_ZeroSetpoint(setpoint);
  if (!ChassisKinematics_IsValid(config))
  {
    return false;
  }

  turn_component_mm_per_s = Chassis_RoundDiv(
      (int64_t)twist->angular_mrad_per_s * (int64_t)config->track_width_mm,
      2000);
  left_mm_per_s = twist->linear_mm_per_s - turn_component_mm_per_s;
  right_mm_per_s = twist->linear_mm_per_s + turn_component_mm_per_s;

  setpoint->rpm_milli[WHEEL_ID_LEFT] = Chassis_RoundDiv(
      (int64_t)left_mm_per_s * 60000,
      config->wheel_circumference_mm);
  setpoint->rpm_milli[WHEEL_ID_RIGHT] = Chassis_RoundDiv(
      (int64_t)right_mm_per_s * 60000,
      config->wheel_circumference_mm);
  return true;
}

/**
 * @brief 将双轮 milli-rpm 反馈逆解为底盘线速度 mm/s 和角速度 mrad/s。
 * @note 左右轮 valid_mask 不全时返回 false 并保持零 twist，避免用单轮数据假造里程计。
 */
bool ChassisKinematics_WheelFeedbackToTwist(const ChassisKinematicsConfig *config,
                                            const WheelSpeedFeedbackSnapshot *feedback,
                                            ChassisTwist *twist)
{
  int32_t left_mm_per_s;
  int32_t right_mm_per_s;
  int32_t wheel_mask;

  if ((feedback == NULL) || (twist == NULL))
  {
    return false;
  }

  Chassis_ZeroTwist(twist);
  if (!ChassisKinematics_IsValid(config))
  {
    return false;
  }

  wheel_mask = (int32_t)(feedback->valid_mask & WHEEL_ID_ALL_MASK);
  if (wheel_mask != (int32_t)WHEEL_ID_ALL_MASK)
  {
    return false;
  }

  left_mm_per_s = Chassis_RoundDiv(
      (int64_t)feedback->rpm_milli[WHEEL_ID_LEFT] *
          (int64_t)config->wheel_circumference_mm,
      60000);
  right_mm_per_s = Chassis_RoundDiv(
      (int64_t)feedback->rpm_milli[WHEEL_ID_RIGHT] *
          (int64_t)config->wheel_circumference_mm,
      60000);

  twist->linear_mm_per_s = Chassis_RoundDiv(
      (int64_t)left_mm_per_s + (int64_t)right_mm_per_s,
      2);
  twist->angular_mrad_per_s = Chassis_RoundDiv(
      (int64_t)(right_mm_per_s - left_mm_per_s) * 1000,
      config->track_width_mm);
  return true;
}
