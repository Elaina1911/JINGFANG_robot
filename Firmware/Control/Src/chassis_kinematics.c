#include "chassis_kinematics.h"

#include <stddef.h>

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

static void Chassis_ZeroSetpoint(WheelSpeedSetpoint *setpoint)
{
  if (setpoint == NULL)
  {
    return;
  }

  setpoint->rpm_milli[WHEEL_ID_LEFT] = 0;
  setpoint->rpm_milli[WHEEL_ID_RIGHT] = 0;
}

static void Chassis_ZeroTwist(ChassisTwist *twist)
{
  if (twist == NULL)
  {
    return;
  }

  twist->linear_mm_per_s = 0;
  twist->angular_mrad_per_s = 0;
}

bool ChassisKinematics_IsValid(const ChassisKinematicsConfig *config)
{
  return (config != NULL) &&
         (config->wheel_circumference_mm > 0) &&
         (config->track_width_mm > 0);
}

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
