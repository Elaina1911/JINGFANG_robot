#include "chassis_kinematics.h"

#include <assert.h>
#include <stdio.h>

static ChassisKinematicsConfig NewConfig(void)
{
  ChassisKinematicsConfig config = {
    .wheel_circumference_mm = 250,
    .track_width_mm = 200
  };

  return config;
}

static void Test_StraightMotion(void)
{
  ChassisKinematicsConfig config = NewConfig();
  ChassisTwist twist = {
    .linear_mm_per_s = 250,
    .angular_mrad_per_s = 0
  };
  WheelSpeedSetpoint setpoint;
  ChassisTwist recovered;
  WheelSpeedFeedbackSnapshot feedback = {
    .valid_mask = WHEEL_ID_ALL_MASK,
    .rpm_milli = { 60000, 60000 }
  };

  assert(ChassisKinematics_TwistToWheelSetpoint(&config, &twist, &setpoint));
  assert(setpoint.rpm_milli[WHEEL_ID_LEFT] == 60000);
  assert(setpoint.rpm_milli[WHEEL_ID_RIGHT] == 60000);
  assert(ChassisKinematics_WheelFeedbackToTwist(&config, &feedback,
                                                &recovered));
  assert(recovered.linear_mm_per_s == 250);
  assert(recovered.angular_mrad_per_s == 0);
}

static void Test_TurnInPlace(void)
{
  ChassisKinematicsConfig config = NewConfig();
  ChassisTwist twist = {
    .linear_mm_per_s = 0,
    .angular_mrad_per_s = 1000
  };
  WheelSpeedSetpoint setpoint;
  ChassisTwist recovered;
  WheelSpeedFeedbackSnapshot feedback = {
    .valid_mask = WHEEL_ID_ALL_MASK,
    .rpm_milli = { -24000, 24000 }
  };

  assert(ChassisKinematics_TwistToWheelSetpoint(&config, &twist, &setpoint));
  assert(setpoint.rpm_milli[WHEEL_ID_LEFT] == -24000);
  assert(setpoint.rpm_milli[WHEEL_ID_RIGHT] == 24000);
  assert(ChassisKinematics_WheelFeedbackToTwist(&config, &feedback,
                                                &recovered));
  assert(recovered.linear_mm_per_s == 0);
  assert(recovered.angular_mrad_per_s == 1000);
}

static void Test_ReverseTurn(void)
{
  ChassisKinematicsConfig config = NewConfig();
  ChassisTwist twist = {
    .linear_mm_per_s = 0,
    .angular_mrad_per_s = -1000
  };
  WheelSpeedSetpoint setpoint;

  assert(ChassisKinematics_TwistToWheelSetpoint(&config, &twist, &setpoint));
  assert(setpoint.rpm_milli[WHEEL_ID_LEFT] == 24000);
  assert(setpoint.rpm_milli[WHEEL_ID_RIGHT] == -24000);
}

static void Test_InvalidConfig(void)
{
  ChassisKinematicsConfig config = {
    .wheel_circumference_mm = 0,
    .track_width_mm = 200
  };
  ChassisTwist twist = {
    .linear_mm_per_s = 100,
    .angular_mrad_per_s = 0
  };
  WheelSpeedSetpoint setpoint;

  assert(!ChassisKinematics_IsValid(&config));
  assert(!ChassisKinematics_TwistToWheelSetpoint(&config, &twist, &setpoint));
  assert(!ChassisKinematics_WheelFeedbackToTwist(&config, NULL, NULL));
}

int main(void)
{
  Test_StraightMotion();
  Test_TurnInPlace();
  Test_ReverseTurn();
  Test_InvalidConfig();
  puts("chassis_kinematics_test: ok");
  return 0;
}

