/**
 * @file chassis_kinematics_test.c
 * @brief JINGFANG 巡检机器人 chassis_kinematics_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "chassis_kinematics.h"

#include <assert.h>
#include <stdio.h>

/** @brief 构造运动学测试使用的轮周长和轮距配置。 */
static ChassisKinematicsConfig NewConfig(void)
{
  ChassisKinematicsConfig config = {
    .wheel_circumference_mm = 250,
    .track_width_mm = 200
  };

  return config;
}

/** @brief 验证相同线速度映射为左右相同轮速。 */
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

/** @brief 验证原地旋转映射为大小相等、方向相反的轮速。 */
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

/** @brief 验证倒车转向的正逆运动学符号保持一致。 */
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

/** @brief 验证非法运动学、PID 或测速配置被拒绝。 */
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

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_StraightMotion();
  Test_TurnInPlace();
  Test_ReverseTurn();
  Test_InvalidConfig();
  puts("chassis_kinematics_test: ok");
  return 0;
}
