/**
 * @file chassis_controller_test.c
 * @brief JINGFANG 巡检机器人 chassis_controller_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "chassis_controller.h"

#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

/** @brief 构造使用确定性 PID 和底盘限幅参数的控制器测试夹具。 */
static ChassisController NewController(void)
{
  ChassisController controller;
  ChassisControllerConfig config = {
    .kinematics = {
      .wheel_circumference_mm = 250,
      .track_width_mm = 200
    },
    .wheel_controller = {
      .pid = {
        {
          .kp = 1000,
          .ki = 0,
          .kd = 0,
          .output_min = -10000,
          .output_max = 10000
        },
        {
          .kp = 1000,
          .ki = 0,
          .kd = 0,
          .output_min = -10000,
          .output_max = 10000
        }
      },
      .feedback_timeout_ms = 100U
    },
    .command_timeout_ms = 100U,
    .max_linear_mm_per_s = 250,
    .max_angular_mrad_per_s = 1000,
    .max_wheel_rpm_milli = 160000,
    .max_linear_accel_mm_per_s2 = 25000U,
    .max_angular_accel_mrad_per_s2 = 50000U,
    .heading_hold_enabled = true,
    .heading_feedback_timeout_ms = 100U,
    .heading_hold_linear_threshold_mm_per_s = 50,
    .heading_hold_angular_deadband_mrad_per_s = 100,
    .heading_pid = {
      .kp = 1000,
      .ki = 0,
      .kd = 0,
      .output_min = -500,
      .output_max = 500
    }
  };

  assert(ChassisController_Init(&controller, &config));
  return controller;
}

/** @brief 构造左右轮反馈均有效的测试快照。 */
static WheelSpeedFeedbackSnapshot NewFeedback(uint32_t sample_time_ms)
{
  WheelSpeedFeedbackSnapshot feedback = {
    .sequence = 1U,
    .sample_time_ms = sample_time_ms,
    .valid_mask = WHEEL_ID_ALL_MASK,
    .source = {
      WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL,
      WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL
    },
    .rpm_milli = { 0, 0 },
    .position_count = { 0, 0 }
  };

  return feedback;
}

/** @brief 构造控制器测试使用的使能/速度命令。 */
static ChassisCommand NewCommand(uint32_t sample_time_ms,
                                 bool enabled,
                                 int32_t linear_mm_per_s,
                                 int32_t angular_mrad_per_s)
{
  ChassisCommand command = {
    .sample_time_ms = sample_time_ms,
    .enabled = enabled,
    .twist = {
      .linear_mm_per_s = linear_mm_per_s,
      .angular_mrad_per_s = angular_mrad_per_s
    }
  };

  return command;
}

/** @brief 验证有效命令和新鲜轮速反馈能够产生受限的双轮目标。 */
static void Test_ValidMotion(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, true, 1000, 2000);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(20U);
  ChassisControllerOutput output;

  assert(ChassisController_Update(&controller, &command, &feedback, NULL,
                                  25U, &output));
  assert(output.command_valid);
  assert(output.feedback_valid);
  assert(!output.heading_hold_active);
  assert(output.heading_correction_mrad_per_s == 0);
  assert(output.limited_twist.linear_mm_per_s == 0);
  assert(output.limited_twist.angular_mrad_per_s == 0);

  assert(ChassisController_Update(&controller, &command, &feedback, NULL,
                                  35U, &output));
  assert(output.limited_twist.linear_mm_per_s == 250);
  assert(output.limited_twist.angular_mrad_per_s == 500);
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_LEFT] == 48000);
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_RIGHT] == 72000);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 4800);
  assert(output.wheel_output.duty[WHEEL_ID_RIGHT] == 7200);
}

/** @brief 验证差速叠加超限时左右轮按比例压缩，任一路都不超过机械转速上限。 */
static void Test_WheelSpeedLimit(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, true, 1000, 2000);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(20U);
  ChassisControllerOutput output;

  /* 将夹具单轮上限临时收紧到 60 rpm，便于构造 48/72 rpm 的超限场景。 */
  controller.config.max_wheel_rpm_milli = 60000;

  assert(ChassisController_Update(&controller, &command, &feedback, NULL,
                                  25U, &output));
  assert(ChassisController_Update(&controller, &command, &feedback, NULL,
                                  35U, &output));

  /*
   * 原始运动学目标为 48/72 rpm。右轮超过 60 rpm 后，两路按 60/72 同比例
   * 缩放为 40/60 rpm，既守住单轮上限又保持左右轮速度比例。
   */
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_LEFT] == 40000);
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_RIGHT] == 60000);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 4000);
  assert(output.wheel_output.duty[WHEEL_ID_RIGHT] == 6000);
}

/** @brief 验证线速度和角速度均遵守每周期斜率限制。 */
static void Test_SlewLimit(void)
{
  ChassisController controller = NewController();
  ChassisCommand first = NewCommand(20U, true, 1000, 2000);
  ChassisCommand second = NewCommand(35U, true, 0, 0);
  WheelSpeedFeedbackSnapshot first_feedback = NewFeedback(20U);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(35U);
  ChassisControllerOutput output;

  assert(ChassisController_Update(&controller, &first, &first_feedback, NULL,
                                  25U, &output));
  assert(ChassisController_Update(&controller, &first, &first_feedback, NULL,
                                  35U, &output));
  assert(output.limited_twist.linear_mm_per_s == 250);
  assert(output.limited_twist.angular_mrad_per_s == 500);
  assert(ChassisController_Update(&controller, &second, &feedback, NULL,
                                  45U, &output));
  assert(output.command_valid);
  assert(output.feedback_valid);
  assert(output.limited_twist.linear_mm_per_s == 0);
  assert(output.limited_twist.angular_mrad_per_s == 0);
}

/** @brief 验证软停先将目标归零，再经过加速度限制平滑减速。 */
static void Test_SoftStop(void)
{
  ChassisController controller = NewController();
  ChassisCommand first = NewCommand(20U, true, 1000, 500);
  ChassisCommand stop = NewCommand(35U, true, 1000, 500);
  WheelSpeedFeedbackSnapshot first_feedback = NewFeedback(20U);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(35U);
  ChassisControllerOutput output;

  stop.twist.flags = CHASSIS_COMMAND_FLAG_SOFT_STOP;

  assert(ChassisController_Update(&controller, &first, &first_feedback, NULL,
                                  25U, &output));
  assert(ChassisController_Update(&controller, &first, &first_feedback, NULL,
                                  35U, &output));
  assert(ChassisController_Update(&controller, &stop, &feedback, NULL,
                                  37U, &output));
  assert(output.command_valid);
  assert(output.feedback_valid);
  assert(output.limited_twist.linear_mm_per_s == 200);
  assert(output.limited_twist.angular_mrad_per_s == 400);
}

/** @brief 验证显式 HOLD_YAW 且 IMU 新鲜时航向 PID 参与控制。 */
static void Test_HeadingHold(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, true, 200, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(20U);
  ChassisHeadingFeedback heading0 = {
    .sample_time_ms = 20U,
    .valid = true,
    .yaw_mdeg = 0,
  };
  ChassisHeadingFeedback heading1 = {
    .sample_time_ms = 35U,
    .valid = true,
    .yaw_mdeg = 1000,
  };
  ChassisControllerOutput output;

  command.twist.flags = CHASSIS_COMMAND_FLAG_HOLD_YAW;

  assert(ChassisController_Update(&controller, &command, &feedback,
                                  &heading0, 25U, &output));
  assert(output.command_valid);
  assert(output.feedback_valid);
  assert(output.heading_hold_active);
  assert(output.heading_correction_mrad_per_s == 0);

  assert(ChassisController_Update(&controller, &command, &feedback,
                                  &heading1, 35U, &output));
  assert(output.command_valid);
  assert(output.feedback_valid);
  assert(output.heading_hold_active);
  assert(output.heading_correction_mrad_per_s == -100);
  assert(output.limited_twist.angular_mrad_per_s == -100);
}

/** @brief 验证倒车时航向保持仍按线速度绝对值判断。 */
static void Test_HeadingHoldReverse(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, true, -200, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(20U);
  ChassisHeadingFeedback heading0 = {
    .sample_time_ms = 20U,
    .valid = true,
    .yaw_mdeg = 0,
  };
  ChassisHeadingFeedback heading1 = {
    .sample_time_ms = 35U,
    .valid = true,
    .yaw_mdeg = 1000,
  };
  ChassisControllerOutput output;

  command.twist.flags = CHASSIS_COMMAND_FLAG_HOLD_YAW;

  assert(ChassisController_Update(&controller, &command, &feedback,
                                  &heading0, 25U, &output));
  assert(output.command_valid);
  assert(output.heading_hold_active);
  assert(output.heading_correction_mrad_per_s == 0);

  assert(ChassisController_Update(&controller, &command, &feedback,
                                  &heading1, 35U, &output));
  assert(output.command_valid);
  assert(output.heading_hold_active);
  assert(output.heading_correction_mrad_per_s == -100);
  assert(output.limited_twist.angular_mrad_per_s == -100);
}

/** @brief 验证命令超时会清除历史速度并输出安全零目标。 */
static void Test_StaleCommand(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(0U, true, 250, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(10U);
  ChassisControllerOutput output;

  assert(!ChassisController_Update(&controller, &command, &feedback, NULL,
                                   101U, &output));
  assert(!output.command_valid);
  assert(!output.feedback_valid);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 0);
  assert(output.wheel_output.duty[WHEEL_ID_RIGHT] == 0);
}

/** @brief 验证异步邮箱略新的命令时间戳不会造成一个控制周期误停机。 */
static void Test_SlightlyFutureCommandTimestamp(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(102U, true, 250, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(100U);
  ChassisControllerOutput output;

  assert(ChassisController_Update(&controller, &command, &feedback, NULL,
                                  100U, &output));
  assert(output.command_valid);
  assert(output.feedback_valid);
}

/** @brief 验证轮速反馈过期时闭环输出被拒绝并复位 PID。 */
static void Test_StaleFeedback(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, true, 250, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(0U);
  ChassisControllerOutput output;

  assert(!ChassisController_Update(&controller, &command, &feedback, NULL,
                                   101U, &output));
  assert(output.command_valid);
  assert(!output.feedback_valid);
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_LEFT] == 0);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 0);
  assert(output.wheel_output.duty[WHEEL_ID_RIGHT] == 0);
}

/** @brief 验证 disabled 命令不会驱动轮速控制器。 */
static void Test_DisabledCommand(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, false, 250, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(20U);
  ChassisControllerOutput output;

  assert(!ChassisController_Update(&controller, &command, &feedback, NULL,
                                   25U, &output));
  assert(!output.command_valid);
  assert(!output.feedback_valid);
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_LEFT] == 0);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 0);
}

/** @brief 验证输入指针无效时仍会清除调用者提供的旧输出。 */
static void Test_InvalidInputClearsOutput(void)
{
  ChassisController controller = NewController();
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(20U);
  ChassisControllerOutput output;

  (void)memset(&output, 0xA5, sizeof(output));
  assert(!ChassisController_Update(&controller, NULL, &feedback, NULL,
                                   25U, &output));
  assert(!output.command_valid);
  assert(!output.feedback_valid);
  assert(output.heading_correction_mrad_per_s == 0);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 0);
  assert(output.wheel_output.duty[WHEEL_ID_RIGHT] == 0);
}

/** @brief 验证 INT32_MIN 的绝对值判断不会溢出并误启用/禁用航向保持。 */
static void Test_Int32MinHeadingThresholds(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, true, INT32_MIN, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(20U);
  ChassisHeadingFeedback heading = {
    .sample_time_ms = 20U,
    .valid = true,
    .yaw_mdeg = 0
  };
  ChassisControllerOutput output;

  command.twist.flags = CHASSIS_COMMAND_FLAG_HOLD_YAW;
  assert(ChassisController_Update(&controller, &command, &feedback,
                                  &heading, 25U, &output));
  assert(output.heading_hold_active);

  ChassisController_Reset(&controller);
  command.twist.linear_mm_per_s = 200;
  command.twist.angular_mrad_per_s = INT32_MIN;
  assert(ChassisController_Update(&controller, &command, &feedback,
                                  &heading, 25U, &output));
  assert(!output.heading_hold_active);
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_ValidMotion();
  Test_WheelSpeedLimit();
  Test_SlewLimit();
  Test_SoftStop();
  Test_HeadingHold();
  Test_HeadingHoldReverse();
  Test_StaleCommand();
  Test_SlightlyFutureCommandTimestamp();
  Test_StaleFeedback();
  Test_DisabledCommand();
  Test_InvalidInputClearsOutput();
  Test_Int32MinHeadingThresholds();
  puts("chassis_controller_test: ok");
  return 0;
}
