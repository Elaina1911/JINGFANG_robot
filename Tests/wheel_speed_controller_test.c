/**
 * @file wheel_speed_controller_test.c
 * @brief JINGFANG 巡检机器人 wheel_speed_controller_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "wheel_speed_controller.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/** @brief 构造使用确定性 PID 和底盘限幅参数的控制器测试夹具。 */
static WheelSpeedController NewController(void)
{
  WheelSpeedController controller;
  WheelSpeedControllerConfig config = {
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
  };

  assert(WheelSpeedController_Init(&controller, &config));
  return controller;
}

/** @brief 验证 PID 上下限顺序由 PID 子模块拒绝，父层不会留下半初始化状态。 */
static void Test_InvalidPidRangeIsTransactional(void)
{
  WheelSpeedController controller = {0};
  WheelSpeedControllerConfig config = {
    .pid = {
      {.output_min = -1000, .output_max = 1000},
      {.output_min = 1000, .output_max = -1000}
    },
    .feedback_timeout_ms = 100U
  };

  assert(!WheelSpeedController_Init(&controller, &config));
  assert(!controller.initialized);
}

/** @brief 构造指定来源且左右轮均有效的速度反馈快照。 */
static WheelSpeedFeedbackSnapshot NewFeedback(WheelSpeedFeedbackSource source,
                                              uint32_t sample_time_ms)
{
  WheelSpeedFeedbackSnapshot feedback = {
    .sequence = 1U,
    .sample_time_ms = sample_time_ms,
    .valid_mask = WHEEL_ID_ALL_MASK,
    .source = { source, source },
    .rpm_milli = { 0, 0 },
    .position_count = { 123, 456 }
  };

  return feedback;
}

/** @brief 验证磁编码器来源能进入双轮速度闭环。 */
static void Test_MagneticFeedback(void)
{
  WheelSpeedController controller = NewController();
  WheelSpeedSetpoint setpoint = {
    .rpm_milli = { 1000, -2000 }
  };
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC, 50U);
  WheelSpeedControllerOutput output;

  assert(WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                     60U, &output));
  assert(output.feedback_valid);
  assert(output.duty[0] == 100);
  assert(output.duty[1] == -200);
  assert(output.source[0] == WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC);
  assert(output.source[1] == WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC);
}

/** @brief 验证 AB 霍尔来源能进入双轮速度闭环。 */
static void Test_AbHallFeedback(void)
{
  WheelSpeedController controller = NewController();
  WheelSpeedSetpoint setpoint = {
    .rpm_milli = { 1000, 1000 }
  };
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL, 10U);
  WheelSpeedControllerOutput output;

  feedback.rpm_milli[0] = 500;
  feedback.rpm_milli[1] = 500;

  assert(WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                     20U, &output));
  assert(output.duty[0] == 50);
  assert(output.duty[1] == 50);
}

/** @brief 验证轮速反馈过期会复位对应 PID。 */
static void Test_StaleFeedbackResets(void)
{
  WheelSpeedController controller = NewController();
  WheelSpeedSetpoint setpoint = {
    .rpm_milli = { 1000, 1000 }
  };
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL, 0U);
  WheelSpeedControllerOutput output;

  assert(!WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                      101U, &output));
  assert(!output.feedback_valid);
  assert(output.duty[0] == 0);
  assert(output.duty[1] == 0);
}

/** @brief 验证缺少任一路轮速反馈时整帧控制被拒绝。 */
static void Test_MissingWheelIsRejected(void)
{
  WheelSpeedController controller = NewController();
  WheelSpeedSetpoint setpoint = {
    .rpm_milli = { 1000, 1000 }
  };
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL, 0U);
  WheelSpeedControllerOutput output;

  feedback.valid_mask = WHEEL_ID_MASK(WHEEL_ID_LEFT);
  assert(!WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                      10U, &output));
}

/** @brief 验证空输入失败时不会把上一周期占空比留在输出对象中。 */
static void Test_InvalidInputClearsOutput(void)
{
  WheelSpeedController controller = NewController();
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL, 10U);
  WheelSpeedControllerOutput output;

  (void)memset(&output, 0xA5, sizeof(output));
  assert(!WheelSpeedController_Update(&controller, NULL, &feedback,
                                      20U, &output));
  assert(!output.feedback_valid);
  assert(output.duty[WHEEL_ID_LEFT] == 0);
  assert(output.duty[WHEEL_ID_RIGHT] == 0);
  assert(output.measured_rpm_milli[WHEEL_ID_LEFT] == 0);
  assert(output.source[WHEEL_ID_LEFT] == WHEEL_SPEED_FEEDBACK_SOURCE_NONE);
}

/** @brief 验证起步前馈只在起步/换向时注入，零速会清除累计 PI 输出。 */
static void Test_StartDutyAndStopReset(void)
{
  WheelSpeedController controller;
  WheelSpeedControllerConfig config = {
    .pid = {
      {.kp = 500, .ki = 10, .kd = 0, .output_min = -10000, .output_max = 10000},
      {.kp = 500, .ki = 10, .kd = 0, .output_min = -10000, .output_max = 10000}
    },
    .feedback_timeout_ms = 100U,
    .start_duty = 4500
  };
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL, 10U);
  WheelSpeedSetpoint setpoint = {.rpm_milli = {10000, -10000}};
  WheelSpeedControllerOutput output;

  assert(WheelSpeedController_Init(&controller, &config));
  assert(WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                     20U, &output));
  assert(output.duty[WHEEL_ID_LEFT] == 5010);
  assert(output.duty[WHEEL_ID_RIGHT] == -5010);

  setpoint.rpm_milli[WHEEL_ID_LEFT] = 0;
  setpoint.rpm_milli[WHEEL_ID_RIGHT] = 0;
  assert(WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                     30U, &output));
  assert(output.duty[WHEEL_ID_LEFT] == 0);
  assert(output.duty[WHEEL_ID_RIGHT] == 0);

  setpoint.rpm_milli[WHEEL_ID_LEFT] = -10000;
  setpoint.rpm_milli[WHEEL_ID_RIGHT] = 10000;
  assert(WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                     40U, &output));
  assert(output.duty[WHEEL_ID_LEFT] == -5010);
  assert(output.duty[WHEEL_ID_RIGHT] == 5010);
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_InvalidPidRangeIsTransactional();
  Test_MagneticFeedback();
  Test_AbHallFeedback();
  Test_StaleFeedbackResets();
  Test_MissingWheelIsRejected();
  Test_InvalidInputClearsOutput();
  Test_StartDutyAndStopReset();
  puts("wheel_speed_controller_test: ok");
  return 0;
}
