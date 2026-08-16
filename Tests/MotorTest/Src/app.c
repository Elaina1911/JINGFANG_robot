/**
 * @file app.c
 * @brief 独立电机测试固件的启动编排。
 *
 * 该应用只启动 Platform、RobotState、轮速反馈和 MotorOutput，不启动正式底盘
 * 的通信、IMU 或 ToF 服务；测试过程中通过 USART3 输出阶段、编码器和 PID
 * 诊断。RZ7889 目标先让 DRV3 升降杆上升 32 秒，再执行 7 秒底盘轮速 PID
 * 直行；正常完成、故障或复位后均保持执行器安全停止。
 */
#include "app.h"

#include "cmsis_os2.h"
#include "encoder.h"
#if defined(MOTOR_TEST_RZ7889)
#include "magnetic_encoder.h"
#endif
#include "motor_output.h"
#include "motor_test.h"
#include "motor_test_config.h"
#include "platform.h"
#include "robot_state.h"
#if defined(MOTOR_TEST_RZ7889)
#include "lift_test.h"
#endif

/** @brief 初始化平台并执行当前构建目标选择的电机实机测试。 */
void App_Run(void *argument)
{
  static const MotorTestConfig config = {
    .duty = MOTOR_TEST_DUTY,
    .target_rpm_milli = MOTOR_TEST_TARGET_RPM_MILLI,
    .segment_ms = MOTOR_TEST_SEGMENT_MS,
    .settle_ms = MOTOR_TEST_SETTLE_MS
  };
  #if defined(MOTOR_TEST_RZ7889)
  static const MagneticEncoderConfig magnetic_encoder_config = {
    .left_direction_inverted = MOTOR_TEST_MAGNETIC_LEFT_DIRECTION_INVERTED,
    .right_direction_inverted = MOTOR_TEST_MAGNETIC_RIGHT_DIRECTION_INVERTED
  };
  #else
  static const EncoderConfig encoder_config = {
    .counts_per_revolution = MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION,
    .stop_timeout_ms = MOTOR_TEST_ENCODER_STOP_TIMEOUT_MS,
    .window_min_counts = MOTOR_TEST_ENCODER_WINDOW_MIN_COUNTS,
    .left_direction_inverted = MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED,
    .right_direction_inverted = MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED
  };
  #endif

  (void)argument;
  Platform_Init();
  if (!RobotState_Init(MOTOR_TEST_COMMAND_TIMEOUT_MS) ||
#if defined(MOTOR_TEST_RZ7889)
      !MagneticEncoder_Start(&magnetic_encoder_config) ||
#else
      !Encoder_Start(&encoder_config) ||
#endif
      !MotorOutput_Init(MOTOR_TEST_LEFT_DIRECTION_INVERTED,
                        MOTOR_TEST_RIGHT_DIRECTION_INVERTED))
  {
    Platform_Panic();
  }

#if defined(MOTOR_TEST_RZ7889)
  /* DRV3 完成上升并恢复双低后，才允许进入底盘 PID 测试。 */
  if (!LiftTest_RunBlocking())
  {
    MotorOutput_Coast();
    Platform_Panic();
  }
#endif

  if (!MotorTest_RunBlocking(&config))
  {
    Platform_Panic();
  }

  for (;;)
  {
#if defined(MOTOR_TEST_RZ7889)
    /* 组合测试结束后持续执行 DRV3 双低安全兜底。 */
    LiftTest_EmergencyCoast();
#endif
    MotorOutput_EnforceSafety(Platform_TimeMilliseconds());
    (void)osDelay(Platform_MillisecondsToKernelTicks(100U));
  }
}
