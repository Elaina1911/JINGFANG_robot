/**
 * @file app.c
 * @brief 独立电机测试固件的启动编排。
 *
 * 该应用只启动 Platform、RobotState、AB 编码器和 MotorOutput，不启动正式底盘
 * 的通信、IMU 或 ToF 服务；测试过程中通过 USART1 输出编码器计数和转速。
 * RZ7889 目标正常完成直行时长后自动停止；故障或复位后也保持安全停止。
 */
#include "app.h"

#include "cmsis_os2.h"
#include "encoder.h"
#include "motor_output.h"
#include "motor_test.h"
#include "motor_test_config.h"
#include "platform.h"
#include "robot_state.h"

/** @brief 初始化平台并执行当前构建目标选择的电机实机测试。 */
void App_Run(void *argument)
{
  static const MotorTestConfig config = {
    .duty = MOTOR_TEST_DUTY,
    .target_rpm_milli = MOTOR_TEST_TARGET_RPM_MILLI,
    .segment_ms = MOTOR_TEST_SEGMENT_MS,
    .settle_ms = MOTOR_TEST_SETTLE_MS
  };
  static const EncoderConfig encoder_config = {
    .counts_per_revolution = MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION,
    .stop_timeout_ms = MOTOR_TEST_ENCODER_STOP_TIMEOUT_MS,
    .window_min_counts = MOTOR_TEST_ENCODER_WINDOW_MIN_COUNTS,
    .left_direction_inverted = MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED,
    .right_direction_inverted = MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED
  };

  (void)argument;
  Platform_Init();
  if (!RobotState_Init(MOTOR_TEST_COMMAND_TIMEOUT_MS) ||
      !Encoder_Start(&encoder_config) ||
      !MotorOutput_Init(MOTOR_TEST_LEFT_DIRECTION_INVERTED,
                        MOTOR_TEST_RIGHT_DIRECTION_INVERTED))
  {
    Platform_Panic();
  }

  if (!MotorTest_RunBlocking(&config))
  {
    Platform_Panic();
  }

  for (;;)
  {
    MotorOutput_EnforceSafety(Platform_TimeMilliseconds());
    (void)osDelay(Platform_MillisecondsToKernelTicks(100U));
  }
}
