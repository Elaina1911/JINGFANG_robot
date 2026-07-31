/**
 * @file app.c
 * @brief 独立电机测试固件的启动编排。
 *
 * 该应用只启动 Platform、RobotState 和 MotorOutput，不启动正式底盘的编码器、
 * 通信、IMU 或 ToF 服务；测试完成后保持安全 coast 等待复位。
 */
#include "app.h"

#include "cmsis_os2.h"
#include "motor_output.h"
#include "motor_test.h"
#include "motor_test_config.h"
#include "platform.h"
#include "robot_state.h"

/** @brief 初始化 PWM 并执行一次无编码器四方向点动测试。 */
void App_Run(void *argument)
{
  static const MotorTestConfig config = {
    .duty = MOTOR_TEST_DUTY,
    .segment_ms = MOTOR_TEST_SEGMENT_MS,
    .settle_ms = MOTOR_TEST_SETTLE_MS
  };

  (void)argument;
  Platform_Init();
  if (!RobotState_Init(MOTOR_TEST_COMMAND_TIMEOUT_MS) ||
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
