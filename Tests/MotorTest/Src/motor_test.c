/**
 * @file motor_test.c
 * @brief 独立无编码器 RZ7889/PWM 四方向点动测试实现。
 *
 * 该文件只由 JINGFANG_motor_test 目标编译，正式固件不会链接本文件。
 */
#include "motor_test.h"

#include "cmsis_os2.h"
#include "motor_output.h"
#include "platform.h"
#include "robot_state.h"

#define MOTOR_TEST_MAX_DUTY             1500U
#define MOTOR_TEST_MAX_SEGMENT_MS       3000U
#define MOTOR_TEST_MAX_SETTLE_MS        2000U
#define MOTOR_TEST_REFRESH_PERIOD_MS      10U

/** @brief 校验点动参数，防止误配成高占空比或长时间连续运行。 */
static bool MotorTest_ConfigValid(const MotorTestConfig *config)
{
  return (config != NULL) &&
         (config->duty > 0U) &&
         (config->duty <= MOTOR_TEST_MAX_DUTY) &&
         (config->segment_ms > 0U) &&
         (config->segment_ms <= MOTOR_TEST_MAX_SEGMENT_MS) &&
         (config->settle_ms <= MOTOR_TEST_MAX_SETTLE_MS);
}

/**
 * @brief 在 coast 段等待并刷新命令时间戳，避免安全闸门超时。
 */
static bool MotorTest_Settle(uint32_t duration_ms)
{
  uint32_t start_ms = Platform_TimeMilliseconds();

  while ((uint32_t)(Platform_TimeMilliseconds() - start_ms) < duration_ms)
  {
    uint32_t now_ms = Platform_TimeMilliseconds();

    RobotState_NotifyCommand(now_ms);
    if (!MotorOutput_SetDuty(0, 0, now_ms))
    {
      return false;
    }
    if (osDelay(Platform_MillisecondsToKernelTicks(
                    MOTOR_TEST_REFRESH_PERIOD_MS)) != osOK)
    {
      return false;
    }
  }

  return MotorOutput_SetDuty(0, 0, Platform_TimeMilliseconds());
}

/**
 * @brief 运行一个左右轮有符号占空比段，并每 10 ms 刷新安全命令。
 */
static bool MotorTest_RunSegment(int16_t left_duty,
                                 int16_t right_duty,
                                 uint32_t duration_ms)
{
  uint32_t start_ms = Platform_TimeMilliseconds();

  while ((uint32_t)(Platform_TimeMilliseconds() - start_ms) < duration_ms)
  {
    uint32_t now_ms = Platform_TimeMilliseconds();

    RobotState_NotifyCommand(now_ms);
    if (!MotorOutput_SetDuty(left_duty, right_duty, now_ms))
    {
      return false;
    }
    if (osDelay(Platform_MillisecondsToKernelTicks(
                    MOTOR_TEST_REFRESH_PERIOD_MS)) != osOK)
    {
      return false;
    }
  }

  return MotorOutput_SetDuty(0, 0, Platform_TimeMilliseconds());
}

/**
 * @brief 执行左正、左反、右正、右反四个方向段。
 * @note 任何失败都会 coast 并锁存硬件故障；不读取任何编码器反馈。
 */
bool MotorTest_RunBlocking(const MotorTestConfig *config)
{
  uint32_t now_ms;
  int16_t duty;

  if (!MotorTest_ConfigValid(config))
  {
    return false;
  }

  now_ms = Platform_TimeMilliseconds();
  RobotState_NotifyCommand(now_ms);
  if (!RobotState_RequestEnable(now_ms))
  {
    MotorOutput_Coast();
    return false;
  }
  duty = (int16_t)config->duty;

  if (!MotorTest_Settle(config->settle_ms) ||
      !MotorTest_RunSegment(duty, 0, config->segment_ms) ||
      !MotorTest_Settle(config->settle_ms) ||
      !MotorTest_RunSegment((int16_t)-duty, 0, config->segment_ms) ||
      !MotorTest_Settle(config->settle_ms) ||
      !MotorTest_RunSegment(0, duty, config->segment_ms) ||
      !MotorTest_Settle(config->settle_ms) ||
      !MotorTest_RunSegment(0, (int16_t)-duty, config->segment_ms))
  {
    MotorOutput_Coast();
    RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
    return false;
  }

  MotorOutput_Coast();
  RobotState_RequestDisable();
  return true;
}
