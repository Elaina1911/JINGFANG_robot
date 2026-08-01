/**
 * @file motor_test.c
 * @brief 独立带 AB 编码器诊断的电机/PWM 底盘动作点动测试实现。
 *
 * 该文件只由两个独立电机测试目标编译，正式固件不会链接本文件。
 */
#include "motor_test.h"

#include <stdio.h>

#include "cmsis_os2.h"
#include "encoder.h"
#include "motor_output.h"
#include "motor_test_config.h"
#include "platform.h"
#include "robot_state.h"
#include "usart.h"

#define MOTOR_TEST_MAX_DUTY             5000U
#define MOTOR_TEST_MAX_SEGMENT_MS       3000U
#define MOTOR_TEST_MAX_SETTLE_MS        3000U
#define MOTOR_TEST_REFRESH_PERIOD_MS      10U

static uint32_t encoder_next_log_ms;

/**
 * @brief 更新 AB 编码器测速服务，并周期输出左右轮诊断快照。
 *
 * TIM7 中断负责采样 AB 电平，本函数只在测试任务上下文中执行测速估计和
 * 串口输出，因此不会把 printf 或 HAL 阻塞调用放进 ISR。输出的 rpm_milli
 * 单位为 1/1000 rpm，便于串口助手无浮点格式化地观察低速结果。
 */
static void MotorTest_UpdateEncoder(uint32_t now_ms)
{
  EncoderSnapshot snapshot;
  char buffer[192];
  int length;

  Encoder_Update(now_ms);
  if ((int32_t)(now_ms - encoder_next_log_ms) < 0)
  {
    return;
  }

  if (Encoder_GetSnapshot(&snapshot))
  {
    length = snprintf(buffer,
                      sizeof(buffer),
                      "ENC t=%lu Lcnt=%ld Lrpm_milli=%ld "
                      "Rcnt=%ld Rrpm_milli=%ld invalid=%lu/%lu\r\n",
                      (unsigned long)now_ms,
                      (long)snapshot.count[0],
                      (long)snapshot.rpm_milli[0],
                      (long)snapshot.count[1],
                      (long)snapshot.rpm_milli[1],
                      (unsigned long)snapshot.invalid_transition_count[0],
                      (unsigned long)snapshot.invalid_transition_count[1]);
    if (length > 0)
    {
      if (length >= (int)sizeof(buffer))
      {
        length = (int)sizeof(buffer) - 1;
      }
      (void)HAL_UART_Transmit(&huart1,
                              (uint8_t *)buffer,
                              (uint16_t)length,
                              20U);
    }
  }

  encoder_next_log_ms = now_ms + MOTOR_TEST_ENCODER_LOG_PERIOD_MS;
}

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

    MotorTest_UpdateEncoder(now_ms);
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

    MotorTest_UpdateEncoder(now_ms);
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
 * @brief 执行前进、后退、左转、右转四个底盘动作段。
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
  encoder_next_log_ms = now_ms;
  MotorTest_UpdateEncoder(now_ms);
  RobotState_NotifyCommand(now_ms);
  if (!RobotState_RequestEnable(now_ms))
  {
    MotorOutput_Coast();
    return false;
  }
  duty = (int16_t)config->duty;

  if (!MotorTest_Settle(config->settle_ms) ||
      /* 前进：左右轮同向。 */
      !MotorTest_RunSegment(duty, duty, config->segment_ms) ||
      !MotorTest_Settle(config->settle_ms) ||
      /* 后退：左右轮同时反向。 */
      !MotorTest_RunSegment((int16_t)-duty,
                            (int16_t)-duty,
                            config->segment_ms) ||
      !MotorTest_Settle(config->settle_ms) ||
      /* 左转：左轮反向、右轮正向，原地差速转向。 */
      !MotorTest_RunSegment((int16_t)-duty, duty, config->segment_ms) ||
      !MotorTest_Settle(config->settle_ms) ||
      /* 右转：左轮正向、右轮反向，原地差速转向。 */
      !MotorTest_RunSegment(duty, (int16_t)-duty, config->segment_ms))
  {
    MotorOutput_Coast();
    RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
    return false;
  }

  MotorOutput_Coast();
  RobotState_RequestDisable();
  return true;
}
