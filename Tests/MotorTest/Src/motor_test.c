/**
 * @file motor_test.c
 * @brief 独立带轮速反馈诊断的电机/PWM 底盘动作测试实现。
 *
 * 该文件只由两个独立电机测试目标编译，正式固件不会链接本文件。
 */
#include "motor_test.h"

#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#if !defined(MOTOR_TEST_RZ7889)
#include "encoder.h"
#else
#include "magnetic_encoder.h"
#endif
#include "motor_output.h"
#include "motor_test_config.h"
#include "platform.h"
#include "robot_state.h"
#include "usart.h"
#if defined(MOTOR_TEST_RZ7889)
#include "wheel_speed_controller.h"
#endif

#define MOTOR_TEST_MAX_DUTY             7000U
#define MOTOR_TEST_MAX_SEGMENT_MS      10000U
#define MOTOR_TEST_MAX_SETTLE_MS        3000U
#define MOTOR_TEST_REFRESH_PERIOD_MS      10U

static uint32_t encoder_next_log_ms;
#if defined(MOTOR_TEST_RZ7889)
/** PID 诊断文本的下一次发送时间，避免每个 10 ms 控制周期阻塞串口。 */
static uint32_t pid_next_log_ms;
#endif

/**
 * @brief 更新当前测试目标的轮速反馈，并周期输出左右轮诊断快照。
 *
 * 新板 RZ7889 目标使用 SPI1/SPI2 两路 MT6701；保留的 TB6612 目标仍可使用
 * 旧 AB 测试输入。串口输出的 rpm_milli 单位为 1/1000 rpm。
 */
static void MotorTest_UpdateEncoder(uint32_t now_ms, bool emit_log)
{
#if defined(MOTOR_TEST_RZ7889)
  MagneticEncoderSnapshot snapshot;
#else
  EncoderSnapshot snapshot;
#endif
  char buffer[192];
  int length = 0;

#if defined(MOTOR_TEST_RZ7889)
  MagneticEncoder_Update(now_ms);
#else
  Encoder_Update(now_ms);
#endif
  if (!emit_log)
  {
    return;
  }
  if ((int32_t)(now_ms - encoder_next_log_ms) < 0)
  {
    return;
  }

#if defined(MOTOR_TEST_RZ7889)
  if (MagneticEncoder_GetSnapshot(&snapshot))
  {
    length = snprintf(buffer,
                      sizeof(buffer),
                      "MAG t=%lu Lpos=%ld Lrpm_milli=%ld "
                      "Rpos=%ld Rrpm_milli=%ld valid=0x%lx\r\n",
                      (unsigned long)now_ms,
                      (long)snapshot.wheel[WHEEL_ID_LEFT].position_count,
                      (long)snapshot.wheel[WHEEL_ID_LEFT].rpm_milli,
                      (long)snapshot.wheel[WHEEL_ID_RIGHT].position_count,
                      (long)snapshot.wheel[WHEEL_ID_RIGHT].rpm_milli,
                      (unsigned long)snapshot.valid_mask);
  }
#else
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
  }
#endif
  if (length > 0)
  {
    if (length >= (int)sizeof(buffer))
    {
      length = (int)sizeof(buffer) - 1;
    }
    (void)HAL_UART_Transmit(&huart3,
                            (uint8_t *)buffer,
                            (uint16_t)length,
                            20U);
  }

  encoder_next_log_ms = now_ms + MOTOR_TEST_ENCODER_LOG_PERIOD_MS;
}

/** @brief 校验测试参数，防止误配成超限输出或非法动作时长。 */
static bool MotorTest_ConfigValid(const MotorTestConfig *config)
{
  if ((config == NULL) ||
      (config->duty == 0U) ||
      (config->duty > MOTOR_TEST_MAX_DUTY) ||
      (config->segment_ms == 0U) ||
      (config->segment_ms > MOTOR_TEST_MAX_SEGMENT_MS) ||
      (config->settle_ms > MOTOR_TEST_MAX_SETTLE_MS))
  {
    return false;
  }

#if defined(MOTOR_TEST_RZ7889)
  return (config->target_rpm_milli > 0) &&
         (config->target_rpm_milli <=
          MOTOR_TEST_PID_OVERSPEED_RPM_MILLI) &&
         (MOTOR_TEST_PID_START_DUTY <= config->duty);
#else
  return true;
#endif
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

    MotorTest_UpdateEncoder(now_ms, true);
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
#if !defined(MOTOR_TEST_RZ7889)
static bool MotorTest_RunSegment(int16_t left_duty,
                                 int16_t right_duty,
                                 uint32_t duration_ms)
{
  uint32_t start_ms = Platform_TimeMilliseconds();

  while ((uint32_t)(Platform_TimeMilliseconds() - start_ms) < duration_ms)
  {
    uint32_t now_ms = Platform_TimeMilliseconds();

    MotorTest_UpdateEncoder(now_ms, true);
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
#endif

#if defined(MOTOR_TEST_RZ7889)

/** @brief 输出一次 PID 测试错误原因，帮助区分反馈、控制器和硬件写入失败。 */
static void MotorTest_LogPidError(const char *message)
{
  if (message == NULL)
  {
    return;
  }

  (void)HAL_UART_Transmit(&huart3,
                          (uint8_t *)message,
                          (uint16_t)strlen(message),
                          20U);
}

/** @brief 检查反馈方向是否与当前目标一致，并限制第一轮测试的最高机械转速。 */
static bool MotorTest_PidFeedbackSafe(
  const WheelSpeedSetpoint *setpoint,
  const WheelSpeedFeedbackSnapshot *feedback)
{
  if ((feedback->valid_mask & WHEEL_ID_ALL_MASK) != WHEEL_ID_ALL_MASK)
  {
    return false;
  }

  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    int32_t target = setpoint->rpm_milli[index];
    int32_t measured = feedback->rpm_milli[index];
    int64_t absolute_measured = measured;

    if (absolute_measured < 0)
    {
      absolute_measured = -absolute_measured;
    }
    if (absolute_measured > MOTOR_TEST_PID_OVERSPEED_RPM_MILLI)
    {
      return false;
    }
    if (((target > 0) &&
         (measured <= -MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI)) ||
        ((target < 0) &&
         (measured >= MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI)))
    {
      return false;
    }
  }

  return true;
}

/** @brief 每 100 ms 输出目标、反馈和 PID 占空比，供现场弱参数整定。 */
static void MotorTest_LogPid(uint32_t now_ms,
                             const WheelSpeedSetpoint *setpoint,
                             const WheelSpeedControllerOutput *output)
{
  char buffer[192];
  int length;

  if ((int32_t)(now_ms - pid_next_log_ms) < 0)
  {
    return;
  }

  length = snprintf(buffer,
                    sizeof(buffer),
                    "PID t=%lu Ltgt=%ld Lrpm=%ld Lduty=%d "
                    "Rtgt=%ld Rrpm=%ld Rduty=%d\r\n",
                    (unsigned long)now_ms,
                    (long)setpoint->rpm_milli[WHEEL_ID_LEFT],
                    (long)output->measured_rpm_milli[WHEEL_ID_LEFT],
                    (int)output->duty[WHEEL_ID_LEFT],
                    (long)setpoint->rpm_milli[WHEEL_ID_RIGHT],
                    (long)output->measured_rpm_milli[WHEEL_ID_RIGHT],
                    (int)output->duty[WHEEL_ID_RIGHT]);
  if (length > 0)
  {
    if (length >= (int)sizeof(buffer))
    {
      length = (int)sizeof(buffer) - 1;
    }
    (void)HAL_UART_Transmit(&huart3,
                            (uint8_t *)buffer,
                            (uint16_t)length,
                            20U);
  }

  pid_next_log_ms = now_ms + MOTOR_TEST_ENCODER_LOG_PERIOD_MS;
}

/**
 * @brief 使用两路 MT6701 轮速反馈运行目标转速。
 * @param duration_ms 运行时长，单位 ms。
 * @return 反馈、输出或安全检查失败时返回 false，并立即 coast 双轮。
 */
static bool MotorTest_RunPidSegment(WheelSpeedController *controller,
                                    int32_t left_target_rpm_milli,
                                    int32_t right_target_rpm_milli,
                                    uint32_t duration_ms)
{
  WheelSpeedSetpoint setpoint = {
    .rpm_milli = { left_target_rpm_milli, right_target_rpm_milli }
  };
  uint32_t start_ms = Platform_TimeMilliseconds();
#if MOTOR_TEST_PID_STALL_PROTECTION_ENABLED
  uint32_t stall_since_ms = 0U;
#endif

  WheelSpeedController_Reset(controller);
  /* 先给一个受限启动前馈，避免弱 PID 长时间停留在静摩擦死区。 */
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    int32_t start_duty = (setpoint.rpm_milli[index] >= 0)
                           ? (int32_t)MOTOR_TEST_PID_START_DUTY
                           : -(int32_t)MOTOR_TEST_PID_START_DUTY;
    IncrementalPid_Reset(&controller->pid[index], start_duty);
  }
  pid_next_log_ms = start_ms;
  while ((duration_ms == 0U) ||
         ((uint32_t)(Platform_TimeMilliseconds() - start_ms) < duration_ms))
  {
    WheelSpeedFeedbackSnapshot feedback;
    WheelSpeedControllerOutput output;
    uint32_t now_ms = Platform_TimeMilliseconds();

    MotorTest_UpdateEncoder(now_ms, false);
    if (!MagneticEncoder_GetWheelSpeedFeedback(&feedback))
    {
      MotorTest_LogPidError("PID ERR feedback_unavailable\r\n");
      WheelSpeedController_Reset(controller);
      (void)MotorOutput_SetDuty(0, 0, now_ms);
      return false;
    }
    if (!MotorTest_PidFeedbackSafe(&setpoint, &feedback))
    {
      MotorTest_LogPidError("PID ERR feedback_direction_or_overspeed\r\n");
      WheelSpeedController_Reset(controller);
      (void)MotorOutput_SetDuty(0, 0, now_ms);
      return false;
    }
    if (!WheelSpeedController_Update(controller,
                                     &setpoint,
                                     &feedback,
                                     now_ms,
                                     &output))
    {
      MotorTest_LogPidError("PID ERR controller_update\r\n");
      WheelSpeedController_Reset(controller);
      (void)MotorOutput_SetDuty(0, 0, now_ms);
      return false;
    }

    /* 先打印控制器计算结果，再写硬件，便于区分“PID 未出力”和“PWM 未到驱动器”。 */
    MotorTest_LogPid(now_ms, &setpoint, &output);
    RobotState_NotifyCommand(now_ms);
    if (!MotorOutput_SetDuty(output.duty[WHEEL_ID_LEFT],
                             output.duty[WHEEL_ID_RIGHT],
                             now_ms))
    {
      MotorTest_LogPidError("PID ERR motor_output_rejected\r\n");
      WheelSpeedController_Reset(controller);
      return false;
    }

#if MOTOR_TEST_PID_STALL_PROTECTION_ENABLED
    bool stall_detected = false;

    /* 任一路高输出且持续无转速都应停机，不能等到两路同时堵转。 */
    for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
    {
      int32_t absolute_duty = output.duty[index];
      int64_t absolute_speed = output.measured_rpm_milli[index];

      if (absolute_duty < 0)
      {
        absolute_duty = -absolute_duty;
      }
      if (absolute_speed < 0)
      {
        absolute_speed = -absolute_speed;
      }
      if ((absolute_duty >=
           (int32_t)MOTOR_TEST_PID_STALL_DUTY_THRESHOLD) &&
          (absolute_speed < MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI))
      {
        stall_detected = true;
        break;
      }
    }

    if (stall_detected)
    {
      if (stall_since_ms == 0U)
      {
        stall_since_ms = now_ms;
      }
      else if ((uint32_t)(now_ms - stall_since_ms) >=
               MOTOR_TEST_PID_STALL_TIMEOUT_MS)
      {
        MotorTest_LogPidError("PID ERR stall_timeout\r\n");
        WheelSpeedController_Reset(controller);
        (void)MotorOutput_SetDuty(0, 0, now_ms);
        return false;
      }
    }
    else
    {
      stall_since_ms = 0U;
    }
#endif

    if (osDelay(Platform_MillisecondsToKernelTicks(
                  MOTOR_TEST_REFRESH_PERIOD_MS)) != osOK)
    {
      MotorTest_LogPidError("PID ERR delay_failed\r\n");
      WheelSpeedController_Reset(controller);
      (void)MotorOutput_SetDuty(0, 0, now_ms);
      return false;
    }
  }

  WheelSpeedController_Reset(controller);
  return MotorOutput_SetDuty(0, 0, Platform_TimeMilliseconds());
}

#endif /* MOTOR_TEST_RZ7889 */

/**
 * @brief 执行独立电机测试动作。
 * @note RZ7889 目标在静止等待后直行 segment_ms 并使用 MT6701 轮速 PID；其他目标
 *       保留原有的开环动作序列。任何失败都会先关闭输出并进入故障路径。
 */
bool MotorTest_RunBlocking(const MotorTestConfig *config)
{
  uint32_t now_ms;
#if defined(MOTOR_TEST_RZ7889)
  WheelSpeedController speed_controller;
  WheelSpeedControllerConfig speed_controller_config = {
    .pid = {
      {
        .kp = MOTOR_TEST_PID_KP,
        .ki = MOTOR_TEST_PID_KI,
        .kd = MOTOR_TEST_PID_KD,
        .output_min = 0,
        .output_max = 0
      },
      {
        .kp = MOTOR_TEST_PID_KP,
        .ki = MOTOR_TEST_PID_KI,
        .kd = MOTOR_TEST_PID_KD,
        .output_min = 0,
        .output_max = 0
      }
    },
    .feedback_timeout_ms = MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS
  };
  int32_t target_rpm_milli;
#else
  int16_t duty;
#endif
  bool sequence_ok;

  if (!MotorTest_ConfigValid(config))
  {
    return false;
  }

  now_ms = Platform_TimeMilliseconds();
  encoder_next_log_ms = now_ms;
  MotorTest_UpdateEncoder(now_ms, true);
  RobotState_NotifyCommand(now_ms);
  if (!RobotState_RequestEnable(now_ms))
  {
    MotorOutput_Coast();
    return false;
  }
#if defined(MOTOR_TEST_RZ7889)
  speed_controller_config.pid[WHEEL_ID_LEFT].output_min =
    -(int32_t)config->duty;
  speed_controller_config.pid[WHEEL_ID_LEFT].output_max =
    (int32_t)config->duty;
  speed_controller_config.pid[WHEEL_ID_RIGHT].output_min =
    -(int32_t)config->duty;
  speed_controller_config.pid[WHEEL_ID_RIGHT].output_max =
    (int32_t)config->duty;
  if (!WheelSpeedController_Init(&speed_controller,
                                 &speed_controller_config))
  {
    MotorOutput_Coast();
    return false;
  }
  target_rpm_milli = config->target_rpm_milli;
  sequence_ok = MotorTest_Settle(config->settle_ms) &&
                MotorTest_RunPidSegment(&speed_controller,
                                        target_rpm_milli,
                                        target_rpm_milli,
                                        config->segment_ms);
#else
  duty = (int16_t)config->duty;
  sequence_ok = MotorTest_Settle(config->settle_ms) &&
                MotorTest_RunSegment(duty, duty, config->segment_ms) &&
                MotorTest_Settle(config->settle_ms) &&
                MotorTest_RunSegment((int16_t)-duty,
                                     (int16_t)-duty,
                                     config->segment_ms) &&
                MotorTest_Settle(config->settle_ms) &&
                MotorTest_RunSegment((int16_t)-duty,
                                     duty,
                                     config->segment_ms) &&
                MotorTest_Settle(config->settle_ms) &&
                MotorTest_RunSegment(duty,
                                     (int16_t)-duty,
                                     config->segment_ms);
#endif

  if (!sequence_ok)
  {
    MotorOutput_Coast();
    RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
    return false;
  }

  MotorOutput_Coast();
  RobotState_RequestDisable();
  return true;
}
