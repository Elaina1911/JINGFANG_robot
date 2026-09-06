/**
 * @file motor_test.c
 * @brief 独立带轮速反馈和串口诊断链路的电机/PWM 底盘动作测试实现。
 *
 * 该文件只由独立电机测试目标编译，正式固件不会链接本文件。RZ7889 主线
 * 在 USART3 上持续输出 RobotState、AB 霍尔、PID 和 TIM2/TIM3 实际 PWM
 * 寄存器，现场可直接判断“命令有无、编码器有无、PWM 有无、后级是否不转”。
 */
#include "motor_test.h"

#include <stdarg.h>
#include <stdio.h>

#include "cmsis_os2.h"
#include "encoder.h"
#include "motor_output.h"
#include "motor_test_config.h"
#include "platform.h"
#include "robot_state.h"
#include "tim.h"
#include "usart.h"
#if defined(MOTOR_TEST_RZ7889)
#include "wheel_speed_controller.h"
#endif

#define MOTOR_TEST_MAX_DUTY             7000U
#define MOTOR_TEST_MAX_SEGMENT_MS      10000U
#define MOTOR_TEST_MAX_SETTLE_MS        3000U
#define MOTOR_TEST_REFRESH_PERIOD_MS      10U
#define MOTOR_TEST_LOG_BUFFER_SIZE        384U
#define MOTOR_TEST_UART_TIMEOUT_MS         30U

static uint32_t encoder_next_log_ms;
#if defined(MOTOR_TEST_RZ7889)
/** 完整运行诊断的下一次发送时间，避免每个 10 ms 控制周期阻塞串口。 */
static uint32_t diagnostic_next_log_ms;
#endif

/** @brief USART3 统一文本输出，保证错误路径和运行路径使用同一诊断通道。 */
static void MotorTest_Log(const char *format, ...)
{
  char buffer[MOTOR_TEST_LOG_BUFFER_SIZE];
  va_list arguments;
  int length;

  if (format == NULL)
  {
    return;
  }

  va_start(arguments, format);
  length = vsnprintf(buffer, sizeof(buffer), format, arguments);
  va_end(arguments);
  if (length <= 0)
  {
    return;
  }
  if (length >= (int)sizeof(buffer))
  {
    length = (int)sizeof(buffer) - 1;
  }

  (void)HAL_UART_Transmit(&huart3,
                          (uint8_t *)buffer,
                          (uint16_t)length,
                          MOTOR_TEST_UART_TIMEOUT_MS);
}

/** @brief 输出一份 AB 霍尔完整快照，包括 A/B 相位、累计计数、边沿和 rpm。 */
static void MotorTest_LogEncoderSnapshot(uint32_t now_ms,
                                         const EncoderSnapshot *snapshot)
{
  uint32_t left_age_ms;
  uint32_t right_age_ms;

  if (snapshot == NULL)
  {
    MotorTest_Log("ENC t=%lu unavailable\r\n", (unsigned long)now_ms);
    return;
  }

  left_age_ms = (snapshot->edge_count[0] != 0U)
                  ? (now_ms - snapshot->last_edge_time_ms[0])
                  : UINT32_MAX;
  right_age_ms = (snapshot->edge_count[1] != 0U)
                   ? (now_ms - snapshot->last_edge_time_ms[1])
                   : UINT32_MAX;

  MotorTest_Log(
    "ENC t=%lu seq=%lu "
    "L[AB=%u cnt=%ld edge=%lu rpm=%ld age=%lu per=%lu invalid=%lu] "
    "R[AB=%u cnt=%ld edge=%lu rpm=%ld age=%lu per=%lu invalid=%lu]\r\n",
    (unsigned long)now_ms,
    (unsigned long)snapshot->sequence,
    (unsigned int)snapshot->phase_state[0],
    (long)snapshot->count[0],
    (unsigned long)snapshot->edge_count[0],
    (long)snapshot->rpm_milli[0],
    (unsigned long)left_age_ms,
    (unsigned long)snapshot->last_edge_period_ms[0],
    (unsigned long)snapshot->invalid_transition_count[0],
    (unsigned int)snapshot->phase_state[1],
    (long)snapshot->count[1],
    (unsigned long)snapshot->edge_count[1],
    (long)snapshot->rpm_milli[1],
    (unsigned long)right_age_ms,
    (unsigned long)snapshot->last_edge_period_ms[1],
    (unsigned long)snapshot->invalid_transition_count[1]);
}

/**
 * @brief 更新当前测试目标的轮速反馈，并按需输出完整编码器快照。
 */
static void MotorTest_UpdateEncoder(uint32_t now_ms, bool emit_log)
{
  EncoderSnapshot snapshot;

  Encoder_Update(now_ms);
  if (!emit_log || ((int32_t)(now_ms - encoder_next_log_ms) < 0))
  {
    return;
  }

  if (Encoder_GetSnapshot(&snapshot))
  {
    MotorTest_LogEncoderSnapshot(now_ms, &snapshot);
  }
  else
  {
    MotorTest_LogEncoderSnapshot(now_ms, NULL);
  }
  encoder_next_log_ms = now_ms + MOTOR_TEST_ENCODER_LOG_PERIOD_MS;
}

/** @brief 校验测试参数，防止误配成超限输出或非法动作时长。 */
static bool MotorTest_ConfigValid(const MotorTestConfig *config)
{
  if ((config == NULL) ||
      (config->duty == 0U) ||
      (config->duty > MOTOR_TEST_MAX_DUTY) ||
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
  return config->segment_ms > 0U;
#endif
}

/** @brief 在 coast 段等待并刷新命令时间戳，避免安全闸门超时。 */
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
      MotorTest_Log("[ERR] settle motor_output_rejected t=%lu\r\n",
                    (unsigned long)now_ms);
      return false;
    }
    if (osDelay(Platform_MillisecondsToKernelTicks(
                    MOTOR_TEST_REFRESH_PERIOD_MS)) != osOK)
    {
      MotorTest_Log("[ERR] settle delay_failed\r\n");
      return false;
    }
  }

  return MotorOutput_SetDuty(0, 0, Platform_TimeMilliseconds());
}

/** @brief 运行一个左右轮有符号占空比段，并每 10 ms 刷新安全命令。 */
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
      MotorTest_Log("[ERR] TB6612 motor_output_rejected t=%lu duty=%d/%d\r\n",
                    (unsigned long)now_ms,
                    (int)left_duty,
                    (int)right_duty);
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

/** @brief 输出状态机快照，定位 MotorOutput 是否被最终运动闸门拒绝。 */
static void MotorTest_LogRobotState(uint32_t now_ms, const char *tag)
{
  RobotStateSnapshot state = RobotState_GetSnapshot(now_ms);
  uint32_t command_age_ms =
    state.command_seen ? (now_ms - state.last_command_ms) : 0U;

  MotorTest_Log(
    "%s STATE t=%lu state=%u allow=%u faults=0x%08lX inhibit=0x%08lX "
    "cmd_seen=%u cmd_age=%lu\r\n",
    (tag != NULL) ? tag : "DIAG",
    (unsigned long)now_ms,
    (unsigned int)state.state,
    state.motion_allowed ? 1U : 0U,
    (unsigned long)state.active_faults,
    (unsigned long)state.motion_inhibits,
    state.command_seen ? 1U : 0U,
    (unsigned long)command_age_ms);
}

/** @brief 输出 TIM2/TIM3 的 CEN、CCER、ARR 和四路 FI/BI 实际 CCR。 */
static void MotorTest_LogPwm(uint32_t now_ms, const char *tag)
{
  MotorTest_Log(
    "%s PWM t=%lu "
    "L/TIM3[cen=%lu ccer=0x%08lX arr=%lu FI_PA7_CH2=%lu BI_PA6_CH1=%lu] "
    "R/TIM2[cen=%lu ccer=0x%08lX arr=%lu FI_PA3_CH4=%lu BI_PA2_CH3=%lu]\r\n",
    (tag != NULL) ? tag : "DIAG",
    (unsigned long)now_ms,
    (unsigned long)((TIM3->CR1 & TIM_CR1_CEN) != 0U),
    (unsigned long)TIM3->CCER,
    (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim3),
    (unsigned long)__HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_2),
    (unsigned long)__HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_1),
    (unsigned long)((TIM2->CR1 & TIM_CR1_CEN) != 0U),
    (unsigned long)TIM2->CCER,
    (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim2),
    (unsigned long)__HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_4),
    (unsigned long)__HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3));
}

/** @brief 反馈安全检查返回精确错误名，而不是把方向和超速混成一个错误。 */
static const char *MotorTest_PidFeedbackError(
  const WheelSpeedSetpoint *setpoint,
  const WheelSpeedFeedbackSnapshot *feedback)
{
  if ((feedback->valid_mask & WHEEL_ID_ALL_MASK) != WHEEL_ID_ALL_MASK)
  {
    return "feedback_invalid_mask";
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
      return (index == WHEEL_ID_LEFT)
               ? "left_feedback_overspeed"
               : "right_feedback_overspeed";
    }
    if (((target > 0) &&
         (measured <= -MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI)) ||
        ((target < 0) &&
         (measured >= MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI)))
    {
      return (index == WHEEL_ID_LEFT)
               ? "left_feedback_direction"
               : "right_feedback_direction";
    }
  }

  return NULL;
}

/**
 * @brief 输出一组完整运行诊断：状态闸门、AB 霍尔、PID 目标/输出和实际 PWM。
 * @param force true 时忽略周期限制，用于故障发生前强制打印最后现场。
 */
static void MotorTest_LogRuntime(
  uint32_t now_ms,
  const WheelSpeedSetpoint *setpoint,
  const WheelSpeedControllerOutput *output,
  bool force,
  const char *tag)
{
  EncoderSnapshot encoder;

  if (!force && ((int32_t)(now_ms - diagnostic_next_log_ms) < 0))
  {
    return;
  }

  MotorTest_LogRobotState(now_ms, tag);
  if (Encoder_GetSnapshot(&encoder))
  {
    MotorTest_LogEncoderSnapshot(now_ms, &encoder);
  }
  else
  {
    MotorTest_LogEncoderSnapshot(now_ms, NULL);
  }

  if ((setpoint != NULL) && (output != NULL))
  {
    MotorTest_Log(
      "%s CTRL t=%lu Ltgt=%ld Lrpm=%ld Lduty=%d "
      "Rtgt=%ld Rrpm=%ld Rduty=%d feedback_ok=%u\r\n",
      (tag != NULL) ? tag : "DIAG",
      (unsigned long)now_ms,
      (long)setpoint->rpm_milli[WHEEL_ID_LEFT],
      (long)output->measured_rpm_milli[WHEEL_ID_LEFT],
      (int)output->duty[WHEEL_ID_LEFT],
      (long)setpoint->rpm_milli[WHEEL_ID_RIGHT],
      (long)output->measured_rpm_milli[WHEEL_ID_RIGHT],
      (int)output->duty[WHEEL_ID_RIGHT],
      output->feedback_valid ? 1U : 0U);
  }
  MotorTest_LogPwm(now_ms, tag);

  diagnostic_next_log_ms = now_ms + MOTOR_TEST_ENCODER_LOG_PERIOD_MS;
}

/**
 * @brief 使用两路 AB 相霍尔轮速反馈运行目标转速。
 * @param duration_ms 运行时长，单位 ms；0 表示持续运行。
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
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    int32_t start_duty = (setpoint.rpm_milli[index] >= 0)
                           ? (int32_t)MOTOR_TEST_PID_START_DUTY
                           : -(int32_t)MOTOR_TEST_PID_START_DUTY;
    IncrementalPid_Reset(&controller->pid[index], start_duty);
  }

  diagnostic_next_log_ms = start_ms;
  MotorTest_Log(
    "[OK] PID segment start target=%ld/%ld milli-rpm start_duty=%u limit=%u\r\n",
    (long)left_target_rpm_milli,
    (long)right_target_rpm_milli,
    (unsigned int)MOTOR_TEST_PID_START_DUTY,
    (unsigned int)MOTOR_TEST_DUTY);

  while ((duration_ms == 0U) ||
         ((uint32_t)(Platform_TimeMilliseconds() - start_ms) < duration_ms))
  {
    WheelSpeedFeedbackSnapshot feedback;
    WheelSpeedControllerOutput output;
    const char *feedback_error;
    uint32_t now_ms = Platform_TimeMilliseconds();

    MotorTest_UpdateEncoder(now_ms, false);
    if (!Encoder_GetWheelSpeedFeedback(&feedback))
    {
      MotorTest_Log("[ERR] PID feedback_unavailable t=%lu\r\n",
                    (unsigned long)now_ms);
      MotorTest_LogRuntime(now_ms, &setpoint, NULL, true, "[FAIL]");
      WheelSpeedController_Reset(controller);
      (void)MotorOutput_SetDuty(0, 0, now_ms);
      return false;
    }

    feedback_error = MotorTest_PidFeedbackError(&setpoint, &feedback);
    if (feedback_error != NULL)
    {
      MotorTest_Log(
        "[ERR] PID %s t=%lu mask=0x%08lX rpm=%ld/%ld\r\n",
        feedback_error,
        (unsigned long)now_ms,
        (unsigned long)feedback.valid_mask,
        (long)feedback.rpm_milli[WHEEL_ID_LEFT],
        (long)feedback.rpm_milli[WHEEL_ID_RIGHT]);
      MotorTest_LogRuntime(now_ms, &setpoint, NULL, true, "[FAIL]");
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
      MotorTest_Log(
        "[ERR] PID controller_update t=%lu sample_age=%lu mask=0x%08lX\r\n",
        (unsigned long)now_ms,
        (unsigned long)(now_ms - feedback.sample_time_ms),
        (unsigned long)feedback.valid_mask);
      MotorTest_LogRuntime(now_ms, &setpoint, &output, true, "[FAIL]");
      WheelSpeedController_Reset(controller);
      (void)MotorOutput_SetDuty(0, 0, now_ms);
      return false;
    }

    RobotState_NotifyCommand(now_ms);
    if (!MotorOutput_SetDuty(output.duty[WHEEL_ID_LEFT],
                             output.duty[WHEEL_ID_RIGHT],
                             now_ms))
    {
      MotorTest_Log(
        "[ERR] PID motor_output_rejected t=%lu requested=%d/%d\r\n",
        (unsigned long)now_ms,
        (int)output.duty[WHEEL_ID_LEFT],
        (int)output.duty[WHEEL_ID_RIGHT]);
      MotorTest_LogRuntime(now_ms, &setpoint, &output, true, "[FAIL]");
      WheelSpeedController_Reset(controller);
      return false;
    }

    /* 放在硬件写成功之后打印，PWM 行反映本周期实际写进 TIM2/TIM3 的 CCR。 */
    MotorTest_LogRuntime(now_ms, &setpoint, &output, false, "DIAG");

#if MOTOR_TEST_PID_STALL_PROTECTION_ENABLED
    {
      bool stall_detected = false;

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
          MotorTest_Log(
            "[WARN] possible stall started t=%lu threshold_duty=%u\r\n",
            (unsigned long)now_ms,
            (unsigned int)MOTOR_TEST_PID_STALL_DUTY_THRESHOLD);
        }
        else if ((uint32_t)(now_ms - stall_since_ms) >=
                 MOTOR_TEST_PID_STALL_TIMEOUT_MS)
        {
          MotorTest_Log(
            "[ERR] PID stall_timeout t=%lu elapsed=%lu ms\r\n",
            (unsigned long)now_ms,
            (unsigned long)(now_ms - stall_since_ms));
          MotorTest_LogRuntime(now_ms, &setpoint, &output, true, "[FAIL]");
          WheelSpeedController_Reset(controller);
          (void)MotorOutput_SetDuty(0, 0, now_ms);
          return false;
        }
      }
      else
      {
        stall_since_ms = 0U;
      }
    }
#endif

    if (osDelay(Platform_MillisecondsToKernelTicks(
                  MOTOR_TEST_REFRESH_PERIOD_MS)) != osOK)
    {
      MotorTest_Log("[ERR] PID delay_failed t=%lu\r\n",
                    (unsigned long)now_ms);
      MotorTest_LogRuntime(now_ms, &setpoint, &output, true, "[FAIL]");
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
 * @note RZ7889 目标使用 AB 霍尔轮速 PID；TB6612 保留原有开环动作序列。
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
    MotorTest_Log(
      "[ERR] config_invalid duty=%u target=%ld segment=%lu settle=%lu\r\n",
      (config != NULL) ? (unsigned int)config->duty : 0U,
      (config != NULL) ? (long)config->target_rpm_milli : 0L,
      (config != NULL) ? (unsigned long)config->segment_ms : 0UL,
      (config != NULL) ? (unsigned long)config->settle_ms : 0UL);
    return false;
  }

  now_ms = Platform_TimeMilliseconds();
  encoder_next_log_ms = now_ms;
  MotorTest_UpdateEncoder(now_ms, true);
  RobotState_NotifyCommand(now_ms);
  MotorTest_Log("[STEP] requesting motion enable t=%lu\r\n",
                (unsigned long)now_ms);
  if (!RobotState_RequestEnable(now_ms))
  {
#if defined(MOTOR_TEST_RZ7889)
    MotorTest_LogRobotState(now_ms, "[FAIL]");
#endif
    MotorOutput_Coast();
    return false;
  }
#if defined(MOTOR_TEST_RZ7889)
  MotorTest_LogRobotState(now_ms, "[OK]");
#endif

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
    MotorTest_Log("[ERR] WheelSpeedController_Init failed\r\n");
    MotorOutput_Coast();
    return false;
  }
  MotorTest_Log(
    "[OK] WheelSpeedController initialized kp=%ld ki=%ld kd=%ld timeout=%u ms\r\n",
    (long)MOTOR_TEST_PID_KP,
    (long)MOTOR_TEST_PID_KI,
    (long)MOTOR_TEST_PID_KD,
    (unsigned int)MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS);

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
    MotorTest_Log("[ERR] motor test sequence aborted; hardware fault latched\r\n");
    return false;
  }

  MotorOutput_Coast();
  RobotState_RequestDisable();
  return true;
}
