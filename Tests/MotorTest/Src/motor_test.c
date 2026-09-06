/**
 * @file motor_test.c
 * @brief RZ7889/AB 霍尔电机实机测试与持续串口诊断。
 *
 * 这个文件只服务于 Tests/MotorTest，不进入正式产品固件。设计目标不是“发现
 * 一点异常就自动停机”，而是尽量把现场信息持续暴露出来，方便测试人员判断：
 *
 * 1. RobotState 到底有没有允许输出；
 * 2. AB 霍尔有没有真实边沿、计数和速度；
 * 3. PID 或 fallback 到底请求了多少 duty；
 * 4. TIM2/TIM3 的 CCR 是否真的写进去了；
 * 5. 问题是在 MCU 软件以前，还是 RZ7889/电机硬件以后。
 *
 * 运行期的方向反、反馈超速、反馈暂不可用、疑似堵转、MotorOutput 某周期拒绝
 * 等都只通过 USART3 打印 WARN，不因为这些诊断项自动结束测试。只有测试任务
 * 自身已经无法可靠继续（例如配置非法、控制器初始化失败、RTOS delay 失败）
 * 才返回 false。
 */
#include "motor_test.h"

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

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

/** MotorTest 允许的最高绝对占空比；10000=100%，当前主线限制为 90%。 */
#define MOTOR_TEST_MAX_DUTY             9000U
/** 有限时长测试允许的最长单段时间；0 仍表示持续运行。 */
#define MOTOR_TEST_MAX_SEGMENT_MS      10000U
/** 动作开始前 coast 等待的最大时间。 */
#define MOTOR_TEST_MAX_SETTLE_MS        3000U
/** 主循环刷新周期；10 ms 对应 100 Hz 控制/诊断采样节拍。 */
#define MOTOR_TEST_REFRESH_PERIOD_MS      10U
/** 单条串口格式化日志缓冲区。 */
#define MOTOR_TEST_LOG_BUFFER_SIZE        512U
/** 阻塞串口发送超时；MotorTest 只用于调试，因此允许短阻塞。 */
#define MOTOR_TEST_UART_TIMEOUT_MS         30U

/** 编码器独立日志的下一次输出时间；主要供 settle/TB6612 路径使用。 */
static uint32_t encoder_next_log_ms;

#if defined(MOTOR_TEST_RZ7889)
/** 运行期 STATE/ENC/CTRL/PWM/WARN 下一次成组输出时间。 */
static uint32_t diagnostic_next_log_ms;

/**
 * @brief 运行期诊断位。
 *
 * 位图只表达“发现了什么”，绝不直接决定停机。日志中 CTRL 的 diag=0xXXXXXXXX
 * 就是这些位的组合，后面同时会打印对应的 [WARN] 文本。
 */
enum
{
  MOTOR_TEST_DIAG_NONE                 = 0U,
  MOTOR_TEST_DIAG_FEEDBACK_UNAVAILABLE = (1UL << 0),
  MOTOR_TEST_DIAG_FEEDBACK_INVALID     = (1UL << 1),
  MOTOR_TEST_DIAG_FEEDBACK_STALE       = (1UL << 2),
  MOTOR_TEST_DIAG_LEFT_DIRECTION       = (1UL << 3),
  MOTOR_TEST_DIAG_RIGHT_DIRECTION      = (1UL << 4),
  MOTOR_TEST_DIAG_LEFT_OVERSPEED       = (1UL << 5),
  MOTOR_TEST_DIAG_RIGHT_OVERSPEED      = (1UL << 6),
  MOTOR_TEST_DIAG_CONTROL_FALLBACK     = (1UL << 7),
  MOTOR_TEST_DIAG_OUTPUT_REJECTED      = (1UL << 8),
  MOTOR_TEST_DIAG_LEFT_STALL           = (1UL << 9),
  MOTOR_TEST_DIAG_RIGHT_STALL          = (1UL << 10),
  MOTOR_TEST_DIAG_LEFT_STALL_PERSIST   = (1UL << 11),
  MOTOR_TEST_DIAG_RIGHT_STALL_PERSIST  = (1UL << 12)
};
#endif

/**
 * @brief USART3 统一文本输出。
 *
 * 串口固定为 USART3 / PB10 TX / PB11 RX / 921600 / 8N1。日志本身尽量使用
 * ASCII，避免现场串口助手编码设置不同导致乱码；中文解释全部放在 README 和
 * DIAGNOSIS.md。
 */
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

/**
 * @brief 输出完整 AB 霍尔快照。
 *
 * 现场最重要的几个字段：
 * - AB：当前 A/B 两个 GPIO 的两位状态；
 * - cnt：四倍频累计计数；
 * - edge：合法边沿累计数；
 * - rpm：milli-rpm，40000=40 rpm；
 * - age：距离最近一个合法边沿过去多久；
 * - invalid：非法 AB 跳变累计数。
 */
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

/** @brief 刷新编码器服务，并按需单独输出一份 ENC 快照。 */
static void MotorTest_UpdateEncoder(uint32_t now_ms, bool emit_log)
{
  EncoderSnapshot snapshot;

  /* Encoder 未成功 Start 时这个调用会安全返回，不会阻止 fallback 电机测试。 */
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

/**
 * @brief 检查用户配置是否在测试固件允许范围内。
 *
 * 90% 是当前 MotorTest 的硬上限；不是正式产品的运动策略。配置错误属于测试
 * 固件自身无法可靠执行，因此这种情况允许直接返回 false。
 */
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
         (MOTOR_TEST_PID_START_DUTY <= config->duty) &&
         (MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY <= config->duty);
#else
  return config->segment_ms > 0U;
#endif
}

/**
 * @brief 动作开始前 coast 等待。
 *
 * MotorOutput 某周期拒绝写 0 duty 时只打印 WARN 并继续；因为 0 duty 本身就是
 * 安全请求，没有必要因为一次状态不一致把整个诊断任务退出。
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
      MotorTest_Log("[WARN] settle motor_output_rejected t=%lu; continue\r\n",
                    (unsigned long)now_ms);
    }

    if (osDelay(Platform_MillisecondsToKernelTicks(
                  MOTOR_TEST_REFRESH_PERIOD_MS)) != osOK)
    {
      MotorTest_Log("[FATAL] settle delay_failed; task cannot continue\r\n");
      return false;
    }
  }

  (void)MotorOutput_SetDuty(0, 0, Platform_TimeMilliseconds());
  return true;
}

#if !defined(MOTOR_TEST_RZ7889)
/** @brief TB6612 兼容目标的一段开环动作；仅保留历史硬件测试用途。 */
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
      MotorTest_Log(
        "[WARN] TB6612 motor_output_rejected t=%lu duty=%d/%d; continue\r\n",
        (unsigned long)now_ms,
        (int)left_duty,
        (int)right_duty);
    }

    if (osDelay(Platform_MillisecondsToKernelTicks(
                  MOTOR_TEST_REFRESH_PERIOD_MS)) != osOK)
    {
      MotorTest_Log("[FATAL] TB6612 delay_failed; task cannot continue\r\n");
      return false;
    }
  }

  (void)MotorOutput_SetDuty(0, 0, Platform_TimeMilliseconds());
  return true;
}
#endif

#if defined(MOTOR_TEST_RZ7889)

/** @brief 打印 RobotState 最终运动闸门状态。 */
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

/**
 * @brief 直接读取 TIM2/TIM3 关键寄存器，证明 PWM 到底有没有真正写进去。
 *
 * 左轮：PA7=FI=TIM3_CH2，PA6=BI=TIM3_CH1。
 * 右轮：PA3=FI=TIM2_CH4，PA2=BI=TIM2_CH3。
 */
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

/** @brief int32 速度安全取绝对值，用 int64 避免最小负数溢出。 */
static int64_t MotorTest_AbsSpeed(int32_t value)
{
  int64_t result = value;
  return (result < 0) ? -result : result;
}

/**
 * @brief 只生成反馈诊断位，不改变输出、更不会在这里停机。
 */
static uint32_t MotorTest_GetFeedbackDiagnostics(
  const WheelSpeedSetpoint *setpoint,
  const WheelSpeedFeedbackSnapshot *feedback,
  uint32_t now_ms)
{
  uint32_t flags = MOTOR_TEST_DIAG_NONE;

  if ((setpoint == NULL) || (feedback == NULL))
  {
    return MOTOR_TEST_DIAG_FEEDBACK_UNAVAILABLE;
  }

  if ((feedback->valid_mask & WHEEL_ID_ALL_MASK) != WHEEL_ID_ALL_MASK)
  {
    flags |= MOTOR_TEST_DIAG_FEEDBACK_INVALID;
  }

  if ((uint32_t)(now_ms - feedback->sample_time_ms) >=
      MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS)
  {
    flags |= MOTOR_TEST_DIAG_FEEDBACK_STALE;
  }

  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    int32_t target = setpoint->rpm_milli[index];
    int32_t measured = feedback->rpm_milli[index];
    int64_t absolute_measured = MotorTest_AbsSpeed(measured);

    if (absolute_measured > MOTOR_TEST_PID_OVERSPEED_RPM_MILLI)
    {
      flags |= (index == WHEEL_ID_LEFT)
                 ? MOTOR_TEST_DIAG_LEFT_OVERSPEED
                 : MOTOR_TEST_DIAG_RIGHT_OVERSPEED;
    }

    if (((target > 0) &&
         (measured <= -MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI)) ||
        ((target < 0) &&
         (measured >= MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI)))
    {
      flags |= (index == WHEEL_ID_LEFT)
                 ? MOTOR_TEST_DIAG_LEFT_DIRECTION
                 : MOTOR_TEST_DIAG_RIGHT_DIRECTION;
    }
  }

  return flags;
}

/**
 * @brief 把 PID 内部状态恢复到 45% 起步前馈。
 *
 * fallback 期间不用 PID。反馈恢复后再次进入闭环前，先把 PID 历史重置到较温和
 * 的 45%，避免从 90% fallback 的历史状态直接接回闭环。
 */
static void MotorTest_ResetControllerForStart(
  WheelSpeedController *controller,
  const WheelSpeedSetpoint *setpoint)
{
  if ((controller == NULL) || (setpoint == NULL))
  {
    return;
  }

  WheelSpeedController_Reset(controller);
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    int32_t start_duty = (setpoint->rpm_milli[index] >= 0)
                           ? (int32_t)MOTOR_TEST_PID_START_DUTY
                           : -(int32_t)MOTOR_TEST_PID_START_DUTY;
    IncrementalPid_Reset(&controller->pid[index], start_duty);
  }
}

/**
 * @brief 生成 90% 固定 fallback 诊断输出。
 *
 * 反馈 unavailable/invalid/stale、方向明显错误、反馈超速或 PID 更新失败时，
 * MotorTest 不退出，而是用这个输出继续验证 PWM/RZ7889/电机后级。
 */
static void MotorTest_BuildFallbackOutput(
  const WheelSpeedSetpoint *setpoint,
  const WheelSpeedFeedbackSnapshot *feedback,
  WheelSpeedControllerOutput *output)
{
  if ((setpoint == NULL) || (output == NULL))
  {
    return;
  }

  (void)memset(output, 0, sizeof(*output));
  output->feedback_valid = false;

  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    output->duty[index] = (setpoint->rpm_milli[index] >= 0)
                            ? (int16_t)MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY
                            : -(int16_t)MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY;

    if (feedback != NULL)
    {
      output->measured_rpm_milli[index] = feedback->rpm_milli[index];
      output->source[index] = feedback->source[index];
    }
  }
}

/**
 * @brief 计算疑似堵转诊断位；只报警，不自动停机。
 */
static uint32_t MotorTest_UpdateStallDiagnostics(
  uint32_t now_ms,
  const WheelSpeedControllerOutput *output,
  uint32_t stall_since_ms[WHEEL_ID_COUNT])
{
  uint32_t flags = MOTOR_TEST_DIAG_NONE;

#if MOTOR_TEST_PID_STALL_DIAGNOSTIC_ENABLED
  if ((output == NULL) || (stall_since_ms == NULL))
  {
    return flags;
  }

  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    int32_t absolute_duty = output->duty[index];
    int64_t absolute_speed =
      MotorTest_AbsSpeed(output->measured_rpm_milli[index]);
    bool suspected;

    if (absolute_duty < 0)
    {
      absolute_duty = -absolute_duty;
    }

    suspected =
      (absolute_duty >= (int32_t)MOTOR_TEST_PID_STALL_DUTY_THRESHOLD) &&
      (absolute_speed < MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI);

    if (!suspected)
    {
      stall_since_ms[index] = 0U;
      continue;
    }

    if (stall_since_ms[index] == 0U)
    {
      stall_since_ms[index] = now_ms;
    }

    if (index == WHEEL_ID_LEFT)
    {
      flags |= MOTOR_TEST_DIAG_LEFT_STALL;
      if ((uint32_t)(now_ms - stall_since_ms[index]) >=
          MOTOR_TEST_PID_STALL_TIMEOUT_MS)
      {
        flags |= MOTOR_TEST_DIAG_LEFT_STALL_PERSIST;
      }
    }
    else
    {
      flags |= MOTOR_TEST_DIAG_RIGHT_STALL;
      if ((uint32_t)(now_ms - stall_since_ms[index]) >=
          MOTOR_TEST_PID_STALL_TIMEOUT_MS)
      {
        flags |= MOTOR_TEST_DIAG_RIGHT_STALL_PERSIST;
      }
    }
  }
#else
  (void)now_ms;
  (void)output;
  (void)stall_since_ms;
#endif

  return flags;
}

/** @brief 把诊断位翻译成现场人员可以直接搜索的 WARN 文本。 */
static void MotorTest_LogDiagnosticWarnings(uint32_t flags)
{
  if ((flags & MOTOR_TEST_DIAG_FEEDBACK_UNAVAILABLE) != 0U)
  {
    MotorTest_Log("[WARN] feedback_unavailable; continue with 90%% fallback\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_FEEDBACK_INVALID) != 0U)
  {
    MotorTest_Log("[WARN] feedback_invalid_mask; continue with 90%% fallback\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_FEEDBACK_STALE) != 0U)
  {
    MotorTest_Log("[WARN] feedback_stale; continue with 90%% fallback\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_LEFT_DIRECTION) != 0U)
  {
    MotorTest_Log("[WARN] left_feedback_direction; check motor/hall direction macros; continue\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_RIGHT_DIRECTION) != 0U)
  {
    MotorTest_Log("[WARN] right_feedback_direction; check motor/hall direction macros; continue\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_LEFT_OVERSPEED) != 0U)
  {
    MotorTest_Log("[WARN] left_feedback_overspeed; diagnostic continues\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_RIGHT_OVERSPEED) != 0U)
  {
    MotorTest_Log("[WARN] right_feedback_overspeed; diagnostic continues\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_CONTROL_FALLBACK) != 0U)
  {
    MotorTest_Log(
      "[WARN] control_fallback fixed_duty=%u/10000 (90%%); continue\r\n",
      (unsigned int)MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY);
  }
  if ((flags & MOTOR_TEST_DIAG_OUTPUT_REJECTED) != 0U)
  {
    MotorTest_Log("[WARN] motor_output_rejected; inspect STATE/PWM; loop continues\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_LEFT_STALL) != 0U)
  {
    MotorTest_Log("[WARN] left_possible_stall; inspect PWM/motor/hall; continue\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_RIGHT_STALL) != 0U)
  {
    MotorTest_Log("[WARN] right_possible_stall; inspect PWM/motor/hall; continue\r\n");
  }
  if ((flags & MOTOR_TEST_DIAG_LEFT_STALL_PERSIST) != 0U)
  {
    MotorTest_Log("[WARN] left_persistent_stall over=%u ms; NO auto stop\r\n",
                  (unsigned int)MOTOR_TEST_PID_STALL_TIMEOUT_MS);
  }
  if ((flags & MOTOR_TEST_DIAG_RIGHT_STALL_PERSIST) != 0U)
  {
    MotorTest_Log("[WARN] right_persistent_stall over=%u ms; NO auto stop\r\n",
                  (unsigned int)MOTOR_TEST_PID_STALL_TIMEOUT_MS);
  }
}

/**
 * @brief 每 100 ms 成组输出 STATE + ENC + CTRL + PWM + WARN。
 */
static void MotorTest_LogRuntime(
  uint32_t now_ms,
  const WheelSpeedSetpoint *setpoint,
  const WheelSpeedControllerOutput *output,
  uint32_t diagnostic_flags,
  bool closed_loop)
{
  EncoderSnapshot encoder;

  MotorTest_LogRobotState(now_ms, "DIAG");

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
      "DIAG CTRL t=%lu mode=%s diag=0x%08lX "
      "Ltgt=%ld Lrpm=%ld Lduty=%d Rtgt=%ld Rrpm=%ld Rduty=%d feedback_ok=%u\r\n",
      (unsigned long)now_ms,
      closed_loop ? "PID" : "FALLBACK",
      (unsigned long)diagnostic_flags,
      (long)setpoint->rpm_milli[WHEEL_ID_LEFT],
      (long)output->measured_rpm_milli[WHEEL_ID_LEFT],
      (int)output->duty[WHEEL_ID_LEFT],
      (long)setpoint->rpm_milli[WHEEL_ID_RIGHT],
      (long)output->measured_rpm_milli[WHEEL_ID_RIGHT],
      (int)output->duty[WHEEL_ID_RIGHT],
      output->feedback_valid ? 1U : 0U);
  }

  MotorTest_LogPwm(now_ms, "DIAG");
  MotorTest_LogDiagnosticWarnings(diagnostic_flags);
}

/**
 * @brief RZ7889 主线：反馈正常时 PID，反馈异常时 90% fallback，持续诊断。
 * @param duration_ms 0=持续运行；非 0=到时后正常 coast。
 * @return 只有任务自身无法继续时才 false；普通运行期 WARN 不会导致 false。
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
  uint32_t stall_since_ms[WHEEL_ID_COUNT] = {0U};

  MotorTest_ResetControllerForStart(controller, &setpoint);
  diagnostic_next_log_ms = start_ms;

  MotorTest_Log(
    "[OK] motor diagnostic start target=%ld/%ld milli-rpm "
    "pid_start=%u/10000 fallback=%u/10000 limit=%u/10000\r\n",
    (long)left_target_rpm_milli,
    (long)right_target_rpm_milli,
    (unsigned int)MOTOR_TEST_PID_START_DUTY,
    (unsigned int)MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY,
    (unsigned int)MOTOR_TEST_DUTY);

  while ((duration_ms == 0U) ||
         ((uint32_t)(Platform_TimeMilliseconds() - start_ms) < duration_ms))
  {
    WheelSpeedFeedbackSnapshot feedback = {0};
    WheelSpeedControllerOutput output = {0};
    bool feedback_available;
    bool feedback_usable;
    bool closed_loop = false;
    uint32_t diagnostic_flags = MOTOR_TEST_DIAG_NONE;
    uint32_t now_ms = Platform_TimeMilliseconds();

    /* 第一步：永远先刷新霍尔。即使 Encoder 未启动，也只是得到 unavailable。 */
    MotorTest_UpdateEncoder(now_ms, false);
    feedback_available = Encoder_GetWheelSpeedFeedback(&feedback);

    if (!feedback_available)
    {
      diagnostic_flags |= MOTOR_TEST_DIAG_FEEDBACK_UNAVAILABLE;
    }
    else
    {
      diagnostic_flags |=
        MotorTest_GetFeedbackDiagnostics(&setpoint, &feedback, now_ms);
    }

    /*
     * 方向明显错误或反馈超速时不继续让 PID 追这个错误反馈，否则 PID 可能越推
     * 越大。测试仍然不停，只是切到固定 90% fallback，继续观察硬件链路。
     */
    feedback_usable = feedback_available &&
      ((diagnostic_flags &
        (MOTOR_TEST_DIAG_FEEDBACK_INVALID |
         MOTOR_TEST_DIAG_FEEDBACK_STALE |
         MOTOR_TEST_DIAG_LEFT_DIRECTION |
         MOTOR_TEST_DIAG_RIGHT_DIRECTION |
         MOTOR_TEST_DIAG_LEFT_OVERSPEED |
         MOTOR_TEST_DIAG_RIGHT_OVERSPEED)) == 0U);

    if (feedback_usable &&
        WheelSpeedController_Update(controller,
                                    &setpoint,
                                    &feedback,
                                    now_ms,
                                    &output))
    {
      closed_loop = true;
    }
    else
    {
      diagnostic_flags |= MOTOR_TEST_DIAG_CONTROL_FALLBACK;
      MotorTest_BuildFallbackOutput(&setpoint,
                                    feedback_available ? &feedback : NULL,
                                    &output);
      MotorTest_ResetControllerForStart(controller, &setpoint);
    }

    /*
     * 每个 10 ms 周期刷新命令时间，防止 RobotState 因测试任务自身超时。
     * 如果 MotorOutput 仍拒绝，本周期只记 WARN；循环继续，下一周期继续观察。
     */
    RobotState_NotifyCommand(now_ms);
    if (!MotorOutput_SetDuty(output.duty[WHEEL_ID_LEFT],
                             output.duty[WHEEL_ID_RIGHT],
                             now_ms))
    {
      diagnostic_flags |= MOTOR_TEST_DIAG_OUTPUT_REJECTED;
    }

    diagnostic_flags |=
      MotorTest_UpdateStallDiagnostics(now_ms, &output, stall_since_ms);

    if ((int32_t)(now_ms - diagnostic_next_log_ms) >= 0)
    {
      MotorTest_LogRuntime(now_ms,
                           &setpoint,
                           &output,
                           diagnostic_flags,
                           closed_loop);
      diagnostic_next_log_ms = now_ms + MOTOR_TEST_ENCODER_LOG_PERIOD_MS;
    }

    if (osDelay(Platform_MillisecondsToKernelTicks(
                  MOTOR_TEST_REFRESH_PERIOD_MS)) != osOK)
    {
      MotorTest_Log("[FATAL] PID diagnostic delay_failed; task cannot continue\r\n");
      MotorOutput_Coast();
      return false;
    }
  }

  MotorOutput_Coast();
  return true;
}

#endif /* MOTOR_TEST_RZ7889 */

/**
 * @brief 执行 MotorTest。
 *
 * 对 RZ7889 主线来说，普通运行期异常不会让这里返回 false。即使第一次请求
 * RobotState enable 失败，也会打印 STATE 并继续进入循环，让现场看到
 * motor_output_rejected + PWM 实际值，而不是程序静默退出。
 */
bool MotorTest_RunBlocking(const MotorTestConfig *config)
{
  uint32_t now_ms;
  bool sequence_ok;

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

  if (!MotorTest_ConfigValid(config))
  {
    MotorTest_Log(
      "[FATAL] config_invalid duty=%u target=%ld segment=%lu settle=%lu\r\n",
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
    MotorTest_LogRobotState(now_ms, "[WARN]");
#endif
    MotorTest_Log(
      "[WARN] motion enable rejected; diagnostic loop will continue and show STATE/PWM\r\n");
  }
#if defined(MOTOR_TEST_RZ7889)
  else
  {
    MotorTest_LogRobotState(now_ms, "[OK]");
  }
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
    MotorTest_Log("[FATAL] WheelSpeedController_Init failed\r\n");
    MotorOutput_Coast();
    return false;
  }

  MotorTest_Log(
    "[OK] WheelSpeedController initialized kp=%ld ki=%ld kd=%ld "
    "timeout=%u ms output_limit=%u/10000\r\n",
    (long)MOTOR_TEST_PID_KP,
    (long)MOTOR_TEST_PID_KI,
    (long)MOTOR_TEST_PID_KD,
    (unsigned int)MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS,
    (unsigned int)config->duty);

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
    return false;
  }

  MotorOutput_Coast();
  RobotState_RequestDisable();
  return true;
}
