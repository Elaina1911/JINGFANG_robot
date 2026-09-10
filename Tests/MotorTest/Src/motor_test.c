/**
 * @file motor_test.c
 * @brief RZ7889/AB 霍尔电机实机测试、在线 PID 调参和精简遥测。
 *
 * 这个文件只服务于 Tests/MotorTest，不进入正式产品固件。设计目标不是“发现
 * 一点异常就自动停机”，而是尽量把现场信息持续暴露出来，方便测试人员判断：
 *
 * 1. AB 霍尔有没有真实边沿、计数和速度；
 * 2. PID 或 fallback 到底请求了多少 duty；
 * 3. 通过 USART3 在线修改目标轮速和 PID 参数。
 *
 * 运行期的方向反、反馈超速、反馈暂不可用、疑似堵转、MotorOutput 某周期拒绝
 * 等诊断项不会自动结束测试。周期日志只保留速度、霍尔计数/相位、PID 输出和
 * 诊断位，避免重复打印状态机、PWM 寄存器和同一告警文本。只有测试任务自身
 * 已经无法可靠继续时才返回 false。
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
#include "platform_uart_dma_rx.h"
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
/** USART3 文本命令最大长度（不含结尾 NUL）。 */
#define MOTOR_TEST_COMMAND_MAX_LENGTH       95U
/** 单个 10 ms 周期最多读取的串口字节数，避免连续输入挤占控制周期。 */
#define MOTOR_TEST_COMMAND_MAX_BYTES_PER_CYCLE 64U
/** 文本命令 DMA 环容量；必须为 2 的幂且足以容纳多条连续命令。 */
#define MOTOR_TEST_COMMAND_RX_BUFFER_SIZE      256U
#define MOTOR_TEST_COMMAND_RX_SIGNAL_DATA       (1UL << 0)
#define MOTOR_TEST_COMMAND_RX_SIGNAL_ERROR      (1UL << 1)
/** VOFA+ JustFloat 输出频率和固定帧布局：4 个 float32 + 0x7F800000 帧尾。 */
#define MOTOR_TEST_VOFA_PERIOD_MS                 20U
#define MOTOR_TEST_VOFA_CHANNEL_COUNT              4U
#define MOTOR_TEST_VOFA_FRAME_SIZE                20U
/** 在线目标轮速绝对值上限，单位 rpm。 */
#define MOTOR_TEST_COMMAND_MAX_ABS_RPM      100L
/** 在线 PID 原始增益上限；实际增益为原始值除以 10000。 */
#define MOTOR_TEST_COMMAND_MAX_PID_GAIN  100000L

/** 编码器独立日志的下一次输出时间；主要供 settle/TB6612 路径使用。 */
static uint32_t encoder_next_log_ms;

#if defined(MOTOR_TEST_RZ7889)
/** 运行期 PID/HALL 精简遥测下一次输出时间。 */
static uint32_t diagnostic_next_log_ms;
static uint32_t vofa_next_output_ms;
/** true 时 USART3 TX 只发送 JustFloat，禁止文本污染波形。 */
static bool motor_test_vofa_enabled;

/** USART3 RX DMA 缓冲放入不可缓存 RAM_D2，避免 H7 D-cache 读到旧数据。 */
#if defined(__GNUC__)
__attribute__((section(".dma_buffer.motor_test_rx"), aligned(32)))
#endif
static uint8_t motor_test_command_rx_buffer[MOTOR_TEST_COMMAND_RX_BUFFER_SIZE];

/** 文本控制台独占的 USART3 circular DMA 接收实例。 */
static PlatformUartDmaRx motor_test_command_rx;

/**
 * @brief USART3 行命令接收状态。
 *
 * DMA 中断只推进生产游标，命令仍在控制任务中消费并立即执行，不跨任务共享。
 * 当一行超过缓冲区时进入丢弃状态，直到收到换行再报告一次错误。
 */
typedef struct
{
  char line[MOTOR_TEST_COMMAND_MAX_LENGTH + 1U];
  uint32_t length;
  bool discarding;
} MotorTestConsole;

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

#if defined(MOTOR_TEST_RZ7889)
  if (motor_test_vofa_enabled)
  {
    return;
  }
#endif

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
  return (config->target_rpm_milli >= 0) &&
         (config->target_rpm_milli <=
          MOTOR_TEST_PID_OVERSPEED_RPM_MILLI) &&
         (MOTOR_TEST_PID_START_DUTY <= config->duty);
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
 * @brief 按当前目标方向恢复 PID 起步前馈；零速目标保持零输出。
 *
 * fallback 期间不用 PID。反馈恢复后再次进入闭环前，先把 PID 历史重置到较温和
 * 的 45%，避免从异常反馈期间的控制器历史状态直接接回闭环。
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
    int32_t start_duty = 0;

    if (setpoint->rpm_milli[index] > 0)
    {
      start_duty = (int32_t)MOTOR_TEST_PID_START_DUTY;
    }
    else if (setpoint->rpm_milli[index] < 0)
    {
      start_duty = -(int32_t)MOTOR_TEST_PID_START_DUTY;
    }
    IncrementalPid_Reset(&controller->pid[index], start_duty);
  }
}

/** @brief 启动 USART3 ReceiveToIdle circular DMA 文本接收环。 */
static bool MotorTestConsole_Start(void)
{
  if (!PlatformUartDmaRx_Init(&motor_test_command_rx,
                              &huart3,
                              motor_test_command_rx_buffer,
                              MOTOR_TEST_COMMAND_RX_BUFFER_SIZE,
                              MOTOR_TEST_COMMAND_RX_SIGNAL_DATA,
                              MOTOR_TEST_COMMAND_RX_SIGNAL_ERROR))
  {
    return false;
  }

  return PlatformUartDmaRx_Start(&motor_test_command_rx, osThreadGetId());
}

/** @brief 从 USART3 DMA 环消费一个字节，不阻塞控制任务。 */
static bool MotorTestConsole_ReadByte(uint8_t *byte)
{
  if ((byte == NULL) ||
      !PlatformUartDmaRx_Peek(&motor_test_command_rx, 0U, byte))
  {
    return false;
  }

  return PlatformUartDmaRx_Consume(&motor_test_command_rx, 1U);
}

/** @brief 输出当前双轮目标和两路共用的 PID 原始增益。 */
static void MotorTestConsole_Show(const WheelSpeedController *controller,
                                  const WheelSpeedSetpoint *setpoint)
{
  if ((controller == NULL) || (setpoint == NULL))
  {
    return;
  }

  MotorTest_Log(
    "CFG speed_rpm=%ld/%ld pid_raw=%ld/%ld/%ld gain_scale=10000\r\n",
    (long)(setpoint->rpm_milli[WHEEL_ID_LEFT] / 1000),
    (long)(setpoint->rpm_milli[WHEEL_ID_RIGHT] / 1000),
    (long)controller->config.pid[WHEEL_ID_LEFT].kp,
    (long)controller->config.pid[WHEEL_ID_LEFT].ki,
    (long)controller->config.pid[WHEEL_ID_LEFT].kd);
}

/** @brief 输出紧凑命令帮助；命令均在回车或换行后生效。 */
static void MotorTestConsole_Help(void)
{
  MotorTest_Log(
    "CMD speed <rpm> | speed <left_rpm> <right_rpm> | "
    "pid <kp> <ki> <kd> | vofa on | vofa off | stop | show | help\r\n"
    "RANGE speed=-100..100 rpm, pid_raw=0..100000, actual_gain=raw/10000\r\n");
}

/**
 * @brief 修改双轮 PID 参数并原子式重新初始化控制器运行状态。
 *
 * 新配置先在局部副本中校验。WheelSpeedController_Init 只有全部有效时才提交，
 * 因此非法命令不会留下单轮已更新、另一轮未更新的半配置状态。
 */
static bool MotorTestConsole_ApplyPid(WheelSpeedController *controller,
                                      const WheelSpeedSetpoint *setpoint,
                                      long kp,
                                      long ki,
                                      long kd)
{
  WheelSpeedControllerConfig config;

  if ((controller == NULL) || (setpoint == NULL) ||
      (kp < 0L) || (kp > MOTOR_TEST_COMMAND_MAX_PID_GAIN) ||
      (ki < 0L) || (ki > MOTOR_TEST_COMMAND_MAX_PID_GAIN) ||
      (kd < 0L) || (kd > MOTOR_TEST_COMMAND_MAX_PID_GAIN))
  {
    return false;
  }

  config = controller->config;
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    config.pid[index].kp = (int32_t)kp;
    config.pid[index].ki = (int32_t)ki;
    config.pid[index].kd = (int32_t)kd;
  }

  if (!WheelSpeedController_Init(controller, &config))
  {
    return false;
  }

  MotorTest_ResetControllerForStart(controller, setpoint);
  return true;
}

/**
 * @brief 解析并执行一行 USART3 命令。
 *
 * speed 支持单值（双轮同速）和双值（左右轮独立）两种格式；pid 的参数采用
 * 控制器原始定点单位。任何带多余字段、越界值或非整数参数的命令均不生效。
 */
static void MotorTestConsole_Execute(char *line,
                                     WheelSpeedController *controller,
                                     WheelSpeedSetpoint *setpoint)
{
  char *command = line;
  char *end;
  char extra;
  long first;
  long second;
  long third;
  int parsed;

  if ((line == NULL) || (controller == NULL) || (setpoint == NULL))
  {
    return;
  }

  while ((*command == ' ') || (*command == '\t'))
  {
    ++command;
  }
  end = command + strlen(command);
  while ((end > command) && ((end[-1] == ' ') || (end[-1] == '\t')))
  {
    --end;
  }
  *end = '\0';

  for (char *cursor = command; *cursor != '\0'; ++cursor)
  {
    if ((*cursor >= 'A') && (*cursor <= 'Z'))
    {
      *cursor = (char)(*cursor - 'A' + 'a');
    }
  }

  if (*command == '\0')
  {
    return;
  }

  if (strcmp(command, "vofa on") == 0)
  {
    MotorTest_Log(
      "OK vofa=on protocol=JustFloat rate_hz=50 channels=left_target,left_actual,right_target,right_actual\r\n");
    vofa_next_output_ms = Platform_TimeMilliseconds();
    motor_test_vofa_enabled = true;
    return;
  }
  if (strcmp(command, "vofa off") == 0)
  {
    motor_test_vofa_enabled = false;
    MotorTest_Log("OK vofa=off\r\n");
    return;
  }

  if ((strcmp(command, "help") == 0) || (strcmp(command, "?") == 0))
  {
    MotorTestConsole_Help();
    return;
  }
  if (strcmp(command, "show") == 0)
  {
    MotorTestConsole_Show(controller, setpoint);
    return;
  }
  if (strcmp(command, "stop") == 0)
  {
    setpoint->rpm_milli[WHEEL_ID_LEFT] = 0;
    setpoint->rpm_milli[WHEEL_ID_RIGHT] = 0;
    MotorTest_ResetControllerForStart(controller, setpoint);
    MotorTest_Log("OK speed_rpm=0/0\r\n");
    return;
  }

  if ((strncmp(command, "speed", 5U) == 0) &&
      ((command[5] == ' ') || (command[5] == '\t')))
  {
    parsed = sscanf(command, "speed %ld %ld %c",
                    &first, &second, &extra);
    if (parsed == 1)
    {
      int single_parsed = sscanf(command, "speed %ld %c", &first, &extra);

      if (single_parsed == 1)
      {
        second = first;
      }
      else
      {
        parsed = -1;
      }
    }

    if ((parsed != 1) && (parsed != 2))
    {
      MotorTest_Log("ERR usage: speed <rpm> | speed <left_rpm> <right_rpm>\r\n");
      return;
    }
    if ((first < -MOTOR_TEST_COMMAND_MAX_ABS_RPM) ||
        (first > MOTOR_TEST_COMMAND_MAX_ABS_RPM) ||
        (second < -MOTOR_TEST_COMMAND_MAX_ABS_RPM) ||
        (second > MOTOR_TEST_COMMAND_MAX_ABS_RPM))
    {
      MotorTest_Log("ERR speed range is -100..100 rpm\r\n");
      return;
    }

    setpoint->rpm_milli[WHEEL_ID_LEFT] = (int32_t)(first * 1000L);
    setpoint->rpm_milli[WHEEL_ID_RIGHT] = (int32_t)(second * 1000L);
    MotorTest_ResetControllerForStart(controller, setpoint);
    MotorTest_Log("OK speed_rpm=%ld/%ld\r\n", first, second);
    return;
  }

  if ((strncmp(command, "pid", 3U) == 0) &&
      ((command[3] == ' ') || (command[3] == '\t')))
  {
    parsed = sscanf(command, "pid %ld %ld %ld %c",
                    &first, &second, &third, &extra);
    if (parsed != 3)
    {
      MotorTest_Log("ERR usage: pid <kp> <ki> <kd>\r\n");
      return;
    }
    if (!MotorTestConsole_ApplyPid(controller, setpoint,
                                   first, second, third))
    {
      MotorTest_Log("ERR pid range is 0..100000\r\n");
      return;
    }

    MotorTest_Log("OK pid_raw=%ld/%ld/%ld gain_scale=10000\r\n",
                  first, second, third);
    return;
  }

  MotorTest_Log("ERR unknown command; send help\r\n");
}

/**
 * @brief 在每个控制周期内限量抽取 USART3 字节并组装回车结束的命令行。
 */
static void MotorTestConsole_Poll(MotorTestConsole *console,
                                  WheelSpeedController *controller,
                                  WheelSpeedSetpoint *setpoint)
{
  size_t dropped_bytes = 0U;
  uint32_t processed = 0U;
  uint32_t errors;
  uint8_t byte;

  if ((console == NULL) || (controller == NULL) || (setpoint == NULL))
  {
    return;
  }

  errors = PlatformUartDmaRx_TakeErrors(&motor_test_command_rx);
  if (PlatformUartDmaRx_ErrorRequiresRecovery(errors))
  {
    console->length = 0U;
    console->discarding = false;
    if (!PlatformUartDmaRx_Recover(&motor_test_command_rx))
    {
      /* RX 已无法接收 vofa off，主动退出二进制模式后暴露致命诊断。 */
      motor_test_vofa_enabled = false;
      MotorTest_Log("ERR uart_rx_recover_failed errors=0x%08lX\r\n",
                    (unsigned long)errors);
      return;
    }
    MotorTest_Log("WARN uart_rx_recovered errors=0x%08lX\r\n",
                  (unsigned long)errors);
  }

  if (PlatformUartDmaRx_TrimOverrun(&motor_test_command_rx, &dropped_bytes))
  {
    size_t remaining = PlatformUartDmaRx_Available(&motor_test_command_rx);

    /* 覆盖后不解析残缺行，清空当前快照，等待下一条完整命令。 */
    (void)PlatformUartDmaRx_Consume(&motor_test_command_rx, remaining);
    console->length = 0U;
    console->discarding = false;
    MotorTest_Log("ERR uart_rx_overrun dropped=%lu\r\n",
                  (unsigned long)dropped_bytes);
    return;
  }

  while ((processed < MOTOR_TEST_COMMAND_MAX_BYTES_PER_CYCLE) &&
         MotorTestConsole_ReadByte(&byte))
  {
    ++processed;

    if ((byte == '\r') || (byte == '\n'))
    {
      if (console->discarding)
      {
        MotorTest_Log("ERR command too long\r\n");
      }
      else if (console->length != 0U)
      {
        console->line[console->length] = '\0';
        MotorTestConsole_Execute(console->line, controller, setpoint);
      }
      console->length = 0U;
      console->discarding = false;
      continue;
    }

    if ((byte == 0x08U) || (byte == 0x7FU))
    {
      if (!console->discarding && (console->length != 0U))
      {
        --console->length;
      }
      continue;
    }

    if ((byte < 0x20U) || (byte > 0x7EU) || console->discarding)
    {
      continue;
    }

    if (console->length >= MOTOR_TEST_COMMAND_MAX_LENGTH)
    {
      console->length = 0U;
      console->discarding = true;
      continue;
    }
    console->line[console->length++] = (char)byte;
  }
}

/**
 * @brief 生成反馈异常时的安全 fallback 输出，当前配置为零占空比。
 *
 * 反馈 unavailable/invalid/stale、方向明显错误、反馈超速或 PID 更新失败时，
 * MotorTest 不退出，但将输出安全归零并继续保留反馈与控制诊断。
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
    if (setpoint->rpm_milli[index] > 0)
    {
      output->duty[index] = (int16_t)MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY;
    }
    else if (setpoint->rpm_milli[index] < 0)
    {
      output->duty[index] = -(int16_t)MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY;
    }
    else
    {
      output->duty[index] = 0;
    }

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

/**
 * @brief 周期输出一行 PID、速度和 AB 霍尔关键数据。
 *
 * 不再重复打印 RobotState、PWM 寄存器和逐条 WARN。诊断异常统一保留在 diag
 * 位图中，既能判断当前是否 fallback，也不会淹没调参所需的速度曲线。
 */
static void MotorTest_LogRuntime(
  uint32_t now_ms,
  const WheelSpeedSetpoint *setpoint,
  const WheelSpeedControllerOutput *output,
  uint32_t diagnostic_flags,
  bool closed_loop)
{
  EncoderSnapshot encoder;
  const char *mode;

  if ((setpoint != NULL) &&
      (setpoint->rpm_milli[WHEEL_ID_LEFT] == 0) &&
      (setpoint->rpm_milli[WHEEL_ID_RIGHT] == 0))
  {
    mode = "STOP";
  }
  else
  {
    mode = closed_loop ? "PID" : "FALLBACK";
  }

  if ((setpoint != NULL) && (output != NULL) &&
      Encoder_GetSnapshot(&encoder))
  {
    MotorTest_Log(
      "PID t=%lu mode=%s target_rpm_milli=%ld/%ld rpm_milli=%ld/%ld "
      "duty=%d/%d hall=L[ab=%u cnt=%ld edge=%lu bad=%lu] "
      "R[ab=%u cnt=%ld edge=%lu bad=%lu] diag=0x%08lX\r\n",
      (unsigned long)now_ms,
      mode,
      (long)setpoint->rpm_milli[WHEEL_ID_LEFT],
      (long)setpoint->rpm_milli[WHEEL_ID_RIGHT],
      (long)output->measured_rpm_milli[WHEEL_ID_LEFT],
      (long)output->measured_rpm_milli[WHEEL_ID_RIGHT],
      (int)output->duty[WHEEL_ID_LEFT],
      (int)output->duty[WHEEL_ID_RIGHT],
      (unsigned int)encoder.phase_state[WHEEL_ID_LEFT],
      (long)encoder.count[WHEEL_ID_LEFT],
      (unsigned long)encoder.edge_count[WHEEL_ID_LEFT],
      (unsigned long)encoder.invalid_transition_count[WHEEL_ID_LEFT],
      (unsigned int)encoder.phase_state[WHEEL_ID_RIGHT],
      (long)encoder.count[WHEEL_ID_RIGHT],
      (unsigned long)encoder.edge_count[WHEEL_ID_RIGHT],
      (unsigned long)encoder.invalid_transition_count[WHEEL_ID_RIGHT],
      (unsigned long)diagnostic_flags);
  }
  else if ((setpoint != NULL) && (output != NULL))
  {
    MotorTest_Log(
      "PID t=%lu mode=%s target_rpm_milli=%ld/%ld rpm_milli=%ld/%ld "
      "duty=%d/%d hall=unavailable diag=0x%08lX\r\n",
      (unsigned long)now_ms,
      mode,
      (long)setpoint->rpm_milli[WHEEL_ID_LEFT],
      (long)setpoint->rpm_milli[WHEEL_ID_RIGHT],
      (long)output->measured_rpm_milli[WHEEL_ID_LEFT],
      (long)output->measured_rpm_milli[WHEEL_ID_RIGHT],
      (int)output->duty[WHEEL_ID_LEFT],
      (int)output->duty[WHEEL_ID_RIGHT],
      (unsigned long)diagnostic_flags);
  }
}

/**
 * @brief 输出 VOFA+ JustFloat 四通道波形，通道顺序固定且单位均为 rpm。
 *
 * JustFloat 使用小端 float32，最后追加字节 `00 00 80 7F`。STM32H723 为
 * little-endian，因此通过 memcpy 明确组帧，避免结构体填充和别名问题。
 */
static void MotorTestVofa_Send(const WheelSpeedSetpoint *setpoint,
                               const WheelSpeedControllerOutput *output)
{
  uint8_t frame[MOTOR_TEST_VOFA_FRAME_SIZE];
  float channels[MOTOR_TEST_VOFA_CHANNEL_COUNT];
  static const uint8_t tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};

  if ((setpoint == NULL) || (output == NULL))
  {
    return;
  }

  channels[0] = (float)setpoint->rpm_milli[WHEEL_ID_LEFT] / 1000.0F;
  channels[1] = (float)output->measured_rpm_milli[WHEEL_ID_LEFT] / 1000.0F;
  channels[2] = (float)setpoint->rpm_milli[WHEEL_ID_RIGHT] / 1000.0F;
  channels[3] = (float)output->measured_rpm_milli[WHEEL_ID_RIGHT] / 1000.0F;
  (void)memcpy(frame, channels, sizeof(channels));
  (void)memcpy(&frame[sizeof(channels)], tail, sizeof(tail));
  (void)HAL_UART_Transmit(&huart3, frame, sizeof(frame),
                          MOTOR_TEST_UART_TIMEOUT_MS);
}

/**
 * @brief RZ7889 主线：反馈正常时 PID，反馈异常时零输出并持续诊断。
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
  MotorTestConsole console = {0};
  uint32_t start_ms = Platform_TimeMilliseconds();
  uint32_t stall_since_ms[WHEEL_ID_COUNT] = {0U};

  MotorTest_ResetControllerForStart(controller, &setpoint);
  diagnostic_next_log_ms = start_ms;
  vofa_next_output_ms = start_ms;
  motor_test_vofa_enabled = false;

  MotorTest_Log(
    "[OK] motor PID start target=%ld/%ld milli-rpm "
    "pid_start=%u/10000 fallback=%u/10000 limit=%u/10000\r\n",
    (long)left_target_rpm_milli,
    (long)right_target_rpm_milli,
    (unsigned int)MOTOR_TEST_PID_START_DUTY,
    (unsigned int)MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY,
    (unsigned int)MOTOR_TEST_DUTY);
  MotorTestConsole_Help();
  MotorTestConsole_Show(controller, &setpoint);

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

    /* 命令与控制更新在同一任务串行执行，调参生效时不会产生并发半配置。 */
    MotorTestConsole_Poll(&console, controller, &setpoint);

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
     * 越大。测试仍然不停，但切换到零输出 fallback 并继续观察反馈诊断。
     */
    feedback_usable = feedback_available &&
      ((diagnostic_flags &
        (MOTOR_TEST_DIAG_FEEDBACK_INVALID |
         MOTOR_TEST_DIAG_FEEDBACK_STALE |
         MOTOR_TEST_DIAG_LEFT_DIRECTION |
         MOTOR_TEST_DIAG_RIGHT_DIRECTION |
         MOTOR_TEST_DIAG_LEFT_OVERSPEED |
         MOTOR_TEST_DIAG_RIGHT_OVERSPEED)) == 0U);

    if ((setpoint.rpm_milli[WHEEL_ID_LEFT] == 0) &&
        (setpoint.rpm_milli[WHEEL_ID_RIGHT] == 0))
    {
      /* stop 是明确的滑行停机命令，不允许 PID 或 fallback 再产生反向占空比。 */
      MotorTest_BuildFallbackOutput(&setpoint,
                                    feedback_available ? &feedback : NULL,
                                    &output);
    }
    else if (feedback_usable &&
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

    if (motor_test_vofa_enabled &&
        ((int32_t)(now_ms - vofa_next_output_ms) >= 0))
    {
      MotorTestVofa_Send(&setpoint, &output);
      vofa_next_output_ms = now_ms + MOTOR_TEST_VOFA_PERIOD_MS;
    }
    else if (!motor_test_vofa_enabled &&
             ((int32_t)(now_ms - diagnostic_next_log_ms) >= 0))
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

  if (!MotorTestConsole_Start())
  {
    MotorTest_Log("[FATAL] USART3 command DMA start failed\r\n");
    MotorOutput_Coast();
    return false;
  }
  MotorTest_Log("[OK] USART3 command DMA ready, rx_buffer=%u\r\n",
                (unsigned int)MOTOR_TEST_COMMAND_RX_BUFFER_SIZE);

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
