/**
 * @file imu.c
 * @brief USART2 高速 Hiwonder IMU 服务。
 *
 * IMU 已由上位机固定配置为 921600 baud；固件只在该波特率发送运行时报告配置，
 * 不再切换到临时波特率或执行自动配置。默认报告为 250 Hz
 * （RETURNRATE=0x00）、RETURNSET=0x1F 全量。任务只发布带时间戳的 latest snapshot，
 * 控制与遥测层不直接接触串口帧。
 */
#include "imu.h"

#include <stdatomic.h>
#include <string.h>

#include "main.h"
#include "cmsis_os2.h"
#include "platform.h"
#include "platform_uart_imu.h"
#include "robot_state.h"

#define IMU_TASK_STACK_SIZE  2048U
#define IMU_FIXED_BAUDRATE   921600U
#define IMU_SNAPSHOT_SLOT_COUNT 2U
#define IMU_SNAPSHOT_READ_RETRIES 3U

static const ImuConfig imu_default_config = {
    .target_baudrate = 921600U,
    .boot_probe_ms = 300U,
    .retry_delay_ms = 1000U,
    .sample_timeout_ms = 100U,
    .command_timeout_ms = 20U,
    .report_flags = 0x1FU,
    .return_rate_code = 0x00U};

typedef struct
{
  /** 运行时复制的固定 921600 波特率和报告节拍配置。 */
  ImuConfig config;
  /** Hiwonder 字节流解析器；只在 IMU 任务上下文消费 DMA ring。 */
  HiwonderImuParser parser;
  /** 解析回调正在逐帧更新的工作快照。 */
  ImuSnapshot working_snapshot;
  /** 写者只更新非活动槽，发布后通过 published_slot 原子切换。 */
  ImuSnapshot published_snapshot[IMU_SNAPSHOT_SLOT_COUNT];
  /** 当前可读快照槽，取 0 或 1。 */
  _Atomic uint32_t published_slot;
  /** 读者固定槽位期间的引用数，防止写者复用仍在复制的旧槽。 */
  _Atomic uint32_t snapshot_readers[IMU_SNAPSHOT_SLOT_COUNT];
  /** parser、UART 错误、overrun 和运行时配置统计。 */
  ImuStats stats;
  /** 唯一消费 USART2 DMA ring 的 IMU 任务句柄。 */
  osThreadId_t task;
  /** 最近一帧合法报告的本地时间，单位 ms。 */
  uint32_t last_report_ms;
  /** 服务已创建并完成必要平台绑定。 */
  bool started;
  /** 当前仍处于启动探测窗口，尚未确认首个报告帧。 */
  bool booting;
  /** 是否已经收到至少一帧合法报告，用于在线判定。 */
  bool have_report_frame;
  /** 本次启动是否已经发送过一次运行时报告配置。 */
  bool runtime_config_sent;
} ImuContext;

typedef struct
{
  /** 当前处理帧对应的本地 tick，单位 ms。 */
  uint32_t now_ms;
  /** 本次 parser 调用期间是否至少收到一帧报告。 */
  bool report_frame_seen;
} ImuFrameContext;

/** IMU 服务全局上下文；仅由 IMU 任务更新，快照通过 mutex 发布。 */
static ImuContext imu_context;

/** @brief 将 USART2 DMA 接收适配成 Hiwonder parser 的 available 回调。 */
static size_t Imu_SourceAvailable(void *context)
{
  (void)context;
  return PlatformUartImu_Available();
}

/** @brief 只读查看 IMU ring 指定偏移，不推进消费者游标。 */
static bool Imu_SourcePeek(void *context, size_t offset, uint8_t *value)
{
  (void)context;
  return PlatformUartImu_Peek(offset, value);
}

/** @brief 将 USART2 DMA 跨环区间包装为最多两个无拷贝 IMU span。 */
static bool Imu_SourceGetSpans(void *context, size_t offset, size_t length,
                               HiwonderImuByteSpan spans[2],
                               size_t *span_count)
{
  const uint8_t *first;
  const uint8_t *second;
  size_t first_length;
  size_t second_length;

  (void)context;
  if ((spans == NULL) || (span_count == NULL) ||
      !PlatformUartImu_GetSpans(offset, length, &first, &first_length,
                                &second, &second_length))
  {
    return false;
  }

  spans[0].data = first;
  spans[0].length = first_length;
  if (second_length == 0U)
  {
    spans[1].data = NULL;
    spans[1].length = 0U;
    *span_count = 1U;
  }
  else
  {
    spans[1].data = second;
    spans[1].length = second_length;
    *span_count = 2U;
  }

  return true;
}

/** @brief 提交 IMU parser 已处理的帧字节。 */
static bool Imu_SourceConsume(void *context, size_t length)
{
  (void)context;
  return PlatformUartImu_Consume(length);
}

/**
 * @brief 把工作快照发布到无锁双缓冲的非活动槽。
 *
 * 读者通过引用计数固定当前槽。若非活动槽仍被一个被抢占的读者占用，本次发布
 * 直接跳过；下一帧会再次尝试，不能为了发布 latest snapshot 阻塞 250 Hz IMU 任务。
 */
static void Imu_PublishSnapshot(void)
{
  uint32_t active_slot = atomic_load_explicit(&imu_context.published_slot,
                                               memory_order_acquire);
  uint32_t next_slot = active_slot ^ UINT32_C(0x1);

  if (atomic_load_explicit(&imu_context.snapshot_readers[next_slot],
                           memory_order_acquire) != 0U)
  {
    return;
  }

  imu_context.published_snapshot[next_slot] = imu_context.working_snapshot;
  atomic_store_explicit(&imu_context.published_slot, next_slot,
                        memory_order_release);
}

/** @brief 在任务上下文以有限超时发送一条配置帧；不用于高频上报。 */
static bool Imu_SendFrame(const uint8_t *frame, size_t frame_length)
{
  return PlatformUartImu_Transmit(frame, frame_length,
                                  imu_context.config.command_timeout_ms);
}

/** @brief 编码并发送一个单字节 IMU 配置命令。 */
static bool Imu_SendConfigU8(uint8_t command_id, uint8_t value)
{
  uint8_t frame[8];
  size_t frame_length = 0U;

  if (!HiwonderImu_BuildConfigFrame(command_id, &value, 1U, false, frame,
                                    sizeof(frame), &frame_length))
  {
    return false;
  }

  return Imu_SendFrame(frame, frame_length);
}

/** @brief 在固定 921600 波特率下写入运行时报告开关、集合和 250 Hz 频率。 */
static bool Imu_SendRuntimeConfig(void)
{
  bool ok = true;

  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_REPORTCTRL, 0x01U);
  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_RETURNSET,
                              imu_context.config.report_flags);
  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_RETURNRATE,
                              imu_context.config.return_rate_code);
  return ok;
}

/**
 * @brief 同步处理一个合法报告帧并合并到工作快照。
 * @note 不同 ID 只更新自己的字段和 frame_mask，保留其他最近有效字段。
 */
static void Imu_HandleFrame(const HiwonderImuFrameView *frame, void *context)
{
  ImuFrameContext *frame_context = (ImuFrameContext *)context;

  if ((frame == NULL) || (frame_context == NULL))
  {
    return;
  }

  if (frame->frame_type == HIWONDER_IMU_FRAME_TYPE_REPORT)
  {
    if (HiwonderImu_DecodeReportFrame(&imu_context.parser, frame,
                                      &imu_context.working_snapshot))
    {
      imu_context.working_snapshot.sample_time_ms = frame_context->now_ms;
      imu_context.working_snapshot.sequence++;
      imu_context.last_report_ms = frame_context->now_ms;
      imu_context.have_report_frame = true;
      frame_context->report_frame_seen = true;
      RobotState_ClearFaults(ROBOT_FAULT_IMU_SENSOR);
    }
  }
}

/** @brief 确保 USART2 DMA 已启动；失败由任务周期重试并置 IMU 故障。 */
static bool Imu_EnsureTaskRunning(void)
{
  if (imu_context.started)
  {
    return true;
  }

  if (!PlatformUartImu_Start(imu_context.task))
  {
    return false;
  }

  imu_context.started = true;
  imu_context.booting = true;
  imu_context.last_report_ms = 0U;
  return true;
}

/** @brief 清除解析器、快照和服务统计，保留已创建的 mutex/task 句柄。 */
static void Imu_ResetState(void)
{
  (void)memset(&imu_context.parser, 0, sizeof(imu_context.parser));
  (void)memset(&imu_context.working_snapshot, 0,
               sizeof(imu_context.working_snapshot));
  (void)memset(&imu_context.published_snapshot, 0,
               sizeof(imu_context.published_snapshot));
  atomic_store_explicit(&imu_context.published_slot, 0U,
                        memory_order_relaxed);
  for (uint32_t slot = 0U; slot < IMU_SNAPSHOT_SLOT_COUNT; ++slot)
  {
    atomic_store_explicit(&imu_context.snapshot_readers[slot], 0U,
                          memory_order_relaxed);
  }
  (void)memset(&imu_context.stats, 0, sizeof(imu_context.stats));
  HiwonderImuParser_Init(&imu_context.parser);
}

/**
 * @brief IMU 服务任务：处理 DMA 事件、超时、UART 恢复和固定波特率配置。
 *
 * 正常收包由 parser 直接消费 ring；overrun 先丢弃已覆盖字节并置故障。连续
 * sample_timeout_ms 没有报告则置 ROBOT_FAULT_IMU_SENSOR；UART ORE/DMA 错误
 * 恢复失败会停止实例，等待 retry_delay_ms 后重新启动。
 */
static void Imu_Task(void *argument)
{
  /** 将 USART2 DMA ring 的 peek/span/consume 操作适配给协议解析器。 */
  HiwonderImuByteSource source = {
      .context = NULL,
      .available = Imu_SourceAvailable,
      .peek = Imu_SourcePeek,
      .get_spans = Imu_SourceGetSpans,
      .consume = Imu_SourceConsume};

  (void)argument;

  for (;;)
  {
    /** 本次等待换算后的 RTOS tick 数。 */
    uint32_t wait_ticks;
    /** UART DMA 数据/错误线程标志快照。 */
    uint32_t flags;
    /** 本次任务迭代的本地时间，单位 ms。 */
    uint32_t now_ms;
    /** 从 ISR 原子取出的 HAL UART 错误位图。 */
    uint32_t errors;
    /** 本次 DMA overrun 丢弃的字节数。 */
    size_t dropped;
    /** 传给帧回调的时间和“是否收到报告帧”状态。 */
    ImuFrameContext frame_context = {0};

    if (!Imu_EnsureTaskRunning())
  {
      RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR);
      (void)osDelay(Platform_MillisecondsToKernelTicks(
          imu_context.config.retry_delay_ms));
      continue;
    }

    /* 固定 921600 链路只发送一次运行时报告配置，避免每周期重复写串口。 */
    if (imu_context.booting && !imu_context.runtime_config_sent)
    {
      imu_context.stats.runtime_config_attempts++;
      if (Imu_SendRuntimeConfig())
      {
        imu_context.runtime_config_sent = true;
      }
      else
      {
        imu_context.stats.runtime_config_failures++;
      }
    }

    wait_ticks = Platform_MillisecondsToKernelTicks(
        imu_context.booting ? imu_context.config.boot_probe_ms
                            : imu_context.config.sample_timeout_ms);
    flags = osThreadFlagsWait(PLATFORM_UART_IMU_SIGNAL_DATA |
                              PLATFORM_UART_IMU_SIGNAL_ERROR,
                              osFlagsWaitAny, wait_ticks);
    now_ms = Platform_TimeMilliseconds();

    if (flags == osFlagsErrorTimeout)
    {
      if (!imu_context.have_report_frame)
      {
        /* 没有任何合法报告不能视为在线；先置故障，收到有效帧后由 HandleFrame 清除。 */
        RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR);
      }
      else if ((uint32_t)(now_ms - imu_context.last_report_ms) >=
               imu_context.config.sample_timeout_ms)
      {
        RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR);
      }
      continue;
    }

    if ((flags & osFlagsError) != 0U)
    {
      RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
      continue;
    }

    if ((flags & PLATFORM_UART_IMU_SIGNAL_ERROR) != 0U)
    {
      errors = PlatformUartImu_TakeErrors();
      if (errors != 0U)
      {
        imu_context.stats.uart_error_events++;
        RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR);
        if (PlatformUartImu_ErrorRequiresRecovery(errors) &&
            !PlatformUartImu_Recover())
        {
          imu_context.started = false;
          imu_context.runtime_config_sent = false;
          (void)osDelay(Platform_MillisecondsToKernelTicks(
              imu_context.config.retry_delay_ms));
          continue;
        }
        imu_context.booting = true;
        imu_context.runtime_config_sent = false;
      }
    }

    if ((flags & PLATFORM_UART_IMU_SIGNAL_DATA) != 0U)
    {
      frame_context.now_ms = now_ms;
      frame_context.report_frame_seen = false;
      /* DMA 覆盖意味着消费者游标指向的旧数据已失效，必须先修剪再解析。 */
      if (PlatformUartImu_TrimOverrun(&dropped))
      {
        imu_context.stats.dma_overrun_bytes += (uint32_t)dropped;
        RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR);
      }

      (void)HiwonderImuParser_Process(&imu_context.parser, &source,
                                      Imu_HandleFrame, &frame_context);

      if (frame_context.report_frame_seen)
      {
        imu_context.booting = false;
      }

      Imu_PublishSnapshot();
    }
  }
}

/**
 * @brief 创建 IMU mutex/task 并加载默认或调用者提供的串口配置。
 * @return 参数有效且任务创建成功时返回 true；重复调用视为成功。
 */
bool Imu_Start(const ImuConfig *config)
{
  static const osThreadAttr_t task_attributes = {
      .name = "imuTask",
      .stack_size = IMU_TASK_STACK_SIZE,
      .priority = osPriorityAboveNormal};

  if (imu_context.task != NULL)
  {
    return true;
  }

  if (config == NULL)
  {
    imu_context.config = imu_default_config;
  }
  else
  {
    imu_context.config = *config;
  }

  if (imu_context.config.target_baudrate != IMU_FIXED_BAUDRATE ||
      (imu_context.config.boot_probe_ms == 0U) ||
      (imu_context.config.retry_delay_ms == 0U) ||
      (imu_context.config.sample_timeout_ms == 0U) ||
      (imu_context.config.command_timeout_ms == 0U))
  {
    return false;
  }

  Imu_ResetState();
  imu_context.started = false;
  imu_context.booting = true;
  imu_context.have_report_frame = false;
  imu_context.task = osThreadNew(Imu_Task, NULL, &task_attributes);
  return imu_context.task != NULL;
}

/**
 * @brief 从无锁双缓冲复制最近一次 IMU snapshot。
 *
 * 读者先增加活动槽引用数，再复核活动槽未切换；不一致时释放并有限重试。
 * 写者只复用引用数为 0 的非活动槽，因此复制期间不会读到半更新结构。
 *
 * @return 服务已启动、运行于任务上下文且成功固定一致槽位时返回 true。
 */
bool Imu_GetSnapshot(ImuSnapshot *snapshot)
{
  if ((snapshot == NULL) || (imu_context.task == NULL) || (__get_IPSR() != 0U))
  {
    return false;
  }

  for (uint32_t attempt = 0U; attempt < IMU_SNAPSHOT_READ_RETRIES; ++attempt)
  {
    uint32_t slot = atomic_load_explicit(&imu_context.published_slot,
                                         memory_order_acquire);

    atomic_fetch_add_explicit(&imu_context.snapshot_readers[slot], 1U,
                              memory_order_acquire);
    if (slot != atomic_load_explicit(&imu_context.published_slot,
                                     memory_order_acquire))
    {
      atomic_fetch_sub_explicit(&imu_context.snapshot_readers[slot], 1U,
                                memory_order_release);
      continue;
    }

    *snapshot = imu_context.published_snapshot[slot];
    atomic_fetch_sub_explicit(&imu_context.snapshot_readers[slot], 1U,
                              memory_order_release);
    return true;
  }

  return false;
}

/**
 * @brief 返回服务统计并附带 parser 的实时错误计数。
 * @note 统计由 IMU 任务更新；复制期间短暂屏蔽抢占，避免跨字段数据竞争。
 */
ImuStats Imu_GetStats(void)
{
  ImuStats stats;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  __DMB();
  stats = imu_context.stats;
  stats.parser = HiwonderImuParser_GetStats(&imu_context.parser);
  __DMB();
  if (primask == 0U)
  {
    __enable_irq();
  }
  return stats;
}
