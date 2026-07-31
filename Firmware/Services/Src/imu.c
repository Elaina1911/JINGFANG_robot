#include "imu.h"

#include <string.h>

#include "main.h"
#include "cmsis_os2.h"
#include "platform.h"
#include "platform_uart_imu.h"
#include "robot_state.h"

#define IMU_TASK_STACK_SIZE  2048U

static const ImuConfig imu_default_config = {
    .target_baudrate = 921600U,
    .fallback_baudrate = 115200U,
    .boot_probe_ms = 300U,
    .retry_delay_ms = 1000U,
    .sample_timeout_ms = 100U,
    .command_timeout_ms = 20U,
    .report_flags = 0x1FU,
    .return_rate_code = 0x00U,
    .save_after_provision = true};

typedef struct
{
  ImuConfig config;
  HiwonderImuParser parser;
  ImuSnapshot working_snapshot;
  ImuSnapshot published_snapshot;
  ImuStats stats;
  osMutexId_t snapshot_mutex;
  osThreadId_t task;
  uint32_t boot_deadline_ms;
  uint32_t last_report_ms;
  bool started;
  bool booting;
  bool have_report_frame;
  bool runtime_config_sent;
} ImuContext;

typedef struct
{
  uint32_t now_ms;
  bool report_frame_seen;
} ImuFrameContext;

static ImuContext imu_context;

static size_t Imu_SourceAvailable(void *context)
{
  (void)context;
  return PlatformUartImu_Available();
}

static bool Imu_SourcePeek(void *context, size_t offset, uint8_t *value)
{
  (void)context;
  return PlatformUartImu_Peek(offset, value);
}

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

static bool Imu_SourceConsume(void *context, size_t length)
{
  (void)context;
  return PlatformUartImu_Consume(length);
}

static void Imu_PublishSnapshot(void)
{
  if (imu_context.snapshot_mutex == NULL)
  {
    return;
  }

  if (osMutexAcquire(imu_context.snapshot_mutex, 0U) != osOK)
  {
    return;
  }

  imu_context.published_snapshot = imu_context.working_snapshot;
  (void)osMutexRelease(imu_context.snapshot_mutex);
}

static bool Imu_SendFrame(const uint8_t *frame, size_t frame_length)
{
  return PlatformUartImu_Transmit(frame, frame_length,
                                  imu_context.config.command_timeout_ms);
}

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

static bool Imu_SendRuntimeConfig(bool include_save)
{
  bool ok = true;

  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_REPORTCTRL, 0x01U);
  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_RETURNSET,
                              imu_context.config.report_flags);
  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_RETURNRATE,
                              imu_context.config.return_rate_code);
  if (include_save && imu_context.config.save_after_provision)
  {
    ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_SAVE, 0x00U);
  }

  return ok;
}

static bool Imu_ProvisionAtFallbackBaud(void)
{
  bool ok = true;

  imu_context.stats.provisioning_attempts++;
  ok = ok && PlatformUartImu_SetBaudRate(imu_context.config.fallback_baudrate);
  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_REPORTCTRL, 0x00U);
  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_RETURNSET,
                              imu_context.config.report_flags);
  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_RETURNRATE,
                              imu_context.config.return_rate_code);
  ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_BAUD, 0x00U);
  if (imu_context.config.save_after_provision)
  {
    ok = ok && Imu_SendConfigU8(HIWONDER_IMU_CMD_SAVE, 0x00U);
  }

  ok = ok && PlatformUartImu_SetBaudRate(imu_context.config.target_baudrate);
  ok = ok && Imu_SendRuntimeConfig(false);
  if (!ok)
  {
    imu_context.stats.provisioning_failures++;
  }

  imu_context.booting = true;
  imu_context.runtime_config_sent = ok;
  imu_context.boot_deadline_ms = Platform_TimeMilliseconds() +
                                 imu_context.config.boot_probe_ms;
  return ok;
}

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
  imu_context.boot_deadline_ms = Platform_TimeMilliseconds() +
                                 imu_context.config.boot_probe_ms;
  imu_context.last_report_ms = 0U;
  return true;
}

static void Imu_ResetState(void)
{
  (void)memset(&imu_context.parser, 0, sizeof(imu_context.parser));
  (void)memset(&imu_context.working_snapshot, 0,
               sizeof(imu_context.working_snapshot));
  (void)memset(&imu_context.published_snapshot, 0,
               sizeof(imu_context.published_snapshot));
  (void)memset(&imu_context.stats, 0, sizeof(imu_context.stats));
  HiwonderImuParser_Init(&imu_context.parser);
}

static void Imu_Task(void *argument)
{
  HiwonderImuByteSource source = {
      .context = NULL,
      .available = Imu_SourceAvailable,
      .peek = Imu_SourcePeek,
      .get_spans = Imu_SourceGetSpans,
      .consume = Imu_SourceConsume};

  (void)argument;

  for (;;)
  {
    uint32_t wait_ticks;
    uint32_t flags;
    uint32_t now_ms;
    uint32_t errors;
    size_t dropped;
    ImuFrameContext frame_context = {0};

  if (!Imu_EnsureTaskRunning())
  {
      RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR);
      (void)osDelay(Platform_MillisecondsToKernelTicks(
          imu_context.config.retry_delay_ms));
      continue;
    }

    if (imu_context.booting && !imu_context.runtime_config_sent)
    {
      if (Imu_SendRuntimeConfig(false))
      {
        imu_context.runtime_config_sent = true;
      }
      else
      {
        imu_context.stats.provisioning_failures++;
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
        if ((int32_t)(now_ms - imu_context.boot_deadline_ms) >= 0)
        {
          (void)Imu_ProvisionAtFallbackBaud();
        }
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
        imu_context.boot_deadline_ms = now_ms + imu_context.config.boot_probe_ms;
      }
    }

    if ((flags & PLATFORM_UART_IMU_SIGNAL_DATA) != 0U)
    {
      frame_context.now_ms = now_ms;
      frame_context.report_frame_seen = false;
      (void)HiwonderImuParser_Process(&imu_context.parser, &source,
                                      Imu_HandleFrame, &frame_context);

      if (PlatformUartImu_TrimOverrun(&dropped))
      {
        imu_context.stats.dma_overrun_bytes += (uint32_t)dropped;
        RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR);
      }

      if (frame_context.report_frame_seen)
      {
        imu_context.booting = false;
      }

      Imu_PublishSnapshot();
    }
  }
}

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

  if ((imu_context.config.target_baudrate == 0U) ||
      (imu_context.config.fallback_baudrate == 0U) ||
      (imu_context.config.boot_probe_ms == 0U) ||
      (imu_context.config.retry_delay_ms == 0U) ||
      (imu_context.config.sample_timeout_ms == 0U) ||
      (imu_context.config.command_timeout_ms == 0U))
  {
    return false;
  }

  if (imu_context.snapshot_mutex == NULL)
  {
    static const osMutexAttr_t snapshot_mutex_attributes = {
        .name = "imuSnapshot",
        .attr_bits = osMutexPrioInherit};

    imu_context.snapshot_mutex = osMutexNew(&snapshot_mutex_attributes);
    if (imu_context.snapshot_mutex == NULL)
    {
      return false;
    }
  }

  Imu_ResetState();
  imu_context.started = false;
  imu_context.booting = true;
  imu_context.have_report_frame = false;
  imu_context.boot_deadline_ms = Platform_TimeMilliseconds() +
                                 imu_context.config.boot_probe_ms;
  imu_context.task = osThreadNew(Imu_Task, NULL, &task_attributes);
  return imu_context.task != NULL;
}

bool Imu_GetSnapshot(ImuSnapshot *snapshot)
{
  if ((snapshot == NULL) || (imu_context.task == NULL) ||
      (imu_context.snapshot_mutex == NULL) || (__get_IPSR() != 0U))
  {
    return false;
  }

  if (osMutexAcquire(imu_context.snapshot_mutex, 0U) != osOK)
  {
    return false;
  }

  *snapshot = imu_context.published_snapshot;
  (void)osMutexRelease(imu_context.snapshot_mutex);
  return true;
}

ImuStats Imu_GetStats(void)
{
  ImuStats stats = imu_context.stats;

  stats.parser = HiwonderImuParser_GetStats(&imu_context.parser);
  return stats;
}
