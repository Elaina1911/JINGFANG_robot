#include "communication.h"

#include <stdatomic.h>

#include "cmsis_os2.h"
#include "platform.h"
#include "platform_uart_rx.h"
#include "protocol_stream.h"
#include "robot_state.h"

#define COMMUNICATION_TASK_STACK_SIZE 2048U
#define COMMUNICATION_RECOVERY_DELAY_MS 100U

static ProtocolDataParser data_parser;
static _Atomic uint32_t valid_frames;
static _Atomic uint32_t length_errors;
static _Atomic uint32_t crc_errors;
static _Atomic uint32_t uart_error_events;
static _Atomic uint32_t dma_overrun_bytes;
static osThreadId_t communication_task;

static size_t Communication_SourceAvailable(void *context)
{
  (void)context;
  return PlatformUartRx_Available();
}

static bool Communication_SourcePeek(void *context, size_t offset,
                                     uint8_t *value)
{
  (void)context;
  return PlatformUartRx_Peek(offset, value);
}

static bool Communication_SourceGetSpans(void *context, size_t offset,
                                         size_t length,
                                         ProtocolByteSpan spans[2],
                                         size_t *span_count)
{
  const uint8_t *first;
  const uint8_t *second;
  size_t first_length;
  size_t second_length;

  (void)context;
  if ((spans == NULL) || (span_count == NULL) ||
      !PlatformUartRx_GetSpans(offset, length, &first, &first_length,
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

static bool Communication_SourceConsume(void *context, size_t length)
{
  (void)context;
  return PlatformUartRx_Consume(length);
}

static void Communication_HandleDataEvent(const ProtocolDataEvent *event,
                                          void *context)
{
  (void)context;

  if (event == NULL)
  {
    return;
  }

  switch (event->type)
  {
    case PROTOCOL_DATA_EVENT_FRAME:
      atomic_fetch_add(&valid_frames, 1U);
      break;

    case PROTOCOL_DATA_EVENT_LENGTH_ERROR:
      atomic_fetch_add(&length_errors, 1U);
      break;

    case PROTOCOL_DATA_EVENT_CRC_ERROR:
      atomic_fetch_add(&crc_errors, 1U);
      break;

    default:
      RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
      break;
  }
}

static void Communication_RecoverUart(void)
{
  RobotState_RaiseFault(ROBOT_FAULT_COMMUNICATION);
  while (!PlatformUartRx_Recover())
  {
    (void)osDelay(Platform_MillisecondsToKernelTicks(
        COMMUNICATION_RECOVERY_DELAY_MS));
  }
}

static void Communication_Task(void *argument)
{
  ProtocolStreamSource source = {
      .context = NULL,
      .available = Communication_SourceAvailable,
      .peek = Communication_SourcePeek,
      .get_spans = Communication_SourceGetSpans,
      .consume = Communication_SourceConsume};

  (void)argument;
  if (!PlatformUartRx_Start(osThreadGetId()))
  {
    Communication_RecoverUart();
  }

  for (;;)
  {
    uint32_t flags = osThreadFlagsWait(
        PLATFORM_UART_RX_SIGNAL_DATA | PLATFORM_UART_RX_SIGNAL_ERROR,
        osFlagsWaitAny, osWaitForever);
    uint32_t errors;
    size_t dropped;

    if ((flags & osFlagsError) != 0U)
    {
      RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
      continue;
    }

    errors = PlatformUartRx_TakeErrors();
    if (errors != 0U)
    {
      atomic_fetch_add(&uart_error_events, 1U);
      if (PlatformUartRx_ErrorRequiresRecovery(errors))
      {
        Communication_RecoverUart();
        continue;
      }
    }

    if (PlatformUartRx_TrimOverrun(&dropped))
    {
      atomic_fetch_add(&dma_overrun_bytes, (uint32_t)dropped);
      RobotState_RaiseFault(ROBOT_FAULT_COMMUNICATION);
    }

    (void)ProtocolDataParser_Process(&data_parser, &source,
                                     Communication_HandleDataEvent, NULL);
  }
}

bool Communication_Start(uint16_t max_fragment_length)
{
  static const osThreadAttr_t task_attributes = {
      .name = "communicationTask",
      .stack_size = COMMUNICATION_TASK_STACK_SIZE,
      .priority = osPriorityAboveNormal};

  if (communication_task != NULL)
  {
    return true;
  }

  if ((size_t)max_fragment_length >
      (PLATFORM_UART_RX_BUFFER_SIZE - PROTOCOL_DATA_FRAME_OVERHEAD))
  {
    return false;
  }

  if (!ProtocolDataParser_Init(&data_parser, max_fragment_length))
  {
    return false;
  }

  atomic_store(&valid_frames, 0U);
  atomic_store(&length_errors, 0U);
  atomic_store(&crc_errors, 0U);
  atomic_store(&uart_error_events, 0U);
  atomic_store(&dma_overrun_bytes, 0U);

  communication_task = osThreadNew(Communication_Task, NULL,
                                   &task_attributes);
  return communication_task != NULL;
}

CommunicationStats Communication_GetStats(void)
{
  CommunicationStats stats;

  stats.valid_frames = atomic_load(&valid_frames);
  stats.length_errors = atomic_load(&length_errors);
  stats.crc_errors = atomic_load(&crc_errors);
  stats.uart_error_events = atomic_load(&uart_error_events);
  stats.dma_overrun_bytes = atomic_load(&dma_overrun_bytes);
  return stats;
}
