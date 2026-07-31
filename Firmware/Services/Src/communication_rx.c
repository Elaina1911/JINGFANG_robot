#include "communication_internal.h"

#include <stddef.h>

#include "cmsis_os2.h"
#include "platform.h"
#include "platform_uart_rx.h"
#include "protocol_byte_stream.h"
#include "robot_state.h"

#define COMMUNICATION_RECOVERY_DELAY_MS 100U

/**
 * @file communication_rx.c
 * @brief USART1 DMA 环形接收、协议流驱动和错误恢复任务。
 *
 * DMA 中断只推进生产游标并唤醒任务，协议解析继续以双 span 只读方式
 * 消费环形缓冲区，避免在接收路径复制完整帧。
 */

/** @brief 将 USART1 专用接收包装成协议解析器的 available 回调。 */
static size_t Communication_SourceAvailable(void *context)
{
  (void)context;
  return PlatformUartRx_Available();
}

/** @brief 适配协议层的单字节只读查看接口，不推进 UART 消费游标。 */
static bool Communication_SourcePeek(void *context, size_t offset,
                                     uint8_t *value)
{
  (void)context;
  return PlatformUartRx_Peek(offset, value);
}

/**
 * @brief 将 UART DMA 跨环内存转换为 ProtocolByteSpan[2]。
 * @note 只转交指针和长度，不复制 payload；指针在 Consume 前有效。
 */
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

/** @brief 将协议解析器确认处理完的长度提交给 USART1 消费游标。 */
static bool Communication_SourceConsume(void *context, size_t length)
{
  (void)context;
  return PlatformUartRx_Consume(length);
}

/**
 * @brief 在通信任务中持续尝试恢复 USART1 DMA 接收。
 *
 * 首次进入即记录通信故障；每次失败间隔 100 ms，避免忙循环。恢复期间不清除
 * RobotState 故障，由上位机在链路恢复并满足安全条件后显式复位。
 */
static void Communication_RecoverUart(void)
{
  atomic_fetch_add_explicit(&communication_uart_error_events, 1U,
                            memory_order_relaxed);
  RobotState_RaiseFault(ROBOT_FAULT_COMMUNICATION);
  while (!PlatformUartRx_Recover())
  {
    (void)osDelay(Platform_MillisecondsToKernelTicks(
        COMMUNICATION_RECOVERY_DELAY_MS));
  }
}

/**
 * @brief 上位机通信任务：调度遥测、消费 DMA 数据并处理 UART 恢复。
 *
 * 唤醒源包括数据到达、UART 错误以及最近一次遥测截止时间。每轮先修剪 overrun
 * 再调用协议解析器，确保解析器不会访问已被 DMA 覆盖的数据。错误恢复和帧业务
 * 均在任务上下文执行，中断只发布游标与线程标志。
 */
void Communication_Task(void *argument)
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
    uint32_t now_ms = Platform_TimeMilliseconds();
    uint32_t wait_ms = Communication_NextTelemetryWaitMs(now_ms);
    uint32_t flags;
    size_t dropped_bytes = 0U;
    CommunicationFrameContext frame_context = { .now_ms = now_ms };

    /* 即使串口一直无输入，等待超时也会保证遥测按截止时间发送。 */
    Communication_SendDueTelemetry(now_ms);
    wait_ms = Communication_NextTelemetryWaitMs(now_ms);
    flags = osThreadFlagsWait(PLATFORM_UART_RX_SIGNAL_DATA |
                              PLATFORM_UART_RX_SIGNAL_ERROR,
                              osFlagsWaitAny,
                              Platform_MillisecondsToKernelTicks(wait_ms));
    now_ms = Platform_TimeMilliseconds();
    frame_context.now_ms = now_ms;

    if (flags == osFlagsErrorTimeout)
    {
      Communication_SendDueTelemetry(now_ms);
      continue;
    }

    if ((flags & osFlagsError) != 0U)
    {
      RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
      continue;
    }

    if ((flags & PLATFORM_UART_RX_SIGNAL_ERROR) != 0U)
    {
      uint32_t errors = PlatformUartRx_TakeErrors();

      if (errors != 0U)
      {
        atomic_fetch_add_explicit(&communication_uart_error_events, 1U,
                                  memory_order_relaxed);
        if (PlatformUartRx_ErrorRequiresRecovery(errors))
        {
          Communication_RecoverUart();
          continue;
        }
        RobotState_RaiseFault(ROBOT_FAULT_COMMUNICATION);
      }
    }

    /* overrun 后最旧字节已经被覆盖，先丢弃再让解析器重新搜索帧头。 */
    if (PlatformUartRx_TrimOverrun(&dropped_bytes))
    {
      atomic_fetch_add_explicit(&communication_dma_overrun_bytes,
                                (uint32_t)dropped_bytes,
                                memory_order_relaxed);
      RobotState_RaiseFault(ROBOT_FAULT_COMMUNICATION);
    }

    if ((flags & PLATFORM_UART_RX_SIGNAL_DATA) != 0U)
    {
      (void)ChassisProtocolParser_Process(&communication_context.parser,
                                          &source,
                                          Communication_HandleProtocolEvent,
                                          &frame_context);
    }

    Communication_SendDueTelemetry(now_ms);
  }
}
