/**
 * @file uart_stress_test.c
 * @brief USART3 921600 baud DMA 收发压力测试实现。
 *
 * 测试使用一个 512 字节固定帧持续发送，并通过现有 USART3 DMA circular
 * 环形缓冲接收回环数据。接收解析只拿取两个 DMA span 计算 CRC，不把帧复制
 * 到临时数组；因此可以同时观察 DMA 吞吐、环形缓冲积压、覆盖丢字节、UART
 * 错误恢复和任务栈余量。
 */
#include "uart_stress_test.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "hardware_test_config.h"
#include "main.h"
#include "platform.h"
#include "platform_crc.h"
#include "platform_uart_rx.h"
#include "task.h"
#include "usart.h"

#define UART_STRESS_MAGIC0        UINT8_C(0xA5)
#define UART_STRESS_MAGIC1        UINT8_C(0x5A)
#define UART_STRESS_VERSION       UINT8_C(1)
#define UART_STRESS_HEADER_SIZE   8U
#define UART_STRESS_CRC_SIZE      2U
#define UART_STRESS_CRC_OFFSET    (HARDWARE_TEST_UART_STRESS_FRAME_SIZE - UART_STRESS_CRC_SIZE)
#define UART_STRESS_PAYLOAD_SIZE  (HARDWARE_TEST_UART_STRESS_FRAME_SIZE - UART_STRESS_HEADER_SIZE - UART_STRESS_CRC_SIZE)

_Static_assert((HARDWARE_TEST_UART_STRESS_FRAME_SIZE >=
               (UART_STRESS_HEADER_SIZE + UART_STRESS_CRC_SIZE)),
               "UART stress frame must contain header and CRC");
_Static_assert((HARDWARE_TEST_UART_STRESS_FRAME_SIZE <=
               PLATFORM_UART_RX_BUFFER_SIZE),
               "UART stress frame must fit in the RX DMA ring");

#if defined(__GNUC__)
__attribute__((section(".dma_buffer.usart3_tx"), aligned(32)))
#endif
static uint8_t uart_stress_tx_frame[HARDWARE_TEST_UART_STRESS_FRAME_SIZE];

/** @brief DMA 发送完成回调和任务共享的发送状态。 */
static volatile bool uart_stress_tx_in_flight;
/** @brief 已收到 HAL DMA 发送完成回调的帧数。 */
static volatile uint32_t uart_stress_tx_completed;

typedef struct
{
  uint32_t tx_frames;
  uint32_t tx_bytes;
  uint32_t tx_start_failures;
  uint32_t rx_frames;
  uint32_t rx_bytes;
  uint32_t rx_crc_errors;
  uint32_t rx_format_errors;
  uint32_t rx_resync_bytes;
  uint32_t rx_sequence_errors;
  uint32_t rx_payload_errors;
  uint32_t dropped_bytes;
  uint32_t uart_error_events;
  uint32_t uart_error_flags;
  uint32_t recovery_count;
  uint32_t recovery_failures;
  size_t peak_backlog;
} UartStressStats;

static UartStressStats uart_stress_stats;
static uint16_t uart_stress_next_tx_sequence;
static bool uart_stress_have_rx_sequence;
static uint16_t uart_stress_last_rx_sequence;

/** @brief 发送压力测试诊断文本；只在 DMA 发送空闲的报告窗口调用。 */
static void UartStress_Log(const char *format, ...)
{
  char buffer[384];
  va_list arguments;
  int length;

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
  (void)HAL_UART_Transmit(&huart3, (uint8_t *)buffer, (uint16_t)length,
                          HARDWARE_TEST_UART_STRESS_TX_TIMEOUT_MS);
}

/** @brief 生成与序号相关的确定性 payload，便于发现丢字节和错位。 */
static uint8_t UartStress_PayloadByte(uint16_t sequence, size_t index)
{
  return (uint8_t)(UINT8_C(0x3C) + (uint8_t)sequence +
                   (uint8_t)(index * 17U));
}

/** @brief 创建一帧不会变化的头部、序号、payload 和 CRC16-Modbus。 */
static bool UartStress_BuildFrame(uint16_t sequence)
{
  uint16_t crc;

  uart_stress_tx_frame[0] = UART_STRESS_MAGIC0;
  uart_stress_tx_frame[1] = UART_STRESS_MAGIC1;
  uart_stress_tx_frame[2] = UART_STRESS_VERSION;
  uart_stress_tx_frame[3] = 0U;
  uart_stress_tx_frame[4] = (uint8_t)sequence;
  uart_stress_tx_frame[5] = (uint8_t)(sequence >> 8U);
  uart_stress_tx_frame[6] = (uint8_t)UART_STRESS_PAYLOAD_SIZE;
  uart_stress_tx_frame[7] = (uint8_t)(UART_STRESS_PAYLOAD_SIZE >> 8U);

  for (size_t index = 0U; index < UART_STRESS_PAYLOAD_SIZE; ++index)
  {
    uart_stress_tx_frame[UART_STRESS_HEADER_SIZE + index] =
        UartStress_PayloadByte(sequence, index);
  }

  if (!Platform_Crc16ModbusCalculate(
          uart_stress_tx_frame, UART_STRESS_CRC_OFFSET, &crc))
  {
    return false;
  }

  uart_stress_tx_frame[UART_STRESS_CRC_OFFSET] = (uint8_t)crc;
  uart_stress_tx_frame[UART_STRESS_CRC_OFFSET + 1U] = (uint8_t)(crc >> 8U);
  return true;
}

/** @brief 启动下一帧 TX DMA；发送缓冲在 DMA 完成前绝不修改。 */
static void UartStress_StartTxIfIdle(void)
{
  uint16_t sequence;

  if (uart_stress_tx_in_flight)
  {
    return;
  }

  sequence = uart_stress_next_tx_sequence;
  if (!UartStress_BuildFrame(sequence))
  {
    ++uart_stress_stats.tx_start_failures;
    return;
  }

  /* 先发布 busy 状态，避免极短 DMA 完成回调与任务产生竞态。 */
  uart_stress_tx_in_flight = true;
  if (HAL_UART_Transmit_DMA(&huart3, uart_stress_tx_frame,
                            (uint16_t)HARDWARE_TEST_UART_STRESS_FRAME_SIZE) !=
      HAL_OK)
  {
    uart_stress_tx_in_flight = false;
    ++uart_stress_stats.tx_start_failures;
    return;
  }

  uart_stress_next_tx_sequence = (uint16_t)(sequence + 1U);
  ++uart_stress_stats.tx_frames;
  uart_stress_stats.tx_bytes += HARDWARE_TEST_UART_STRESS_FRAME_SIZE;
}

/** @brief 根据跨环双 span 读取一个字节，不产生临时帧副本。 */
static uint8_t UartStress_SpanByte(const uint8_t *first, size_t first_length,
                                   const uint8_t *second, size_t offset)
{
  if (offset < first_length)
  {
    return first[offset];
  }
  return second[offset - first_length];
}

/** @brief 从跨环双 span 的指定偏移读取一个小端 16 位字段。 */
static uint16_t UartStress_SpanU16(const uint8_t *first, size_t first_length,
                                   const uint8_t *second, size_t offset)
{
  return (uint16_t)UartStress_SpanByte(first, first_length, second, offset) |
         (uint16_t)((uint16_t)UartStress_SpanByte(first, first_length, second,
                                                   offset + 1U)
                    << 8U);
}

/** @brief 丢弃当前 ring 中的所有数据，用于报告文本回环后的清场。 */
static void UartStress_DrainRx(void)
{
  /* 报告文本可能在清场时仍有少量回环字节到达，最多重复几轮，避免
   * 在外部回显设备异常时无限占用系统任务。 */
  for (uint32_t attempt = 0U; attempt < 4U; ++attempt)
  {
    size_t dropped_bytes = 0U;
    size_t available;

    (void)PlatformUartRx_TrimOverrun(&dropped_bytes);
    available = PlatformUartRx_Available();
    if (available == 0U)
    {
      return;
    }
    (void)PlatformUartRx_Consume(available);
  }
}

/** @brief 解析尽可能多的固定帧，覆盖错头、格式错误、CRC 错误和粘包。 */
static void UartStress_ProcessRx(void)
{
  size_t dropped_bytes = 0U;

  if (PlatformUartRx_TrimOverrun(&dropped_bytes) &&
      (dropped_bytes != 0U))
  {
    uart_stress_stats.dropped_bytes += (uint32_t)dropped_bytes;
  }

  for (;;)
  {
    const uint8_t *first;
    const uint8_t *second;
    size_t first_length;
    size_t second_length;
    size_t available = PlatformUartRx_Available();
    uint16_t expected_crc;
    uint16_t calculated_crc;
    uint16_t sequence;
    bool payload_ok = true;

    if (available > uart_stress_stats.peak_backlog)
    {
      uart_stress_stats.peak_backlog = available;
    }
    if (available < HARDWARE_TEST_UART_STRESS_FRAME_SIZE)
    {
      return;
    }

    if (!PlatformUartRx_GetSpans(0U,
                                 HARDWARE_TEST_UART_STRESS_FRAME_SIZE,
                                 &first, &first_length, &second,
                                 &second_length))
    {
      return;
    }

    if ((UartStress_SpanByte(first, first_length, second, 0U) !=
         UART_STRESS_MAGIC0) ||
        (UartStress_SpanByte(first, first_length, second, 1U) !=
         UART_STRESS_MAGIC1))
    {
      (void)PlatformUartRx_Consume(1U);
      ++uart_stress_stats.rx_resync_bytes;
      ++uart_stress_stats.rx_bytes;
      continue;
    }

    if ((UartStress_SpanByte(first, first_length, second, 2U) !=
         UART_STRESS_VERSION) ||
        (UartStress_SpanU16(first, first_length, second, 6U) !=
         UART_STRESS_PAYLOAD_SIZE))
    {
      (void)PlatformUartRx_Consume(1U);
      ++uart_stress_stats.rx_format_errors;
      ++uart_stress_stats.rx_bytes;
      continue;
    }

    if (!Platform_Crc16ModbusCalculateSegments(
            first, (first_length > UART_STRESS_CRC_OFFSET)
                       ? UART_STRESS_CRC_OFFSET
                       : first_length,
            second, (first_length > UART_STRESS_CRC_OFFSET)
                        ? 0U
                        : UART_STRESS_CRC_OFFSET - first_length,
            &calculated_crc))
    {
      (void)PlatformUartRx_Consume(1U);
      ++uart_stress_stats.rx_crc_errors;
      ++uart_stress_stats.rx_bytes;
      continue;
    }

    expected_crc = (uint16_t)UartStress_SpanByte(
        first, first_length, second, UART_STRESS_CRC_OFFSET) |
                   (uint16_t)((uint16_t)UartStress_SpanByte(
                                  first, first_length, second,
                                  UART_STRESS_CRC_OFFSET + 1U)
                              << 8U);
    if (calculated_crc != expected_crc)
    {
      (void)PlatformUartRx_Consume(1U);
      ++uart_stress_stats.rx_crc_errors;
      ++uart_stress_stats.rx_bytes;
      continue;
    }

    sequence = UartStress_SpanU16(first, first_length, second, 4U);
    for (size_t index = 0U; index < UART_STRESS_PAYLOAD_SIZE; ++index)
    {
      if (UartStress_SpanByte(first, first_length, second,
                              UART_STRESS_HEADER_SIZE + index) !=
          UartStress_PayloadByte(sequence, index))
      {
        payload_ok = false;
        break;
      }
    }
    if (!payload_ok)
    {
      ++uart_stress_stats.rx_payload_errors;
    }

    if (uart_stress_have_rx_sequence &&
        (sequence != (uint16_t)(uart_stress_last_rx_sequence + 1U)))
    {
      ++uart_stress_stats.rx_sequence_errors;
    }
    uart_stress_last_rx_sequence = sequence;
    uart_stress_have_rx_sequence = true;
    ++uart_stress_stats.rx_frames;
    uart_stress_stats.rx_bytes += HARDWARE_TEST_UART_STRESS_FRAME_SIZE;
    (void)PlatformUartRx_Consume(HARDWARE_TEST_UART_STRESS_FRAME_SIZE);
  }
}

/** @brief 输出压力统计、任务栈余量和 DMA ring 峰值积压。 */
static void UartStress_Report(uint32_t now_ms)
{
  UartStress_Log(
      "UART t=%lu tx=%lu/%luB done=%lu txfail=%lu "
      "rx=%lu/%luB crc=%lu fmt=%lu resync=%lu seq=%lu pay=%lu "
      "drop=%lu err=%lu/0x%08lx rec=%lu/%lu ring=%lu stack=%luB\r\n",
      (unsigned long)now_ms, (unsigned long)uart_stress_stats.tx_frames,
      (unsigned long)uart_stress_stats.tx_bytes,
      (unsigned long)uart_stress_tx_completed,
      (unsigned long)uart_stress_stats.tx_start_failures,
      (unsigned long)uart_stress_stats.rx_frames,
      (unsigned long)uart_stress_stats.rx_bytes,
      (unsigned long)uart_stress_stats.rx_crc_errors,
      (unsigned long)uart_stress_stats.rx_format_errors,
      (unsigned long)uart_stress_stats.rx_resync_bytes,
      (unsigned long)uart_stress_stats.rx_sequence_errors,
      (unsigned long)uart_stress_stats.rx_payload_errors,
      (unsigned long)uart_stress_stats.dropped_bytes,
      (unsigned long)uart_stress_stats.uart_error_events,
      (unsigned long)uart_stress_stats.uart_error_flags,
      (unsigned long)uart_stress_stats.recovery_count,
      (unsigned long)uart_stress_stats.recovery_failures,
      (unsigned long)uart_stress_stats.peak_backlog,
      (unsigned long)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));
}

/** @brief HAL DMA TX 完成回调；ISR 只清 busy 标志并累计完成帧数。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart3)
  {
    uart_stress_tx_in_flight = false;
    ++uart_stress_tx_completed;
  }
}

/**
 * @brief 启动 USART3 压力测试并持续输出统计。
 *
 * 要求 PB10/PB11 做物理回环，或由外部串口工具原样回显测试帧。若只接入
 * TX/RX 但没有回显路径，发送统计仍会增长，而接收帧统计应保持为零，这是
 * 接线状态的可诊断结果，并不应被固件伪装成成功。
 */
void HardwareTest_RunUartStress(void)
{
  uint32_t next_report_ms;

  if (!PlatformUartRx_Start(osThreadGetId()))
  {
    UartStress_Log("[ERR] USART3 DMA RX start failed\r\n");
    for (;;)
    {
      (void)osDelay(Platform_MillisecondsToKernelTicks(1000U));
    }
  }

  UartStress_DrainRx();
  UartStress_Log("[OK] USART3 PB10(TX)/PB11(RX) stress 921600 8N1, "
                 "512B DMA frame; use loopback or PC echo\r\n");
  (void)osDelay(Platform_MillisecondsToKernelTicks(10U));
  UartStress_DrainRx();

  next_report_ms = Platform_TimeMilliseconds() +
                   HARDWARE_TEST_UART_STRESS_REPORT_PERIOD_MS;
  for (;;)
  {
    uint32_t errors = PlatformUartRx_TakeErrors();
    uint32_t now_ms;

    if (errors != 0U)
    {
      ++uart_stress_stats.uart_error_events;
      uart_stress_stats.uart_error_flags |= errors;
      if (PlatformUartRx_ErrorRequiresRecovery(errors))
      {
        ++uart_stress_stats.recovery_count;
        if (!PlatformUartRx_Recover())
        {
          ++uart_stress_stats.recovery_failures;
        }
      }
    }

    UartStress_ProcessRx();
    UartStress_StartTxIfIdle();
    now_ms = Platform_TimeMilliseconds();

    if ((int32_t)(now_ms - next_report_ms) >= 0)
    {
      uint32_t wait_deadline = now_ms + 50U;

      while (uart_stress_tx_in_flight &&
             ((int32_t)(Platform_TimeMilliseconds() - wait_deadline) < 0))
      {
        (void)osDelay(Platform_MillisecondsToKernelTicks(1U));
      }
      UartStress_Report(now_ms);
      (void)osDelay(Platform_MillisecondsToKernelTicks(10U));
      UartStress_DrainRx();
      /* 报告期间为了避免文本回环污染二进制帧，故意丢弃了部分输入；
       * 下一帧从这里重新建立序号基准，不把报告窗口误算成乱序。 */
      uart_stress_have_rx_sequence = false;
      next_report_ms = now_ms +
                       HARDWARE_TEST_UART_STRESS_REPORT_PERIOD_MS;
    }

    (void)osDelay(Platform_MillisecondsToKernelTicks(1U));
  }
}
