/**
 * @file uart_text_test.c
 * @brief USART3 921600 8N1 ASCII 文本发送和回环接收测试。
 */
#include "uart_text_test.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "hardware_test_config.h"
#include "main.h"
#include "platform.h"
#include "platform_uart_rx.h"
#include "usart.h"

typedef struct
{
  uint32_t tx_lines;
  uint32_t tx_failures;
  uint32_t rx_lines;
  uint32_t rx_valid_lines;
  uint32_t rx_invalid_lines;
  uint32_t rx_bytes;
  uint32_t dropped_bytes;
  uint32_t uart_errors;
  uint32_t recovery_count;
  uint32_t recovery_failures;
  size_t peak_backlog;
} UartTextStats;

static UartTextStats uart_text_stats;
static uint32_t uart_text_next_sequence;
static char uart_text_line[HARDWARE_TEST_UART_TEXT_LINE_SIZE];
static size_t uart_text_line_length;

/** @brief 发送一段普通 ASCII 文本，不使用 DMA，便于单独验证阻塞 TX 路径。 */
static bool UartText_Send(const char *text)
{
  size_t length;

  if (text == NULL)
  {
    return false;
  }

  length = strlen(text);
  if ((length == 0U) || (length > UINT16_MAX))
  {
    return false;
  }

  if (HAL_UART_Transmit(&huart3,
                        (uint8_t *)(uintptr_t)text,
                        (uint16_t)length,
                        HARDWARE_TEST_UART_TEXT_TX_TIMEOUT_MS) != HAL_OK)
  {
    ++uart_text_stats.tx_failures;
    return false;
  }

  return true;
}

/** @brief 发送一行带递增序号的可读 ASCII 文本。 */
static void UartText_SendSequence(void)
{
  char buffer[HARDWARE_TEST_UART_TEXT_LINE_SIZE];
  int length;

  length = snprintf(buffer,
                    sizeof(buffer),
                    "UART_TEXT seq=%lu hello=JINGFANG_ROBOT baud=921600\r\n",
                    (unsigned long)uart_text_next_sequence);
  if ((length > 0) && (length < (int)sizeof(buffer)) &&
      UartText_Send(buffer))
  {
    ++uart_text_stats.tx_lines;
    ++uart_text_next_sequence;
  }
}

/** @brief 消费 DMA ring 中的文本字节，并按换行符识别完整 ASCII 行。 */
static void UartText_ProcessRx(void)
{
  size_t dropped_bytes = 0U;
  size_t available;

  if (PlatformUartRx_TrimOverrun(&dropped_bytes) &&
      (dropped_bytes != 0U))
  {
    uart_text_stats.dropped_bytes += (uint32_t)dropped_bytes;
  }

  available = PlatformUartRx_Available();
  if (available > uart_text_stats.peak_backlog)
  {
    uart_text_stats.peak_backlog = available;
  }

  while (available != 0U)
  {
    uint8_t value;

    if (!PlatformUartRx_Peek(0U, &value) ||
        !PlatformUartRx_Consume(1U))
    {
      break;
    }
    --available;
    ++uart_text_stats.rx_bytes;

    if (uart_text_line_length < (sizeof(uart_text_line) - 1U))
    {
      uart_text_line[uart_text_line_length++] = (char)value;
    }
    else if (value != '\n')
    {
      /* 超长行丢弃到换行，避免把后续行和当前坏行拼在一起。 */
      continue;
    }

    if (value == '\n')
    {
      bool valid_line;

      uart_text_line[uart_text_line_length] = '\0';
      ++uart_text_stats.rx_lines;
      valid_line = (strncmp(uart_text_line,
                            "UART_TEXT seq=",
                            strlen("UART_TEXT seq=")) == 0);
      if (valid_line)
      {
        ++uart_text_stats.rx_valid_lines;
      }
      else
      {
        ++uart_text_stats.rx_invalid_lines;
      }
      uart_text_line_length = 0U;
    }
  }
}

/** @brief 输出文本发送/接收统计，便于区分 TX 正常但无回环和 RX 错误。 */
static void UartText_Report(uint32_t now_ms)
{
  char buffer[HARDWARE_TEST_UART_TEXT_LINE_SIZE];
  int length;

  length = snprintf(buffer,
                    sizeof(buffer),
                    "UART_TEXT_REPORT t=%lu tx=%lu fail=%lu "
                    "rx=%lu valid=%lu invalid=%lu bytes=%lu drop=%lu "
                    "err=%lu rec=%lu/%lu ring=%lu\r\n",
                    (unsigned long)now_ms,
                    (unsigned long)uart_text_stats.tx_lines,
                    (unsigned long)uart_text_stats.tx_failures,
                    (unsigned long)uart_text_stats.rx_lines,
                    (unsigned long)uart_text_stats.rx_valid_lines,
                    (unsigned long)uart_text_stats.rx_invalid_lines,
                    (unsigned long)uart_text_stats.rx_bytes,
                    (unsigned long)uart_text_stats.dropped_bytes,
                    (unsigned long)uart_text_stats.uart_errors,
                    (unsigned long)uart_text_stats.recovery_count,
                    (unsigned long)uart_text_stats.recovery_failures,
                    (unsigned long)uart_text_stats.peak_backlog);
  if ((length > 0) && (length < (int)sizeof(buffer)))
  {
    (void)UartText_Send(buffer);
  }
}

/**
 * @brief 启动 USART3 文本测试。
 *
 * 只连接 CH343 时，串口助手应直接看到 UART_TEXT 行；PB10 与 PB11 短接时，
 * UART_TEXT_REPORT 中的 rx/valid 会随发送行增长。没有回环时 rx=0 是正常的。
 */
void HardwareTest_RunUartText(void)
{
  uint32_t next_send_ms;
  uint32_t next_report_ms;

  memset(&uart_text_stats, 0, sizeof(uart_text_stats));
  uart_text_next_sequence = 0U;
  uart_text_line_length = 0U;

  if (!PlatformUartRx_Start(osThreadGetId()))
  {
    (void)UartText_Send("UART_TEXT_ERROR rx_start_failed\r\n");
    for (;;)
    {
      (void)osDelay(Platform_MillisecondsToKernelTicks(1000U));
    }
  }

  (void)UartText_Send(
    "UART_TEXT_READY PB10_TX/PB11_RX 921600 8N1 loopback_optional\r\n");
  next_send_ms = Platform_TimeMilliseconds();
  next_report_ms = next_send_ms + HARDWARE_TEST_UART_TEXT_REPORT_PERIOD_MS;

  for (;;)
  {
    uint32_t now_ms;
    uint32_t errors;

    errors = PlatformUartRx_TakeErrors();
    if (errors != 0U)
    {
      ++uart_text_stats.uart_errors;
      if (PlatformUartRx_ErrorRequiresRecovery(errors))
      {
        ++uart_text_stats.recovery_count;
        if (!PlatformUartRx_Recover())
        {
          ++uart_text_stats.recovery_failures;
        }
      }
    }

    UartText_ProcessRx();
    now_ms = Platform_TimeMilliseconds();
    if ((int32_t)(now_ms - next_send_ms) >= 0)
    {
      UartText_SendSequence();
      next_send_ms = now_ms + HARDWARE_TEST_UART_TEXT_PERIOD_MS;
    }
    if ((int32_t)(now_ms - next_report_ms) >= 0)
    {
      UartText_Report(now_ms);
      next_report_ms = now_ms + HARDWARE_TEST_UART_TEXT_REPORT_PERIOD_MS;
    }

    (void)osDelay(Platform_MillisecondsToKernelTicks(1U));
  }
}
