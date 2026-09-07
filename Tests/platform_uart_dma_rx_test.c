/**
 * @file platform_uart_dma_rx_test.c
 * @brief 通用 UART DMA circular 环形接收平台层主机测试。
 *
 * 测试直接模拟 HAL 的 ReceiveToIdle 回调，不启动真实 RTOS 或 DMA。重点验证
 * 单生产者/单消费者游标、跨环双 span、覆盖修剪、错误恢复、注册表回滚和
 * 波特率重配边界。
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "platform_uart_dma_rx.h"
#include "stm32h7xx_hal.h"

/** @brief 测试断言失败时打印位置并立即结束当前测试进程。 */
#define CHECK(condition)                                                        \
  do                                                                            \
  {                                                                             \
    if (!(condition))                                                           \
    {                                                                           \
      fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #condition,              \
              __FILE__, __LINE__);                                             \
      return 1;                                                                 \
    }                                                                           \
  } while (0)

static UART_HandleTypeDef test_uart;
static uint8_t test_dma_buffer[8];
static uint32_t test_data_signal_count;
static uint32_t test_error_signal_count;
static uint32_t test_last_signal;
static uint32_t test_dma_start_count;
static uint32_t test_abort_count;
static uint32_t test_deinit_count;
static uint32_t test_init_count;
static uint32_t test_clear_flags_count;
static uint32_t test_flush_request_count;
static uint32_t test_last_cleared_flags;
static bool test_start_prepared;
static bool test_hal_hook_ok = true;
static bool test_hal_start_ok = true;

/** @brief 记录线程通知，验证 ISR 只发布数据/错误信号。 */
osStatus_t osThreadFlagsSet(osThreadId_t thread_id, uint32_t flags)
{
  (void)thread_id;
  test_last_signal = flags;
  if ((flags & PLATFORM_UART_DMA_RX_SIGNAL_DATA) != 0U)
  {
    test_data_signal_count++;
  }
  if ((flags & PLATFORM_UART_DMA_RX_SIGNAL_ERROR) != 0U)
  {
    test_error_signal_count++;
  }
  return osOK;
}

/** @brief 记录启动 DMA 前清除的 UART 错误和空闲标志。 */
void TestHalUartClearFlag(UART_HandleTypeDef *huart, uint32_t flags)
{
  if (huart != &test_uart)
  {
    test_hal_hook_ok = false;
  }

  test_clear_flags_count++;
  test_last_cleared_flags = flags;
  test_start_prepared = false;
}

/** @brief 记录接收寄存器冲刷，并标记本次 DMA 启动已经完成清场。 */
void TestHalUartSendRequest(UART_HandleTypeDef *huart, uint32_t request)
{
  if ((huart != &test_uart) ||
      (request != UART_RXDATA_FLUSH_REQUEST))
  {
    test_hal_hook_ok = false;
  }

  test_flush_request_count++;
  test_start_prepared = true;
}

/** @brief 模拟 HAL 启动 circular DMA，并记录启动次数。 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart,
                                               uint8_t *buffer,
                                               uint16_t length)
{
  const uint32_t expected_clear_flags =
    UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF |
    UART_CLEAR_RTOF | UART_CLEAR_IDLEF;

  CHECK(huart == &test_uart);
  CHECK(buffer == test_dma_buffer);
  CHECK(length == sizeof(test_dma_buffer));
  CHECK(test_hal_hook_ok);
  CHECK(test_start_prepared);
  CHECK(test_last_cleared_flags == expected_clear_flags);
  CHECK(test_uart.ErrorCode == HAL_UART_ERROR_NONE);
  test_start_prepared = false;
  test_dma_start_count++;
  return test_hal_start_ok ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart)
{
  CHECK(huart == &test_uart);
  test_abort_count++;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_DeInit(UART_HandleTypeDef *huart)
{
  CHECK(huart == &test_uart);
  test_deinit_count++;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart)
{
  CHECK(huart == &test_uart);
  test_init_count++;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart,
                                    uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout_ms)
{
  (void)data;
  (void)length;
  (void)timeout_ms;
  return (huart == &test_uart) ? HAL_OK : HAL_ERROR;
}

/** @brief 由 HAL 回调入口发布当前 DMA 写位置。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);
/** @brief 由 HAL 错误入口发布 UART 错误位。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);

/** @brief 将一段递增数据写入 DMA 缓冲区，便于验证零拷贝 span 内容。 */
static void FillBuffer(uint8_t start_index, uint8_t count, uint8_t first_value)
{
  for (uint8_t offset = 0U; offset < count; ++offset)
  {
    test_dma_buffer[(uint8_t)(start_index + offset) & 0x07U] =
      (uint8_t)(first_value + offset);
  }
}

/**
 * @brief 验证初始化参数、ReceiveToIdle 启动和重复初始化幂等性。
 */
static int TestInitAndStart(PlatformUartDmaRx *instance)
{
  osThreadId_t owner = (osThreadId_t)(uintptr_t)0x1234U;

  CHECK(!PlatformUartDmaRx_Init(NULL, &test_uart, test_dma_buffer,
                                sizeof(test_dma_buffer), 1U, 2U));
  CHECK(!PlatformUartDmaRx_Init(instance, &test_uart, test_dma_buffer,
                                7U, 1U, 2U));
  CHECK(!PlatformUartDmaRx_Init(instance, &test_uart, test_dma_buffer,
                                sizeof(test_dma_buffer), 0U, 2U));
  CHECK(PlatformUartDmaRx_Init(instance, &test_uart, test_dma_buffer,
                               sizeof(test_dma_buffer), 1U, 2U));
  CHECK(PlatformUartDmaRx_Init(instance, &test_uart, test_dma_buffer,
                               sizeof(test_dma_buffer), 1U, 2U));
  CHECK(!PlatformUartDmaRx_Init(instance, &test_uart, test_dma_buffer,
                                sizeof(test_dma_buffer), 1U, 4U));
  CHECK(!PlatformUartDmaRx_Start(instance, NULL));

  test_hal_start_ok = true;
  CHECK(PlatformUartDmaRx_Start(instance, owner));
  CHECK(instance->started);
  CHECK(test_dma_start_count == 1U);
  CHECK(test_clear_flags_count == 1U);
  CHECK(test_flush_request_count == 1U);
  CHECK(PlatformUartDmaRx_Available(instance) == 0U);
  return 0;
}

/**
 * @brief 验证半包消费和跨缓冲区末尾的双 span 零拷贝读取。
 */
static int TestSpansAndConsume(PlatformUartDmaRx *instance)
{
  const uint8_t *first;
  const uint8_t *second;
  size_t first_length;
  size_t second_length;
  uint8_t value;

  FillBuffer(0U, 5U, 1U);
  HAL_UARTEx_RxEventCallback(&test_uart, 5U);
  CHECK(PlatformUartDmaRx_Available(instance) == 5U);
  CHECK(test_last_signal == PLATFORM_UART_DMA_RX_SIGNAL_DATA);
  CHECK(PlatformUartDmaRx_Peek(instance, 0U, &value) && value == 1U);
  CHECK(PlatformUartDmaRx_Peek(instance, 4U, &value) && value == 5U);
  CHECK(!PlatformUartDmaRx_Peek(instance, 5U, &value));

  CHECK(PlatformUartDmaRx_Consume(instance, 3U));
  CHECK(PlatformUartDmaRx_Available(instance) == 2U);

  /* 物理写指针从 5 经过 7 回到 0，payload 因而拆成两个 span。 */
  FillBuffer(5U, 4U, 6U);
  HAL_UARTEx_RxEventCallback(&test_uart, 1U);
  CHECK(PlatformUartDmaRx_Available(instance) == 6U);
  CHECK(PlatformUartDmaRx_GetSpans(instance, 0U, 6U,
                                   &first, &first_length,
                                   &second, &second_length));
  CHECK(first_length == 5U && second_length == 1U);
  CHECK(first[0] == 4U && first[4] == 8U && second[0] == 9U);
  CHECK(!PlatformUartDmaRx_GetSpans(instance, 1U, 6U,
                                    &first, &first_length,
                                    &second, &second_length));
  CHECK(PlatformUartDmaRx_Consume(instance, 6U));
  CHECK(PlatformUartDmaRx_Available(instance) == 0U);
  return 0;
}

/**
 * @brief 验证 DMA 覆盖修剪只丢弃最旧数据，并保留最新一圈数据。
 */
static int TestOverrunTrim(PlatformUartDmaRx *instance)
{
  size_t dropped;
  uint8_t value;

  CHECK(PlatformUartDmaRx_Recover(instance));
  FillBuffer(0U, 4U, 20U);
  HAL_UARTEx_RxEventCallback(&test_uart, 4U);
  FillBuffer(4U, 4U, 24U);
  HAL_UARTEx_RxEventCallback(&test_uart, 0U);
  FillBuffer(0U, 4U, 28U);
  HAL_UARTEx_RxEventCallback(&test_uart, 4U);
  /* Available 对外钳位到一圈容量，TrimOverrun 仍能从累计量识别已覆盖 4 字节。 */
  CHECK(PlatformUartDmaRx_Available(instance) == 8U);
  CHECK(PlatformUartDmaRx_TrimOverrun(instance, &dropped));
  CHECK(dropped == 4U);
  CHECK(PlatformUartDmaRx_Available(instance) == 8U);
  CHECK(PlatformUartDmaRx_Peek(instance, 0U, &value) && value == 24U);
  CHECK(!PlatformUartDmaRx_TrimOverrun(instance, &dropped) && dropped == 0U);
  return 0;
}

/**
 * @brief 验证 UART 错误取出、恢复重启和波特率重配置路径。
 */
static int TestErrorsAndRecovery(PlatformUartDmaRx *instance)
{
  uint32_t errors;
  uint32_t starts_before;

  test_uart.ErrorCode = HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE |
                        HAL_UART_ERROR_DMA;
  HAL_UART_ErrorCallback(&test_uart);
  CHECK(test_error_signal_count == 1U);
  errors = PlatformUartDmaRx_TakeErrors(instance);
  CHECK(errors == (HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE |
                   HAL_UART_ERROR_DMA));
  CHECK(PlatformUartDmaRx_TakeErrors(instance) == 0U);
  CHECK(PlatformUartDmaRx_ErrorRequiresRecovery(errors));
  CHECK(PlatformUartDmaRx_ErrorRequiresRecovery(HAL_UART_ERROR_PE));
  CHECK(PlatformUartDmaRx_ErrorRequiresRecovery(HAL_UART_ERROR_NE));
  CHECK(PlatformUartDmaRx_ErrorRequiresRecovery(HAL_UART_ERROR_RTO));
  CHECK(!PlatformUartDmaRx_ErrorRequiresRecovery(0U));

  starts_before = test_dma_start_count;
  test_uart.ErrorCode = HAL_UART_ERROR_ORE;
  CHECK(PlatformUartDmaRx_Recover(instance));
  CHECK(test_abort_count != 0U);
  CHECK(test_dma_start_count == starts_before + 1U);
  CHECK(test_uart.ErrorCode == HAL_UART_ERROR_NONE);

  CHECK(PlatformUartDmaRx_ReconfigureBaud(instance, 921600U));
  CHECK(test_uart.Init.BaudRate == 921600U);
  CHECK(test_deinit_count != 0U && test_init_count != 0U);
  CHECK(!PlatformUartDmaRx_ReconfigureBaud(instance, 0U));
  return 0;
}

/** @brief 验证 DMA 实例注册表满时初始化状态完整回滚，重试不会假成功。 */
static int TestRegistryRollback(void)
{
  PlatformUartDmaRx extra_instances[3] = {0};
  PlatformUartDmaRx overflow_instance = {0};
  UART_HandleTypeDef extra_uarts[4] = {0};
  uint8_t extra_buffers[4][8] = {{0}};

  /* 主测试实例已占用一个槽位，这里再填满其余三个槽位。 */
  for (size_t index = 0U; index < 3U; ++index)
  {
    CHECK(PlatformUartDmaRx_Init(&extra_instances[index], &extra_uarts[index],
                                 extra_buffers[index],
                                 sizeof(extra_buffers[index]),
                                 0x10U + (uint32_t)index,
                                 0x20U + (uint32_t)index));
  }

  CHECK(!PlatformUartDmaRx_Init(&overflow_instance, &extra_uarts[3],
                                extra_buffers[3], sizeof(extra_buffers[3]),
                                0x30U, 0x40U));
  CHECK(!overflow_instance.initialized);
  CHECK(overflow_instance.huart == NULL);
  CHECK(!PlatformUartDmaRx_Init(&overflow_instance, &extra_uarts[3],
                                extra_buffers[3], sizeof(extra_buffers[3]),
                                0x30U, 0x40U));
  CHECK(!overflow_instance.initialized);
  return 0;
}

/**
 * @brief 运行通用 UART DMA ring 主机回归测试。
 */
int main(void)
{
  PlatformUartDmaRx instance = {0};

  memset(&test_uart, 0, sizeof(test_uart));
  memset(test_dma_buffer, 0, sizeof(test_dma_buffer));
  CHECK(TestInitAndStart(&instance) == 0);
  CHECK(TestSpansAndConsume(&instance) == 0);
  CHECK(TestOverrunTrim(&instance) == 0);
  CHECK(TestErrorsAndRecovery(&instance) == 0);
  CHECK(TestRegistryRollback() == 0);
  puts("platform_uart_dma_rx_test: PASS");
  return 0;
}
