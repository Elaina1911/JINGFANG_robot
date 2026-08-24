/**
 * @file platform_uart_rx.c
 * @brief 上位机通信 UART DMA ring 的板级包装。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明模块边界、状态流转和错误处理。
 */
#include "platform_uart_rx.h"

#include "main.h"
#include "platform_communication_uart.h"
#include "platform_uart_dma_rx.h"


#if defined(__GNUC__)
__attribute__((section(".dma_buffer.communication_rx"), aligned(32)))
#endif
static uint8_t rx_dma_buffer[PLATFORM_UART_RX_BUFFER_SIZE];

static PlatformUartDmaRx rx_instance;

/** @brief 初始化所选通信 UART 的 DMA ring 并启动 ReceiveToIdle 接收。 */
bool PlatformUartRx_Start(osThreadId_t owner_task)
{
  if (!PlatformUartDmaRx_Init(&rx_instance,
                              PlatformCommunicationUart_Handle(), rx_dma_buffer,
                              (uint16_t)PLATFORM_UART_RX_BUFFER_SIZE,
                              PLATFORM_UART_RX_SIGNAL_DATA,
                              PLATFORM_UART_RX_SIGNAL_ERROR))
  {
    return false;
  }

  return PlatformUartDmaRx_Start(&rx_instance, owner_task);
}

/** @brief 清错并重启通信 UART DMA，丢弃恢复前残留数据。 */
bool PlatformUartRx_Recover(void)
{
  return PlatformUartDmaRx_Recover(&rx_instance);
}

/** @brief 返回通信 UART ring 当前可读字节数。 */
size_t PlatformUartRx_Available(void)
{
  return PlatformUartDmaRx_Available(&rx_instance);
}

/** @brief 查看通信 UART ring 字节，不消费。 */
bool PlatformUartRx_Peek(size_t offset, uint8_t *value)
{
  return PlatformUartDmaRx_Peek(&rx_instance, offset, value);
}

/** @brief 获取通信 UART ring 零拷贝双 span。 */
bool PlatformUartRx_GetSpans(size_t offset, size_t length,
                             const uint8_t **first, size_t *first_length,
                             const uint8_t **second, size_t *second_length)
{
  return PlatformUartDmaRx_GetSpans(&rx_instance, offset, length, first,
                                    first_length, second, second_length);
}

/** @brief 消费协议解析器已处理的通信 UART 字节。 */
bool PlatformUartRx_Consume(size_t length)
{
  return PlatformUartDmaRx_Consume(&rx_instance, length);
}

/** @brief 修剪通信 UART DMA overrun 的最旧数据。 */
bool PlatformUartRx_TrimOverrun(size_t *dropped_bytes)
{
  return PlatformUartDmaRx_TrimOverrun(&rx_instance, dropped_bytes);
}

/** @brief 取出并清空通信 UART HAL 错误位。 */
uint32_t PlatformUartRx_TakeErrors(void)
{
  return PlatformUartDmaRx_TakeErrors(&rx_instance);
}

/** @brief 判断通信 UART 错误位是否必须重启 DMA。 */
bool PlatformUartRx_ErrorRequiresRecovery(uint32_t errors)
{
  return PlatformUartDmaRx_ErrorRequiresRecovery(errors);
}
