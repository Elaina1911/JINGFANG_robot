/**
 * @file platform_uart_imu.c
 * @brief USART2 IMU 专用 UART DMA ring 绑定（PD5 TX、PD6 RX）。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明模块边界、状态流转和错误处理。
 */
#include "platform_uart_imu.h"

#include "main.h"
#include "platform_uart_dma_rx.h"
#include "usart.h"

#if defined(__GNUC__)
__attribute__((section(".dma_buffer.usart2_rx"), aligned(32)))
#endif
static uint8_t imu_rx_dma_buffer[PLATFORM_UART_IMU_RX_BUFFER_SIZE];

static PlatformUartDmaRx imu_rx_instance;

/** @brief 初始化 1024 字节 DMA ring 并启动 USART2 ReceiveToIdle 接收。 */
bool PlatformUartImu_Start(osThreadId_t owner_task)
{
  if (!PlatformUartDmaRx_Init(&imu_rx_instance, &huart2, imu_rx_dma_buffer,
                              (uint16_t)PLATFORM_UART_IMU_RX_BUFFER_SIZE,
                              PLATFORM_UART_IMU_SIGNAL_DATA,
                              PLATFORM_UART_IMU_SIGNAL_ERROR))
  {
    return false;
  }

  return PlatformUartDmaRx_Start(&imu_rx_instance, owner_task);
}

/** @brief 清错并重启 USART2 DMA 接收，丢弃恢复前残留字节。 */
bool PlatformUartImu_Recover(void)
{
  return PlatformUartDmaRx_Recover(&imu_rx_instance);
}

/** @brief 在任务上下文重配 USART2 波特率并按已绑定状态重启 DMA。 */
bool PlatformUartImu_SetBaudRate(uint32_t baudrate)
{
  return PlatformUartDmaRx_ReconfigureBaud(&imu_rx_instance, baudrate);
}

/** @brief 以有限 HAL 超时发送一条低频 IMU 配置命令。 */
bool PlatformUartImu_Transmit(const uint8_t *data, size_t length,
                              uint32_t timeout_ms)
{
  if ((data == NULL) || (length == 0U) || (length > UINT16_MAX))
  {
    return false;
  }

  return HAL_UART_Transmit(&huart2, (uint8_t *)data, (uint16_t)length,
                           timeout_ms) == HAL_OK;
}

/** @brief 返回 USART2 DMA ring 当前可读字节数。 */
size_t PlatformUartImu_Available(void)
{
  return PlatformUartDmaRx_Available(&imu_rx_instance);
}

/** @brief 查看 USART2 ring 指定偏移字节，不消费。 */
bool PlatformUartImu_Peek(size_t offset, uint8_t *value)
{
  return PlatformUartDmaRx_Peek(&imu_rx_instance, offset, value);
}

/** @brief 获取 USART2 ring 的零拷贝双 span。 */
bool PlatformUartImu_GetSpans(size_t offset, size_t length,
                              const uint8_t **first, size_t *first_length,
                              const uint8_t **second, size_t *second_length)
{
  return PlatformUartDmaRx_GetSpans(&imu_rx_instance, offset, length, first,
                                    first_length, second, second_length);
}

/** @brief 消费 IMU parser 已处理的 USART2 字节。 */
bool PlatformUartImu_Consume(size_t length)
{
  return PlatformUartDmaRx_Consume(&imu_rx_instance, length);
}

/** @brief 修剪 USART2 DMA overrun 的最旧数据。 */
bool PlatformUartImu_TrimOverrun(size_t *dropped_bytes)
{
  return PlatformUartDmaRx_TrimOverrun(&imu_rx_instance, dropped_bytes);
}

/** @brief 取出并清空 USART2 HAL 错误位。 */
uint32_t PlatformUartImu_TakeErrors(void)
{
  return PlatformUartDmaRx_TakeErrors(&imu_rx_instance);
}

/** @brief 判断 USART2 错误位是否必须重启 DMA。 */
bool PlatformUartImu_ErrorRequiresRecovery(uint32_t errors)
{
  return PlatformUartDmaRx_ErrorRequiresRecovery(errors);
}
