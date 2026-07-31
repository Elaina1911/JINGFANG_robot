#ifndef PLATFORM_UART_DMA_RX_H
#define PLATFORM_UART_DMA_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"
#include "dma_ring_cursor.h"
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PLATFORM_UART_DMA_RX_SIGNAL_DATA  UINT32_C(0x00000001)
#define PLATFORM_UART_DMA_RX_SIGNAL_ERROR UINT32_C(0x00000002)

typedef struct
{
  UART_HandleTypeDef *huart;
  uint8_t *dma_buffer;
  uint16_t dma_buffer_size;
  DmaRingCursor cursor;
  osThreadId_t owner_task;
  uint32_t data_signal;
  uint32_t error_signal;
  volatile uint32_t pending_errors;
  bool initialized;
  bool started;
} PlatformUartDmaRx;

/**
 * @brief 初始化一个 DMA 环形接收实例。
 * @param instance  接收实例。
 * @param huart     绑定的 UART 句柄。
 * @param dma_buffer DMA 接收缓冲区。
 * @param dma_buffer_size 缓冲区大小，必须为 2 的幂。
 * @param data_signal 数据到达时通知任务的线程标志位。
 * @param error_signal 错误到达时通知任务的线程标志位。
 * @retval true 成功。
 */
bool PlatformUartDmaRx_Init(PlatformUartDmaRx *instance,
                            UART_HandleTypeDef *huart,
                            uint8_t *dma_buffer,
                            uint16_t dma_buffer_size,
                            uint32_t data_signal,
                            uint32_t error_signal);

/**
 * @brief 启动 DMA 环形接收。
 * @param instance 接收实例。
 * @param owner_task 负责消费数据的任务句柄。
 * @retval true 成功。
 */
bool PlatformUartDmaRx_Start(PlatformUartDmaRx *instance,
                             osThreadId_t owner_task);

/**
 * @brief 恢复接收链路并重新启动 DMA。
 * @param instance 接收实例。
 * @retval true 成功。
 */
bool PlatformUartDmaRx_Recover(PlatformUartDmaRx *instance);

/**
 * @brief 动态修改 UART 波特率并重新启动 DMA。
 * @param instance 接收实例。
 * @param baudrate 新波特率。
 * @retval true 成功。
 */
bool PlatformUartDmaRx_ReconfigureBaud(PlatformUartDmaRx *instance,
                                       uint32_t baudrate);

size_t PlatformUartDmaRx_Available(const PlatformUartDmaRx *instance);
bool PlatformUartDmaRx_Peek(const PlatformUartDmaRx *instance, size_t offset,
                           uint8_t *value);
bool PlatformUartDmaRx_GetSpans(const PlatformUartDmaRx *instance,
                                size_t offset, size_t length,
                                const uint8_t **first, size_t *first_length,
                                const uint8_t **second, size_t *second_length);
bool PlatformUartDmaRx_Consume(PlatformUartDmaRx *instance, size_t length);
bool PlatformUartDmaRx_TrimOverrun(PlatformUartDmaRx *instance,
                                   size_t *dropped_bytes);
uint32_t PlatformUartDmaRx_TakeErrors(PlatformUartDmaRx *instance);
bool PlatformUartDmaRx_ErrorRequiresRecovery(uint32_t errors);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_UART_DMA_RX_H */
