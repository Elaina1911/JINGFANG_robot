/**
 * @file platform_uart_dma_rx.h
 * @brief UART DMA circular 环形接收的可复用平台接口。
 *
 * 一个实例对应一个 UART、一个 DMA 缓冲区和一个消费任务。ISR 是唯一生产者，
 * owner_task 是唯一消费者；协议层通过 Peek/GetSpans/Consume 完成零拷贝解析。
 */
#ifndef PLATFORM_UART_DMA_RX_H
#define PLATFORM_UART_DMA_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdatomic.h>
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
  /** 绑定的 HAL UART 句柄；全局回调通过它路由到本实例。 */
  UART_HandleTypeDef *huart;
  /** DMA circular 实际写入的缓冲区；必须位于 DMA 可访问内存。 */
  uint8_t *dma_buffer;
  /** DMA 缓冲区容量，单位 byte，要求为 2 的幂。 */
  uint16_t dma_buffer_size;
  /** ISR 生产游标和任务消费游标；只允许按单生产者/单消费者规则访问。 */
  DmaRingCursor cursor;
  /** 唯一消费该 ring 的任务句柄，ISR 用于发送线程标志。 */
  osThreadId_t owner_task;
  /** 收到数据时置位的线程标志。 */
  uint32_t data_signal;
  /** UART/DMA 错误时置位的线程标志。 */
  uint32_t error_signal;
  /** ISR 累计的 HAL 错误位；任务通过 TakeErrors 原子取走并清零。 */
  _Atomic uint32_t pending_errors;
  /** 已完成全局回调注册和参数绑定。 */
  bool initialized;
  /** DMA circular 当前正在运行；恢复失败时保持 false。 */
  _Atomic bool started;
} PlatformUartDmaRx;

/**
 * @brief 初始化一个 DMA 环形接收实例。
 * @param instance  接收实例。
 * @param huart     绑定的 UART 句柄。
 * @param dma_buffer DMA 接收缓冲区。
 * @param dma_buffer_size 缓冲区大小，必须为 2 的幂。
 * @param data_signal 数据到达时通知任务的线程标志位。
 * @param error_signal 错误到达时通知任务的线程标志位。
 * @retval true 绑定成功，或实例已以完全相同参数初始化。
 * @retval false 参数非法、容量不是 2 的幂或注册表已满。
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
 * @retval true DMA 已启动。
 * @retval false 参数无效或 HAL 启动失败。
 */
bool PlatformUartDmaRx_Start(PlatformUartDmaRx *instance,
                             osThreadId_t owner_task);

/**
 * @brief 恢复接收链路并重新启动 DMA。
 * @param instance 接收实例。
 * @retval true 错误状态已清理且 DMA 已重新启动。
 */
bool PlatformUartDmaRx_Recover(PlatformUartDmaRx *instance);

/**
 * @brief 动态修改 UART 波特率并重新启动 DMA。
 * @param instance 接收实例。
 * @param baudrate 新波特率。
 * @retval true UART 重初始化成功；已有 owner_task 时还要求 DMA 重启成功。
 */
bool PlatformUartDmaRx_ReconfigureBaud(PlatformUartDmaRx *instance,
                                       uint32_t baudrate);

/**
 * @brief 返回当前可读取字节数。
 * @note 若真实积压超过容量，返回值会钳位到容量；任务应先调用 TrimOverrun。
 */
size_t PlatformUartDmaRx_Available(const PlatformUartDmaRx *instance);

/** @brief 只读查看消费者游标后 offset 处的字节，不推进游标。 */
bool PlatformUartDmaRx_Peek(const PlatformUartDmaRx *instance, size_t offset,
                           uint8_t *value);

/**
 * @brief 获取指定可读区间对应的一个或两个 DMA 原始内存片段。
 * @note 片段在 Consume、TrimOverrun 或恢复接收后失效。
 */
bool PlatformUartDmaRx_GetSpans(const PlatformUartDmaRx *instance,
                                size_t offset, size_t length,
                                const uint8_t **first, size_t *first_length,
                                const uint8_t **second, size_t *second_length);

/** @brief 消费 length 个已处理字节；超过当前可读长度时拒绝。 */
bool PlatformUartDmaRx_Consume(PlatformUartDmaRx *instance, size_t length);

/** @brief 丢弃已被 DMA 覆盖的最旧数据，并返回丢弃字节数。 */
bool PlatformUartDmaRx_TrimOverrun(PlatformUartDmaRx *instance,
                                   size_t *dropped_bytes);

/** @brief 原子取出并清空 ISR 累计的 HAL UART 错误位。 */
uint32_t PlatformUartDmaRx_TakeErrors(PlatformUartDmaRx *instance);

/**
 * @brief 判断 UART 错误位是否要求中止并重启 DMA 接收。
 * @note DMAR 模式下 PE/NE/FE/ORE/RTO/DMA 都可能使 HAL 终止当前 RX。
 */
bool PlatformUartDmaRx_ErrorRequiresRecovery(uint32_t errors);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_UART_DMA_RX_H */
