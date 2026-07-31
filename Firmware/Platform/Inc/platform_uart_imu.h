/**
 * @file platform_uart_imu.h
 * @brief USART2 IMU 的 DMA circular ring、配置发送和错误恢复接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef PLATFORM_UART_IMU_H
#define PLATFORM_UART_IMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PLATFORM_UART_IMU_RX_BUFFER_SIZE  UINT32_C(1024)
#define PLATFORM_UART_IMU_SIGNAL_DATA     UINT32_C(0x00000001)
#define PLATFORM_UART_IMU_SIGNAL_ERROR    UINT32_C(0x00000002)

/** @brief 启动 USART2 的 1024 字节 DMA circular 接收环并绑定通知任务。 */
bool PlatformUartImu_Start(osThreadId_t owner_task);
/** @brief 在任务上下文停止并重新启动 USART2 DMA 接收。 */
bool PlatformUartImu_Recover(void);
/** @brief 设置 USART2 波特率；只允许在接收暂停或 provisioning 阶段调用。 */
bool PlatformUartImu_SetBaudRate(uint32_t baudrate);
/** @brief 以有限超时发送 IMU 配置帧，发送失败返回 false。 */
bool PlatformUartImu_Transmit(const uint8_t *data, size_t length,
                              uint32_t timeout_ms);
/** @brief 返回 DMA ring 中尚未交给 IMU 解析器的数据字节数。 */
size_t PlatformUartImu_Available(void);
/** @brief 在不推进消费游标的情况下查看 ring 的指定偏移字节。 */
bool PlatformUartImu_Peek(size_t offset, uint8_t *value);
bool PlatformUartImu_GetSpans(size_t offset, size_t length,
                              const uint8_t **first, size_t *first_length,
                              const uint8_t **second, size_t *second_length);
/** @brief 消费已解析字节；长度超过可用数据时拒绝操作。 */
bool PlatformUartImu_Consume(size_t length);
/** @brief 丢弃 ring 中最旧的溢出数据并返回丢弃字节数。 */
bool PlatformUartImu_TrimOverrun(size_t *dropped_bytes);
/** @brief 原子取出并清零 USART2 UART/DMA 错误计数。 */
uint32_t PlatformUartImu_TakeErrors(void);
/** @brief 判断错误位是否要求重新初始化 USART2 DMA 接收。 */
bool PlatformUartImu_ErrorRequiresRecovery(uint32_t errors);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_UART_IMU_H */
