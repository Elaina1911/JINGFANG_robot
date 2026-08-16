/**
 * @file platform_uart_rx.h
 * @brief USART3 上位机通信的 DMA circular ring 和任务通知接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef PLATFORM_UART_RX_H
#define PLATFORM_UART_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PLATFORM_UART_RX_BUFFER_SIZE  UINT32_C(1024)
#define PLATFORM_UART_RX_SIGNAL_DATA   UINT32_C(0x00000001)
#define PLATFORM_UART_RX_SIGNAL_ERROR  UINT32_C(0x00000002)

/** @brief 启动 USART3 上位机通信的 DMA circular 接收环。 */
bool PlatformUartRx_Start(osThreadId_t owner_task);
/** @brief 在任务上下文恢复 USART3 的 DMA 接收状态。 */
bool PlatformUartRx_Recover(void);
/** @brief 返回上位机串口 ring 尚未消费的字节数。 */
size_t PlatformUartRx_Available(void);
/** @brief 读取 ring 中指定偏移的字节，不改变消费游标。 */
bool PlatformUartRx_Peek(size_t offset, uint8_t *value);
bool PlatformUartRx_GetSpans(size_t offset, size_t length,
                             const uint8_t **first, size_t *first_length,
                             const uint8_t **second, size_t *second_length);
/** @brief 消费已完成协议解析的字节。 */
bool PlatformUartRx_Consume(size_t length);
/** @brief 处理 ring overrun，丢弃最旧数据并报告丢弃量。 */
bool PlatformUartRx_TrimOverrun(size_t *dropped_bytes);
/** @brief 原子取出并清零 USART3 错误事件计数。 */
uint32_t PlatformUartRx_TakeErrors(void);
/** @brief 判断 USART3 UART/DMA 错误是否需要执行接收恢复。 */
bool PlatformUartRx_ErrorRequiresRecovery(uint32_t errors);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_UART_RX_H */
