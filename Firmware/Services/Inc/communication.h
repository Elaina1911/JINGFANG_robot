/**
 * @file communication.h
 * @brief USART3 上位机通信服务入口和诊断统计。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /** 通过协议 CRC/长度校验并进入业务层的帧数。 */
  uint32_t valid_frames;
  uint32_t length_errors;
  uint32_t crc_errors;
  uint32_t version_errors;
  /** UART 错误回调次数。 */
  uint32_t uart_error_events;
  /** DMA 覆盖后丢弃的最旧字节数。 */
  uint32_t dma_overrun_bytes;
} CommunicationStats;

/** @brief 创建通信任务并初始化协议 parser。 */
bool Communication_Start(uint16_t max_fragment_length);
/** @brief 读取协议、UART 和 DMA 统计快照。 */
CommunicationStats Communication_GetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* COMMUNICATION_H */
