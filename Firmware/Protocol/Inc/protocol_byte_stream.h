/**
 * @file protocol_byte_stream.h
 * @brief 面向 DMA 环形缓冲区的双 span 字节流基础类型。
 *
 * 这里不定义任何业务帧、文件或图片协议，只描述协议解析器访问环形缓冲区
 * 所需的最小零拷贝接口。具体帧格式由上层协议模块负责。
 */
#ifndef PROTOCOL_BYTE_STREAM_H
#define PROTOCOL_BYTE_STREAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 跨 ring 环回的只读字节片段，指针只在本次解析回调期间有效。 */
typedef struct
{
  /** 环形缓冲区中连续可读字节的起始地址。 */
  const uint8_t *data;
  /** 该片段长度，单位 byte。 */
  size_t length;
} ProtocolByteSpan;

/**
 * @brief 协议解析器访问 DMA 环形缓冲区的最小流接口。
 *
 * 解析器先通过 peek 确认固定头和长度，再通过 get_spans 直接读取 payload，
 * 只有完整帧校验并完成回调后才调用 consume 推进消费者游标。
 */
typedef struct
{
  /** 传给以下回调的底层对象，例如 UART DMA 实例。 */
  void *context;
  size_t (*available)(void *context); /**< 返回未消费字节数。 */
  bool (*peek)(void *context, size_t offset, uint8_t *value); /**< 查看偏移字节。 */
  bool (*get_spans)(void *context, size_t offset, size_t length,
                    ProtocolByteSpan spans[2], size_t *span_count);
  bool (*consume)(void *context, size_t length); /**< 成功处理后消费字节。 */
} ProtocolStreamSource;

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_BYTE_STREAM_H */
