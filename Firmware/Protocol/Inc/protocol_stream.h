/**
 * @file protocol_stream.h
 * @brief 历史分片数据流的双 span 解析接口；当前底盘协议不启用图传。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef PROTOCOL_STREAM_H
#define PROTOCOL_STREAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 历史数据流测试协议；当前底盘 UART 协议不启用图片/文件传输。 */
#define PROTOCOL_HEADER_FIRST          UINT8_C(0xAA)
#define PROTOCOL_HEADER_SECOND         UINT8_C(0x55)
#define PROTOCOL_DATA_PREFIX_SIZE      10U
#define PROTOCOL_DATA_CRC_SIZE          2U
#define PROTOCOL_DATA_FRAME_OVERHEAD   12U

/** @brief 跨 ring 环回的只读字节片段。 */
typedef struct
{
  const uint8_t *data;
  size_t length;
} ProtocolByteSpan;

/**
 * @brief 历史分片解析器使用的最小流接口。
 * @deprecated 当前产品串口协议不传图片，此接口仅保留已有测试兼容性。
 */
typedef struct
{
  void *context;
  size_t (*available)(void *context); /**< 返回未消费字节数。 */
  bool (*peek)(void *context, size_t offset, uint8_t *value); /**< 查看偏移字节。 */
  bool (*get_spans)(void *context, size_t offset, size_t length,
                    ProtocolByteSpan spans[2], size_t *span_count);
  bool (*consume)(void *context, size_t length); /**< 成功处理后消费字节。 */
} ProtocolStreamSource;

typedef struct
{
  uint32_t file_size;
  uint16_t fragment_index;
  uint16_t data_length;
  ProtocolByteSpan data[2];
  size_t data_span_count;
} ProtocolDataFrameView;

typedef enum
{
  PROTOCOL_DATA_EVENT_FRAME = 0,
  PROTOCOL_DATA_EVENT_LENGTH_ERROR,
  PROTOCOL_DATA_EVENT_CRC_ERROR
} ProtocolDataEventType;

typedef struct
{
  ProtocolDataEventType type;
  ProtocolDataFrameView frame;
  uint16_t fragment_index;
  uint16_t declared_data_length;
  uint16_t received_crc;
  uint16_t calculated_crc;
} ProtocolDataEvent;

typedef struct
{
  uint32_t valid_frames;
  uint32_t length_errors;
  uint32_t crc_errors;
  uint32_t discarded_bytes;
} ProtocolDataParserStats;

typedef struct
{
  uint16_t max_data_length;
  ProtocolDataParserStats stats;
} ProtocolDataParser;

typedef void (*ProtocolDataEventCallback)(const ProtocolDataEvent *event,
                                          void *context);

bool ProtocolDataParser_Init(ProtocolDataParser *parser,
                             uint16_t max_data_length);
size_t ProtocolDataParser_Process(ProtocolDataParser *parser,
                                  ProtocolStreamSource *source,
                                  ProtocolDataEventCallback callback,
                                  void *callback_context);
ProtocolDataParserStats ProtocolDataParser_GetStats(
    const ProtocolDataParser *parser);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_STREAM_H */
