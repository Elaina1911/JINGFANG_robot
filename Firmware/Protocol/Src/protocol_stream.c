/**
 * @file protocol_stream.c
 * @brief 兼容数据分片流的 CRC/双 span 解析器。
 *
 * 该解析器保留用于历史分片数据测试；当前底盘串口协议不启用图像传输。实现
 * 仍展示同一套半包、粘包、错头、超长长度、CRC 错误和跨环零拷贝处理方式。
 */
#include "protocol_stream.h"

#include "protocol_crc.h"

/** @brief 检查分片流是否提供完整读取、span 和消费回调。 */
static bool ProtocolStream_IsValid(const ProtocolStreamSource *source)
{
  return (source != NULL) && (source->available != NULL) &&
         (source->peek != NULL) && (source->get_spans != NULL) &&
         (source->consume != NULL);
}

/** @brief 通过 peek 读取大端 16 位分片索引或长度字段。 */
static bool ProtocolStream_ReadU16Be(ProtocolStreamSource *source,
                                     size_t offset, uint16_t *value)
{
  uint8_t high;
  uint8_t low;

  if ((value == NULL) || !source->peek(source->context, offset, &high) ||
      !source->peek(source->context, offset + 1U, &low))
  {
    return false;
  }

  *value = (uint16_t)(((uint16_t)high << 8U) | low);
  return true;
}

/** @brief 通过 peek 读取小端 CRC 字段。 */
static bool ProtocolStream_ReadU16Le(ProtocolStreamSource *source,
                                     size_t offset, uint16_t *value)
{
  uint8_t low;
  uint8_t high;

  if ((value == NULL) || !source->peek(source->context, offset, &low) ||
      !source->peek(source->context, offset + 1U, &high))
  {
    return false;
  }

  *value = (uint16_t)(((uint16_t)high << 8U) | low);
  return true;
}

/** @brief 通过 peek 读取大端 32 位文件/数据总长度。 */
static bool ProtocolStream_ReadU32Be(ProtocolStreamSource *source,
                                     size_t offset, uint32_t *value)
{
  uint8_t bytes[4];

  if (value == NULL)
  {
    return false;
  }

  for (size_t index = 0U; index < sizeof(bytes); ++index)
  {
    if (!source->peek(source->context, offset + index, &bytes[index]))
    {
      return false;
    }
  }

  *value = ((uint32_t)bytes[0] << 24U) |
           ((uint32_t)bytes[1] << 16U) |
           ((uint32_t)bytes[2] << 8U) |
           bytes[3];
  return true;
}

/** @brief 获取分片 payload 的一或两段零拷贝 span。 */
static bool ProtocolStream_GetSpans(ProtocolStreamSource *source,
                                    size_t offset, size_t length,
                                    ProtocolByteSpan spans[2],
                                    size_t *span_count)
{
  if ((spans == NULL) || (span_count == NULL))
  {
    return false;
  }

  if (length == 0U)
  {
    spans[0].data = NULL;
    spans[0].length = 0U;
    spans[1].data = NULL;
    spans[1].length = 0U;
    *span_count = 0U;
    return true;
  }

  return source->get_spans(source->context, offset, length, spans,
                           span_count) &&
         ((*span_count == 1U) || (*span_count == 2U));
}

/** @brief 对分片帧前缀和 DATA 计算 CRC16-Modbus。 */
static bool ProtocolStream_CalculateCrc(ProtocolStreamSource *source,
                                        size_t length, uint16_t *crc)
{
  ProtocolByteSpan spans[2];
  size_t span_count;

  if (!ProtocolStream_GetSpans(source, 0U, length, spans, &span_count))
  {
    return false;
  }

  if (span_count == 1U)
  {
    return ProtocolCrc16_CalculateSegments(
        spans[0].data, spans[0].length, NULL, 0U, crc);
  }

  return ProtocolCrc16_CalculateSegments(
      spans[0].data, spans[0].length,
      spans[1].data, spans[1].length, crc);
}

/** @brief 错头/坏 CRC 时丢弃一个字节并累计重同步统计。 */
static bool ProtocolStream_DiscardOne(ProtocolDataParser *parser,
                                      ProtocolStreamSource *source)
{
  if (!source->consume(source->context, 1U))
  {
    return false;
  }

  parser->stats.discarded_bytes++;
  return true;
}

/** @brief 初始化历史分片解析器和错误统计。 */
bool ProtocolDataParser_Init(ProtocolDataParser *parser,
                             uint16_t max_data_length)
{
  if ((parser == NULL) || (max_data_length == 0U))
  {
    return false;
  }

  parser->max_data_length = max_data_length;
  parser->stats.valid_frames = 0U;
  parser->stats.length_errors = 0U;
  parser->stats.crc_errors = 0U;
  parser->stats.discarded_bytes = 0U;
  return true;
}

/**
 * @brief 解析历史 `AA 55` 分片帧并通过回调发布数据 span。
 * @note 当前产品协议不使用该接口传图，仅保留为独立数据流组件。
 */
size_t ProtocolDataParser_Process(ProtocolDataParser *parser,
                                  ProtocolStreamSource *source,
                                  ProtocolDataEventCallback callback,
                                  void *callback_context)
{
  size_t event_count = 0U;

  if ((parser == NULL) || !ProtocolStream_IsValid(source))
  {
    return 0U;
  }

  for (;;)
  {
    ProtocolDataEvent event = {0};
    size_t available = source->available(source->context);
    size_t frame_size;
    uint8_t first;
    uint8_t second;

    if (available == 0U)
    {
      return event_count;
    }

    if (!source->peek(source->context, 0U, &first))
    {
      return event_count;
    }

    if (first != PROTOCOL_HEADER_FIRST)
    {
      if (!ProtocolStream_DiscardOne(parser, source))
      {
        return event_count;
      }
      continue;
    }

    if (available < 2U)
    {
      return event_count;
    }

    if (!source->peek(source->context, 1U, &second))
    {
      return event_count;
    }

    if (second != PROTOCOL_HEADER_SECOND)
    {
      if (!ProtocolStream_DiscardOne(parser, source))
      {
        return event_count;
      }
      continue;
    }

    if (available < PROTOCOL_DATA_PREFIX_SIZE)
    {
      return event_count;
    }

    if (!ProtocolStream_ReadU16Be(source, 6U, &event.fragment_index) ||
        !ProtocolStream_ReadU16Be(source, 8U,
                                  &event.declared_data_length))
    {
      return event_count;
    }

    if (event.declared_data_length > parser->max_data_length)
    {
      event.type = PROTOCOL_DATA_EVENT_LENGTH_ERROR;
      parser->stats.length_errors++;
      if (callback != NULL)
      {
        callback(&event, callback_context);
      }
      event_count++;
      if (!ProtocolStream_DiscardOne(parser, source))
      {
        return event_count;
      }
      continue;
    }

    frame_size = PROTOCOL_DATA_FRAME_OVERHEAD +
                 event.declared_data_length;
    if (available < frame_size)
    {
      return event_count;
    }

    if (!ProtocolStream_ReadU16Le(
            source, PROTOCOL_DATA_PREFIX_SIZE +
                        event.declared_data_length,
            &event.received_crc) ||
        !ProtocolStream_CalculateCrc(
            source, PROTOCOL_DATA_PREFIX_SIZE +
                        event.declared_data_length,
            &event.calculated_crc))
    {
      return event_count;
    }

    if (event.received_crc != event.calculated_crc)
    {
      event.type = PROTOCOL_DATA_EVENT_CRC_ERROR;
      parser->stats.crc_errors++;
      if (callback != NULL)
      {
        callback(&event, callback_context);
      }
      event_count++;
      if (!ProtocolStream_DiscardOne(parser, source))
      {
        return event_count;
      }
      continue;
    }

    event.type = PROTOCOL_DATA_EVENT_FRAME;
    event.frame.fragment_index = event.fragment_index;
    event.frame.data_length = event.declared_data_length;
    if (!ProtocolStream_ReadU32Be(source, 2U, &event.frame.file_size) ||
        !ProtocolStream_GetSpans(source, PROTOCOL_DATA_PREFIX_SIZE,
                                 event.frame.data_length, event.frame.data,
                                 &event.frame.data_span_count))
    {
      return event_count;
    }

    if (callback != NULL)
    {
      callback(&event, callback_context);
    }
    parser->stats.valid_frames++;
    event_count++;

    if (!source->consume(source->context, frame_size))
    {
      return event_count;
    }
  }
}

/** @brief 读取历史分片解析统计。 */
ProtocolDataParserStats ProtocolDataParser_GetStats(
    const ProtocolDataParser *parser)
{
  ProtocolDataParserStats empty = {0};

  return (parser == NULL) ? empty : parser->stats;
}
