/**
 * @file chassis_protocol.c
 * @brief 底盘串口协议的零拷贝编码与流式解析实现。
 *
 * 线上帧格式为 `AA 55 VER TYPE SEQ FLAGS LEN_LE PAYLOAD CRC_LE`。CRC 使用
 * CRC16-Modbus，覆盖 VER 至 PAYLOAD；解析器直接读取 DMA 环形缓冲区提供的
 * 一个或两个 span，不为完整 payload 建立中间副本。
 */
#include "chassis_protocol.h"

#include <string.h>

#include "protocol_crc.h"

/**
 * @brief 检查协议流源是否提供了解析器所需的全部读取和消费操作。
 * @param source 待检查的流源。
 * @return 所有必要回调均有效时返回 true，否则返回 false。
 */
static bool ChassisProtocol_IsSourceValid(const ProtocolStreamSource *source)
{
  return (source != NULL) && (source->available != NULL) &&
         (source->peek != NULL) && (source->get_spans != NULL) &&
         (source->consume != NULL);
}

/**
 * @brief 从最多两个跨环 span 中按偏移复制指定长度的数据。
 * @return 参数有效且请求范围完整存在时返回 true。
 */
static bool ChassisProtocol_CopyFromSpans(const ProtocolByteSpan spans[2],
                                          size_t span_count,
                                          size_t offset,
                                          void *destination,
                                          size_t length)
{
  uint8_t *out = (uint8_t *)destination;
  size_t remaining = length;
  size_t skipped = offset;

  if ((spans == NULL) || (destination == NULL))
  {
    return false;
  }

  for (size_t index = 0U; (index < span_count) && (remaining > 0U); ++index)
  {
    const ProtocolByteSpan *span = &spans[index];
    size_t start;
    size_t copied;

    if ((span->data == NULL) || (span->length == 0U))
    {
      continue;
    }

    if (skipped >= span->length)
    {
      skipped -= span->length;
      continue;
    }

    start = skipped;
    copied = span->length - start;
    if (copied > remaining)
    {
      copied = remaining;
    }

    memcpy(out, &span->data[start], copied);
    out += copied;
    remaining -= copied;
    skipped = 0U;
  }

  return remaining == 0U;
}

/**
 * @brief 从跨环 span 中读取一个最长 8 字节的小端标量。
 * @note STM32H7 为小端架构，因此复制到同类型对象即可完成小端解码。
 */
static bool ChassisProtocol_ReadLittleEndian(const ProtocolByteSpan spans[2],
                                             size_t span_count,
                                             size_t offset,
                                             void *value,
                                             size_t value_length)
{
  uint8_t buffer[8];

  if ((value == NULL) || (value_length == 0U) || (value_length > sizeof(buffer)) ||
      !ChassisProtocol_CopyFromSpans(spans, span_count, offset, buffer,
                                     value_length))
  {
    return false;
  }

  memcpy(value, buffer, value_length);
  return true;
}

/**
 * @brief 请求流源提供指定帧区间对应的一个或两个零拷贝 span。
 * @note 返回的 span 只在底层消费者游标推进前有效。
 */
static bool ChassisProtocol_GetFrameSpans(ProtocolStreamSource *source,
                                          size_t offset,
                                          size_t length,
                                          ProtocolByteSpan spans[2],
                                          size_t *span_count)
{
  if ((spans == NULL) || (span_count == NULL))
  {
    return false;
  }

  spans[0].data = NULL;
  spans[0].length = 0U;
  spans[1].data = NULL;
  spans[1].length = 0U;
  *span_count = 0U;

  if (length == 0U)
  {
    return true;
  }

  return source->get_spans(source->context, offset, length, spans,
                           span_count) &&
         ((*span_count == 1U) || (*span_count == 2U));
}

/**
 * @brief 对 VER 至 PAYLOAD 区间计算 CRC16-Modbus，支持跨环双 span。
 */
static bool ChassisProtocol_CalculateCrc(ProtocolStreamSource *source,
                                         size_t length,
                                         uint16_t *crc)
{
  ProtocolByteSpan spans[2];
  size_t span_count;

  if (!ChassisProtocol_GetFrameSpans(source, 2U, length, spans, &span_count))
  {
    return false;
  }

  if (span_count == 1U)
  {
    return ProtocolCrc16_CalculateSegments(spans[0].data, spans[0].length,
                                           NULL, 0U, crc);
  }

  return ProtocolCrc16_CalculateSegments(spans[0].data, spans[0].length,
                                         spans[1].data, spans[1].length, crc);
}

/**
 * @brief 丢弃一个无法归属到有效帧的字节，并累计重同步统计。
 */
static bool ChassisProtocol_DiscardOne(ChassisProtocolParser *parser,
                                       ProtocolStreamSource *source)
{
  if (!source->consume(source->context, 1U))
  {
    return false;
  }

  parser->stats.discarded_bytes++;
  return true;
}

/**
 * @brief 一次性消费已经完成校验和回调处理的整帧数据。
 */
static bool ChassisProtocol_ConsumeFrame(ProtocolStreamSource *source,
                                         size_t frame_size)
{
  return source->consume(source->context, frame_size);
}

/**
 * @brief 查询协议类型是否已实现，并给出该类型固定的 payload 长度。
 * @param type 协议 TYPE 字段。
 * @param[out] payload_length 固定长度；未知类型写入 0，可传 NULL。
 * @return 已知命令、遥测或响应类型返回 true。
 */
static bool ChassisProtocol_TypeIsKnown(uint8_t type, uint16_t *payload_length)
{
  if (payload_length != NULL)
  {
    *payload_length = 0U;
  }

  switch (type)
  {
    case CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST:
      if (payload_length != NULL)
      {
        *payload_length = 12U;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_MODE:
    case CHASSIS_PROTOCOL_CMD_ESTOP:
      if (payload_length != NULL)
      {
        *payload_length = 4U;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_PARAM_SET:
      if (payload_length != NULL)
      {
        *payload_length = 8U;
      }
      return true;

    case CHASSIS_PROTOCOL_ACK:
    case CHASSIS_PROTOCOL_NACK:
    case CHASSIS_PROTOCOL_PARAM_VALUE:
      if (payload_length != NULL)
      {
        *payload_length = 12U;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_PARAM_GET:
      if (payload_length != NULL)
      {
        *payload_length = 4U;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_TIME_SYNC:
      if (payload_length != NULL)
      {
        *payload_length = 8U;
      }
      return true;

    case CHASSIS_PROTOCOL_TELEM_BASE_STATE:
      if (payload_length != NULL)
      {
        *payload_length = 24U;
      }
      return true;

    case CHASSIS_PROTOCOL_TELEM_WHEEL_ODOM:
      if (payload_length != NULL)
      {
        *payload_length = 36U;
      }
      return true;

    case CHASSIS_PROTOCOL_TELEM_IMU:
      if (payload_length != NULL)
      {
        *payload_length = 46U;
      }
      return true;

    case CHASSIS_PROTOCOL_TELEM_TOF:
      if (payload_length != NULL)
      {
        *payload_length = 20U;
      }
      return true;

    case CHASSIS_PROTOCOL_TELEM_BATTERY:
      if (payload_length != NULL)
      {
        *payload_length = 16U;
      }
      return true;

    case CHASSIS_PROTOCOL_EVENT_FAULT:
      if (payload_length != NULL)
      {
        *payload_length = 16U;
      }
      return true;

    default:
      return false;
  }
}

/**
 * @brief 获取已知协议类型要求的固定 payload 长度。
 */
bool ChassisProtocol_GetExpectedPayloadLength(uint8_t type,
                                              uint16_t *payload_length)
{
  return ChassisProtocol_TypeIsKnown(type, payload_length);
}

/**
 * @brief 判断 TYPE 是否属于上位机发往下位机的命令集合。
 */
bool ChassisProtocol_IsCommandType(uint8_t type)
{
  switch (type)
  {
    case CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST:
    case CHASSIS_PROTOCOL_CMD_MODE:
    case CHASSIS_PROTOCOL_CMD_PARAM_SET:
    case CHASSIS_PROTOCOL_CMD_PARAM_GET:
    case CHASSIS_PROTOCOL_CMD_TIME_SYNC:
    case CHASSIS_PROTOCOL_CMD_ESTOP:
      return true;

    default:
      return false;
  }
}

/**
 * @brief 判断 TYPE 是否属于下位机返回的遥测、事件或响应集合。
 */
bool ChassisProtocol_IsTelemetryType(uint8_t type)
{
  switch (type)
  {
    case CHASSIS_PROTOCOL_TELEM_BASE_STATE:
    case CHASSIS_PROTOCOL_TELEM_WHEEL_ODOM:
    case CHASSIS_PROTOCOL_TELEM_IMU:
    case CHASSIS_PROTOCOL_TELEM_TOF:
    case CHASSIS_PROTOCOL_TELEM_BATTERY:
    case CHASSIS_PROTOCOL_EVENT_FAULT:
    case CHASSIS_PROTOCOL_ACK:
    case CHASSIS_PROTOCOL_NACK:
    case CHASSIS_PROTOCOL_PARAM_VALUE:
      return true;

    default:
      return false;
  }
}

/**
 * @brief 从 payload span 的指定偏移读取无符号 8 位值。
 */
bool ChassisProtocol_ReadU8(const ProtocolByteSpan spans[2],
                            size_t span_count,
                            size_t offset,
                            uint8_t *value)
{
  return ChassisProtocol_ReadLittleEndian(spans, span_count, offset, value,
                                          sizeof(*value));
}

/**
 * @brief 从 payload span 的指定偏移读取小端无符号 16 位值。
 */
bool ChassisProtocol_ReadU16Le(const ProtocolByteSpan spans[2],
                               size_t span_count,
                               size_t offset,
                               uint16_t *value)
{
  return ChassisProtocol_ReadLittleEndian(spans, span_count, offset, value,
                                          sizeof(*value));
}

/**
 * @brief 从 payload span 的指定偏移读取小端有符号 16 位值。
 */
bool ChassisProtocol_ReadI16Le(const ProtocolByteSpan spans[2],
                               size_t span_count,
                               size_t offset,
                               int16_t *value)
{
  return ChassisProtocol_ReadLittleEndian(spans, span_count, offset, value,
                                          sizeof(*value));
}

/**
 * @brief 从 payload span 的指定偏移读取小端无符号 32 位值。
 */
bool ChassisProtocol_ReadU32Le(const ProtocolByteSpan spans[2],
                               size_t span_count,
                               size_t offset,
                               uint32_t *value)
{
  return ChassisProtocol_ReadLittleEndian(spans, span_count, offset, value,
                                          sizeof(*value));
}

/**
 * @brief 从 payload span 的指定偏移读取小端有符号 32 位值。
 */
bool ChassisProtocol_ReadI32Le(const ProtocolByteSpan spans[2],
                               size_t span_count,
                               size_t offset,
                               int32_t *value)
{
  return ChassisProtocol_ReadLittleEndian(spans, span_count, offset, value,
                                          sizeof(*value));
}

/**
 * @brief 从 payload span 的指定偏移读取小端无符号 64 位值。
 */
bool ChassisProtocol_ReadU64Le(const ProtocolByteSpan spans[2],
                               size_t span_count,
                               size_t offset,
                               uint64_t *value)
{
  return ChassisProtocol_ReadLittleEndian(spans, span_count, offset, value,
                                          sizeof(*value));
}

/**
 * @brief 通过 peek 回调读取流源中的小端 16 位字段，不推进消费者游标。
 */
static bool ChassisProtocol_ReadU16LeSource(ProtocolStreamSource *source,
                                            size_t offset,
                                            uint16_t *value)
{
  uint8_t low;
  uint8_t high;

  if ((value == NULL) ||
      !source->peek(source->context, offset, &low) ||
      !source->peek(source->context, offset + 1U, &high))
  {
    return false;
  }

  *value = (uint16_t)(((uint16_t)high << 8U) | low);
  return true;
}

/**
 * @brief 初始化解析器并清零有效帧、长度、版本、CRC 和丢弃字节统计。
 */
bool ChassisProtocolParser_Init(ChassisProtocolParser *parser,
                                uint16_t max_payload_length)
{
  if ((parser == NULL) || (max_payload_length == 0U) ||
      (max_payload_length > CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH))
  {
    return false;
  }

  parser->max_payload_length = max_payload_length;
  parser->stats.valid_frames = 0U;
  parser->stats.length_errors = 0U;
  parser->stats.crc_errors = 0U;
  parser->stats.version_errors = 0U;
  parser->stats.discarded_bytes = 0U;
  return true;
}

/**
 * @brief 从 DMA 环形流中解析并发布当前所有可确认的协议事件。
 *
 * 支持半包、连续粘包和跨环双 span。错头、版本错误、超长长度和 CRC 错误
 * 均只丢弃一个字节后重新搜索帧头，避免误吞后续合法帧；已通过 CRC 但固定
 * 长度不匹配的已知类型会消费整帧。payload span 只保证在回调返回前有效，
 * 回调不得保存其裸指针供异步使用。
 *
 * @param parser 已初始化的解析器。
 * @param source DMA 环形缓冲区适配的流源。
 * @param callback 每个完整帧或错误事件的同步回调，可为 NULL。
 * @param callback_context 原样传给回调的上下文。
 * @return 本次产生的帧事件与错误事件总数；0 也可能表示正在等待半包。
 */
size_t ChassisProtocolParser_Process(ChassisProtocolParser *parser,
                                     ProtocolStreamSource *source,
                                     ChassisProtocolEventCallback callback,
                                     void *callback_context)
{
  size_t event_count = 0U;

  if ((parser == NULL) || !ChassisProtocol_IsSourceValid(source))
  {
    return 0U;
  }

  for (;;)
  {
    ChassisProtocolEvent event = {0};
    size_t available;
    size_t frame_size;
    uint8_t header_first;
    uint8_t header_second;

    available = source->available(source->context);
    if (available == 0U)
    {
      return event_count;
    }

    if (!source->peek(source->context, 0U, &header_first))
    {
      return event_count;
    }

    /* 错头逐字节滑动，既能跳过噪声，也不会错过下一个 AA 55。 */
    if (header_first != CHASSIS_PROTOCOL_HEADER_FIRST)
    {
      if (!ChassisProtocol_DiscardOne(parser, source))
      {
        return event_count;
      }
      continue;
    }

    if (available < 2U)
    {
      return event_count;
    }

    if (!source->peek(source->context, 1U, &header_second))
    {
      return event_count;
    }

    if (header_second != CHASSIS_PROTOCOL_HEADER_SECOND)
    {
      if (!ChassisProtocol_DiscardOne(parser, source))
      {
        return event_count;
      }
      continue;
    }

    /* 固定头尚未收全时保留全部数据，等待下一次 DMA/Idle 事件。 */
    if (available < CHASSIS_PROTOCOL_FRAME_OVERHEAD)
    {
      return event_count;
    }

    if (!source->peek(source->context, 2U, &event.frame.version) ||
        !source->peek(source->context, 3U, &event.frame.type) ||
        !source->peek(source->context, 4U, &event.frame.sequence) ||
        !source->peek(source->context, 5U, &event.frame.flags) ||
        !ChassisProtocol_ReadU16LeSource(source, 6U,
                                          &event.frame.payload_length))
    {
      return event_count;
    }

    if (event.frame.version != CHASSIS_PROTOCOL_VERSION)
    {
      event.type = CHASSIS_PROTOCOL_EVENT_VERSION_ERROR;
      parser->stats.version_errors++;
      if (callback != NULL)
      {
        callback(&event, callback_context);
      }
      event_count++;
      /* 版本字段不可信，只丢一个字节后重新寻找帧头。 */
      if (!ChassisProtocol_DiscardOne(parser, source))
      {
        return event_count;
      }
      continue;
    }

    if (event.frame.payload_length > parser->max_payload_length)
    {
      event.type = CHASSIS_PROTOCOL_EVENT_LENGTH_ERROR;
      parser->stats.length_errors++;
      if (callback != NULL)
      {
        callback(&event, callback_context);
      }
      event_count++;
      /* 长度字段不可信，不能按声明长度跳过整段数据。 */
      if (!ChassisProtocol_DiscardOne(parser, source))
      {
        return event_count;
      }
      continue;
    }

    frame_size = (size_t)CHASSIS_PROTOCOL_FRAME_OVERHEAD +
                 (size_t)event.frame.payload_length;
    /* 已知总长度但数据未收全：这是正常半包，不计错误也不消费。 */
    if (available < frame_size)
    {
      return event_count;
    }

    if (!ChassisProtocol_ReadU16LeSource(source,
                                         8U + event.frame.payload_length,
                                         &event.received_crc) ||
        !ChassisProtocol_CalculateCrc(source,
                                      6U + event.frame.payload_length,
                                      &event.calculated_crc))
    {
      return event_count;
    }

    if (event.received_crc != event.calculated_crc)
    {
      event.type = CHASSIS_PROTOCOL_EVENT_CRC_ERROR;
      parser->stats.crc_errors++;
      if (callback != NULL)
      {
        callback(&event, callback_context);
      }
      event_count++;
      /* CRC 失败按字节重同步，兼容坏帧后紧跟合法帧的场景。 */
      if (!ChassisProtocol_DiscardOne(parser, source))
      {
        return event_count;
      }
      continue;
    }

    event.frame.known_type =
      ChassisProtocol_TypeIsKnown(event.frame.type,
                                  &event.frame.expected_payload_length);
    /* payload 直接引用 DMA ring；回调结束后整帧会被消费。 */
    if (!ChassisProtocol_GetFrameSpans(source, CHASSIS_PROTOCOL_PAYLOAD_OFFSET,
                                       event.frame.payload_length,
                                       event.frame.payload,
                                       &event.frame.payload_span_count))
    {
      return event_count;
    }

    if (event.frame.known_type &&
        (event.frame.expected_payload_length != event.frame.payload_length))
    {
      event.type = CHASSIS_PROTOCOL_EVENT_LENGTH_ERROR;
      parser->stats.length_errors++;
      if (callback != NULL)
      {
        callback(&event, callback_context);
      }
      event_count++;
      if (!ChassisProtocol_ConsumeFrame(source, frame_size))
      {
        return event_count;
      }
      continue;
    }

    event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
    if (callback != NULL)
    {
      callback(&event, callback_context);
    }
    parser->stats.valid_frames++;
    event_count++;
    if (!ChassisProtocol_ConsumeFrame(source, frame_size))
    {
      return event_count;
    }
  }
}

ChassisProtocolParserStats ChassisProtocolParser_GetStats(
    const ChassisProtocolParser *parser)
{
  ChassisProtocolParserStats empty = {0};

  return (parser == NULL) ? empty : parser->stats;
}

/**
 * @brief 按线上帧格式编码数据并追加小端 CRC16-Modbus。
 *
 * 已知 TYPE 必须使用协议规定的固定 payload 长度。参数为空、payload 超限、
 * 输出空间不足或 CRC 计算失败时返回 false，不向调用者报告半成品长度。
 */
bool ChassisProtocol_EncodeFrame(uint8_t version,
                                 uint8_t type,
                                 uint8_t sequence,
                                 uint8_t flags,
                                 const uint8_t *payload,
                                 uint16_t payload_length,
                                 uint8_t *output,
                                 size_t capacity,
                                 size_t *output_length)
{
  uint16_t expected_length = 0U;
  size_t frame_length;
  uint16_t crc;

  if ((output == NULL) || (output_length == NULL) ||
      ((payload == NULL) && (payload_length != 0U)) ||
      (payload_length > CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH))
  {
    return false;
  }

  if (ChassisProtocol_TypeIsKnown(type, &expected_length) &&
      (expected_length != payload_length))
  {
    return false;
  }

  frame_length = (size_t)CHASSIS_PROTOCOL_FRAME_OVERHEAD +
                 (size_t)payload_length;
  if (capacity < frame_length)
  {
    return false;
  }

  output[0] = CHASSIS_PROTOCOL_HEADER_FIRST;
  output[1] = CHASSIS_PROTOCOL_HEADER_SECOND;
  output[2] = version;
  output[3] = type;
  output[4] = sequence;
  output[5] = flags;
  output[6] = (uint8_t)(payload_length & UINT16_C(0x00FF));
  output[7] = (uint8_t)(payload_length >> 8U);
  if (payload_length != 0U)
  {
    memcpy(&output[8U], payload, payload_length);
  }

  if (!ProtocolCrc16_Calculate(&output[2],
                               6U + (size_t)payload_length,
                               &crc))
  {
    return false;
  }

  output[8U + payload_length] = (uint8_t)(crc & UINT16_C(0x00FF));
  output[9U + payload_length] = (uint8_t)(crc >> 8U);
  *output_length = frame_length;
  return true;
}
