/**
 * @file protocol_stream_test.c
 * @brief JINGFANG 巡检机器人 protocol_stream_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "protocol_stream.h"

#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "protocol_crc.h"

#define TEST_RING_SIZE 256U
#define TEST_MAX_FRAGMENT_SIZE 128U

typedef struct
{
  uint8_t data[TEST_RING_SIZE];
  size_t produced;
  size_t consumed;
} TestRing;

typedef struct
{
  size_t frame_count;
  size_t length_error_count;
  size_t crc_error_count;
  size_t last_data_span_count;
  uint32_t last_file_size;
  uint16_t last_fragment_index;
  uint16_t last_declared_length;
  uint8_t last_payload[TEST_MAX_FRAGMENT_SIZE];
  size_t last_payload_length;
} EventCapture;

/** @brief 返回测试环形缓冲区当前未消费的字节数，模拟 DMA 生产游标。 */
static size_t TestRingAvailable(void *context)
{
  TestRing *ring = context;
  return ring->produced - ring->consumed;
}

/** @brief 读取测试环形缓冲区指定偏移，不推进消费游标。 */
static bool TestRingPeek(void *context, size_t offset, uint8_t *value)
{
  TestRing *ring = context;

  if ((value == NULL) || (offset >= TestRingAvailable(context)))
  {
    return false;
  }

  *value = ring->data[(ring->consumed + offset) % TEST_RING_SIZE];
  return true;
}

/** @brief 返回历史分片测试 ring 的双 span 视图。 */
static bool TestRingGetSpans(void *context, size_t offset, size_t length,
                             ProtocolByteSpan spans[2], size_t *span_count)
{
  TestRing *ring = context;
  size_t available = TestRingAvailable(context);
  size_t start;
  size_t first_length;

  if ((spans == NULL) || (span_count == NULL) || (offset > available) ||
      (length > (available - offset)) || (length == 0U))
  {
    return false;
  }

  start = (ring->consumed + offset) % TEST_RING_SIZE;
  first_length = TEST_RING_SIZE - start;
  if (first_length > length)
  {
    first_length = length;
  }

  spans[0].data = &ring->data[start];
  spans[0].length = first_length;
  if (first_length == length)
  {
    spans[1].data = NULL;
    spans[1].length = 0U;
    *span_count = 1U;
  }
  else
  {
    spans[1].data = ring->data;
    spans[1].length = length - first_length;
    *span_count = 2U;
  }

  return true;
}

/** @brief 消费测试环形缓冲区前部数据，模拟协议解析成功后的提交。 */
static bool TestRingConsume(void *context, size_t length)
{
  TestRing *ring = context;

  if (length > TestRingAvailable(context))
  {
    return false;
  }

  ring->consumed += length;
  return true;
}

/** @brief 向测试环形缓冲区写入连续数据，覆盖容量和环回场景。 */
static void TestRingWrite(TestRing *ring, const uint8_t *data, size_t length)
{
  assert(length <= (TEST_RING_SIZE - TestRingAvailable(ring)));
  for (size_t index = 0U; index < length; ++index)
  {
    ring->data[ring->produced % TEST_RING_SIZE] = data[index];
    ring->produced++;
  }
}

/** @brief 把测试环形缓冲区适配成协议解析器需要的双 span 数据源。 */
static ProtocolStreamSource TestRingSource(TestRing *ring)
{
  ProtocolStreamSource source = {
      .context = ring,
      .available = TestRingAvailable,
      .peek = TestRingPeek,
      .get_spans = TestRingGetSpans,
      .consume = TestRingConsume};
  return source;
}

/** @brief 构造历史分片帧，供半包、CRC 和超长测试使用。 */
static size_t BuildDataFrame(uint32_t file_size, uint16_t fragment_index,
                             const uint8_t *payload, uint16_t payload_length,
                             uint8_t *output, size_t capacity)
{
  size_t frame_size = PROTOCOL_DATA_FRAME_OVERHEAD + payload_length;
  uint16_t crc;

  assert(output != NULL);
  assert(capacity >= frame_size);
  assert((payload != NULL) || (payload_length == 0U));

  output[0] = PROTOCOL_HEADER_FIRST;
  output[1] = PROTOCOL_HEADER_SECOND;
  output[2] = (uint8_t)(file_size >> 24U);
  output[3] = (uint8_t)(file_size >> 16U);
  output[4] = (uint8_t)(file_size >> 8U);
  output[5] = (uint8_t)file_size;
  output[6] = (uint8_t)(fragment_index >> 8U);
  output[7] = (uint8_t)fragment_index;
  output[8] = (uint8_t)(payload_length >> 8U);
  output[9] = (uint8_t)payload_length;
  if (payload_length != 0U)
  {
    memcpy(&output[PROTOCOL_DATA_PREFIX_SIZE], payload, payload_length);
  }

  assert(ProtocolCrc16_Calculate(
      output, PROTOCOL_DATA_PREFIX_SIZE + payload_length, &crc));
  output[PROTOCOL_DATA_PREFIX_SIZE + payload_length] = (uint8_t)crc;
  output[PROTOCOL_DATA_PREFIX_SIZE + payload_length + 1U] =
      (uint8_t)(crc >> 8U);
  return frame_size;
}

/** @brief 记录协议解析回调收到的事件，供用例检查帧类型和错误码。 */
static void CaptureEvent(const ProtocolDataEvent *event, void *context)
{
  EventCapture *capture = context;

  assert(event != NULL);
  assert(capture != NULL);
  capture->last_fragment_index = event->fragment_index;
  capture->last_declared_length = event->declared_data_length;

  if (event->type == PROTOCOL_DATA_EVENT_FRAME)
  {
    size_t copied = 0U;

    capture->frame_count++;
    capture->last_file_size = event->frame.file_size;
    capture->last_fragment_index = event->frame.fragment_index;
    capture->last_data_span_count = event->frame.data_span_count;
    for (size_t index = 0U; index < event->frame.data_span_count; ++index)
    {
      memcpy(&capture->last_payload[copied], event->frame.data[index].data,
             event->frame.data[index].length);
      copied += event->frame.data[index].length;
    }
    capture->last_payload_length = copied;
  }
  else if (event->type == PROTOCOL_DATA_EVENT_LENGTH_ERROR)
  {
    capture->length_error_count++;
  }
  else if (event->type == PROTOCOL_DATA_EVENT_CRC_ERROR)
  {
    capture->crc_error_count++;
  }
}

/** @brief 初始化历史分片解析器和事件捕获夹具。 */
static void InitParserAndRing(ProtocolDataParser *parser, TestRing *ring,
                              EventCapture *capture)
{
  memset(ring, 0, sizeof(*ring));
  memset(capture, 0, sizeof(*capture));
  assert(ProtocolDataParser_Init(parser, TEST_MAX_FRAGMENT_SIZE));
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestHalfPacket(void)
{
  static const uint8_t payload[] = {1U, 2U, 3U, 4U};
  uint8_t frame[32];
  ProtocolDataParser parser;
  TestRing ring;
  EventCapture capture;
  ProtocolStreamSource source;
  size_t frame_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  frame_length = BuildDataFrame(4U, 0U, payload, sizeof(payload),
                                frame, sizeof(frame));

  TestRingWrite(&ring, frame, 1U);
  assert(ProtocolDataParser_Process(&parser, &source, CaptureEvent,
                                    &capture) == 0U);
  assert(ring.consumed == 0U);

  TestRingWrite(&ring, &frame[1], 6U);
  assert(ProtocolDataParser_Process(&parser, &source, CaptureEvent,
                                    &capture) == 0U);
  assert(ring.consumed == 0U);

  TestRingWrite(&ring, &frame[7], frame_length - 7U);
  assert(ProtocolDataParser_Process(&parser, &source, CaptureEvent,
                                    &capture) == 1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_payload_length == sizeof(payload));
  assert(memcmp(capture.last_payload, payload, sizeof(payload)) == 0);
  assert(TestRingAvailable(&ring) == 0U);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestStickyPackets(void)
{
  static const uint8_t first_payload[] = {0x10U, 0x11U};
  static const uint8_t second_payload[] = {0x20U, 0x21U, 0x22U};
  uint8_t bytes[64];
  ProtocolDataParser parser;
  TestRing ring;
  EventCapture capture;
  ProtocolStreamSource source;
  size_t first_length;
  size_t second_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  first_length = BuildDataFrame(5U, 0U, first_payload,
                                sizeof(first_payload), bytes, sizeof(bytes));
  second_length = BuildDataFrame(5U, 1U, second_payload,
                                 sizeof(second_payload),
                                 &bytes[first_length],
                                 sizeof(bytes) - first_length);
  TestRingWrite(&ring, bytes, first_length + second_length);

  assert(ProtocolDataParser_Process(&parser, &source, CaptureEvent,
                                    &capture) == 2U);
  assert(capture.frame_count == 2U);
  assert(capture.last_fragment_index == 1U);
  assert(TestRingAvailable(&ring) == 0U);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestWrongHeaderRecovery(void)
{
  static const uint8_t noise[] = {0x00U, 0xAAU, 0x00U, 0xAAU};
  static const uint8_t payload[] = {0x31U, 0x32U};
  uint8_t frame[32];
  ProtocolDataParser parser;
  TestRing ring;
  EventCapture capture;
  ProtocolStreamSource source;
  size_t frame_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  frame_length = BuildDataFrame(2U, 3U, payload, sizeof(payload),
                                frame, sizeof(frame));
  TestRingWrite(&ring, noise, sizeof(noise));
  TestRingWrite(&ring, frame, frame_length);

  assert(ProtocolDataParser_Process(&parser, &source, CaptureEvent,
                                    &capture) == 1U);
  assert(capture.frame_count == 1U);
  assert(ProtocolDataParser_GetStats(&parser).discarded_bytes ==
         sizeof(noise));
}

/** @brief 验证历史分片解析器对超长数据声明快速重同步。 */
static void TestOversizedLengthRecovery(void)
{
  static const uint8_t oversized_prefix[PROTOCOL_DATA_PREFIX_SIZE] = {
      0xAAU, 0x55U, 0U, 0U, 0U, 1U, 0U, 7U, 0U, 129U};
  static const uint8_t payload[] = {0x41U};
  uint8_t valid_frame[32];
  ProtocolDataParser parser;
  TestRing ring;
  EventCapture capture;
  ProtocolStreamSource source;
  size_t valid_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  valid_length = BuildDataFrame(1U, 8U, payload, sizeof(payload),
                                valid_frame, sizeof(valid_frame));
  TestRingWrite(&ring, oversized_prefix, sizeof(oversized_prefix));
  TestRingWrite(&ring, valid_frame, valid_length);

  assert(ProtocolDataParser_Process(&parser, &source, CaptureEvent,
                                    &capture) == 2U);
  assert(capture.length_error_count == 1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_fragment_index == 8U);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestCrcErrorRecovery(void)
{
  static const uint8_t payload[] = {0x51U, 0x52U, 0x53U};
  uint8_t bad_frame[32];
  uint8_t valid_frame[32];
  ProtocolDataParser parser;
  TestRing ring;
  EventCapture capture;
  ProtocolStreamSource source;
  size_t bad_length;
  size_t valid_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  bad_length = BuildDataFrame(3U, 9U, payload, sizeof(payload),
                              bad_frame, sizeof(bad_frame));
  bad_frame[bad_length - 1U] ^= UINT8_C(0x80);
  valid_length = BuildDataFrame(3U, 10U, payload, sizeof(payload),
                                valid_frame, sizeof(valid_frame));
  TestRingWrite(&ring, bad_frame, bad_length);
  TestRingWrite(&ring, valid_frame, valid_length);

  assert(ProtocolDataParser_Process(&parser, &source, CaptureEvent,
                                    &capture) == 2U);
  assert(capture.crc_error_count == 1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_fragment_index == 10U);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestWrappedZeroCopyFrame(void)
{
  uint8_t payload[20];
  uint8_t frame[64];
  ProtocolDataParser parser;
  TestRing ring;
  EventCapture capture;
  ProtocolStreamSource source;
  size_t frame_length;

  InitParserAndRing(&parser, &ring, &capture);
  ring.produced = 240U;
  ring.consumed = 240U;
  source = TestRingSource(&ring);
  for (size_t index = 0U; index < sizeof(payload); ++index)
  {
    payload[index] = (uint8_t)index;
  }

  frame_length = BuildDataFrame(sizeof(payload), 11U, payload,
                                sizeof(payload), frame, sizeof(frame));
  TestRingWrite(&ring, frame, frame_length);

  assert(ProtocolDataParser_Process(&parser, &source, CaptureEvent,
                                    &capture) == 1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_data_span_count == 2U);
  assert(capture.last_payload_length == sizeof(payload));
  assert(memcmp(capture.last_payload, payload, sizeof(payload)) == 0);
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  TestHalfPacket();
  TestStickyPackets();
  TestWrongHeaderRecovery();
  TestOversizedLengthRecovery();
  TestCrcErrorRecovery();
  TestWrappedZeroCopyFrame();
  return 0;
}
