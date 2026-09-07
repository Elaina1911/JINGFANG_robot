/**
 * @file chassis_protocol_test.c
 * @brief JINGFANG 巡检机器人 chassis_protocol_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "chassis_protocol.h"

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "protocol_crc.h"

#define TEST_RING_SIZE 256U
#define TEST_MAX_PAYLOAD_LENGTH CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH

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
  size_t version_error_count;
  size_t last_payload_span_count;
  bool last_known_type;
  uint8_t last_type;
  uint8_t last_seq;
  uint8_t last_flags;
  uint16_t last_payload_length;
  uint16_t last_expected_length;
  uint8_t last_payload[TEST_MAX_PAYLOAD_LENGTH];
  size_t last_payload_copied;
} Capture;

/** @brief 返回测试环形缓冲区当前未消费的字节数，模拟 DMA 生产游标。 */
static size_t TestRingAvailable(void *context)
{
  const TestRing *ring = (const TestRing *)context;
  return ring->produced - ring->consumed;
}

/** @brief 读取测试环形缓冲区指定偏移，不推进消费游标。 */
static bool TestRingPeek(void *context, size_t offset, uint8_t *value)
{
  TestRing *ring = (TestRing *)context;

  if ((value == NULL) || (offset >= TestRingAvailable(context)))
  {
    return false;
  }

  *value = ring->data[(ring->consumed + offset) % TEST_RING_SIZE];
  return true;
}

/** @brief 返回测试 ring 的一段或两段 span，模拟 DMA 环回零拷贝读取。 */
static bool TestRingGetSpans(void *context, size_t offset, size_t length,
                             ProtocolByteSpan spans[2], size_t *span_count)
{
  TestRing *ring = (TestRing *)context;
  size_t available = TestRingAvailable(context);
  size_t start;
  size_t first_length;

  if ((spans == NULL) || (span_count == NULL) || (offset > available) ||
      (length > (available - offset)))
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
  TestRing *ring = (TestRing *)context;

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
  size_t available = TestRingAvailable(ring);

  assert(length <= (TEST_RING_SIZE - available));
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

/** @brief 按协议字段和给定版本组装原始帧，供错误恢复用例注入。 */
static size_t BuildRawFrame(uint8_t version,
                            uint8_t type,
                            uint8_t seq,
                            uint8_t flags,
                            const uint8_t *payload,
                            uint16_t payload_length,
                            uint8_t *output,
                            size_t capacity)
{
  size_t frame_length;
  uint16_t crc;

  assert(output != NULL);
  assert((payload != NULL) || (payload_length == 0U));
  frame_length = (size_t)CHASSIS_PROTOCOL_FRAME_OVERHEAD +
                 (size_t)payload_length;
  assert(capacity >= frame_length);

  output[0] = CHASSIS_PROTOCOL_HEADER_FIRST;
  output[1] = CHASSIS_PROTOCOL_HEADER_SECOND;
  output[2] = version;
  output[3] = type;
  output[4] = seq;
  output[5] = flags;
  output[6] = (uint8_t)(payload_length & UINT16_C(0x00FF));
  output[7] = (uint8_t)(payload_length >> 8U);
  if (payload_length != 0U)
  {
    (void)memcpy(&output[8U], payload, payload_length);
  }

  assert(ProtocolCrc16_Calculate(&output[2],
                                 6U + (size_t)payload_length,
                                 &crc));
  output[8U + payload_length] = (uint8_t)(crc & UINT16_C(0x00FF));
  output[9U + payload_length] = (uint8_t)(crc >> 8U);
  return frame_length;
}

/** @brief 组装当前协议版本的合法帧并计算 CRC。 */
static size_t BuildFrame(uint8_t type,
                         uint8_t seq,
                         uint8_t flags,
                         const uint8_t *payload,
                         uint16_t payload_length,
                         uint8_t *output,
                         size_t capacity)
{
  return BuildRawFrame(CHASSIS_PROTOCOL_VERSION, type, seq, flags, payload,
                       payload_length, output, capacity);
}

/** @brief 清零测试 ring、解析器和事件捕获器，建立独立用例初态。 */
static void InitParserAndRing(ChassisProtocolParser *parser,
                              TestRing *ring,
                              Capture *capture)
{
  (void)memset(ring, 0, sizeof(*ring));
  (void)memset(capture, 0, sizeof(*capture));
  assert(ChassisProtocolParser_Init(parser, TEST_MAX_PAYLOAD_LENGTH));
}

/** @brief 记录协议解析回调收到的事件，供用例检查帧类型和错误码。 */
static void CaptureEvent(const ChassisProtocolEvent *event, void *context)
{
  Capture *capture = (Capture *)context;
  size_t copied = 0U;

  assert(event != NULL);
  assert(capture != NULL);

  capture->last_known_type = event->frame.known_type;
  capture->last_type = event->frame.type;
  capture->last_seq = event->frame.sequence;
  capture->last_flags = event->frame.flags;
  capture->last_payload_length = event->frame.payload_length;
  capture->last_expected_length = event->frame.expected_payload_length;
  capture->last_payload_span_count = event->frame.payload_span_count;

  for (size_t index = 0U; index < event->frame.payload_span_count; ++index)
  {
    const ProtocolByteSpan *span = &event->frame.payload[index];

    if ((span->data == NULL) || (span->length == 0U))
    {
      continue;
    }

    assert((copied + span->length) <= sizeof(capture->last_payload));
    (void)memcpy(&capture->last_payload[copied], span->data, span->length);
    copied += span->length;
  }
  capture->last_payload_copied = copied;

  switch (event->type)
  {
    case CHASSIS_PROTOCOL_EVENT_FRAME:
      capture->frame_count++;
      break;

    case CHASSIS_PROTOCOL_EVENT_LENGTH_ERROR:
      capture->length_error_count++;
      break;

    case CHASSIS_PROTOCOL_EVENT_CRC_ERROR:
      capture->crc_error_count++;
      break;

    case CHASSIS_PROTOCOL_EVENT_VERSION_ERROR:
      capture->version_error_count++;
      break;
  }
}

/** @brief 验证协议描述表只把八类上位机请求标记为命令。 */
static void TestTypeDirections(void)
{
  assert(ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST));
  assert(ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_CMD_MODE));
  assert(ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_CMD_PARAM_SET));
  assert(ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_CMD_PARAM_GET));
  assert(ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_CMD_TIME_SYNC));
  assert(ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL));
  assert(ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_CMD_LIFT_CONTROL));
  assert(ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_CMD_ESTOP));
  assert(!ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_TELEM_IMU));
  assert(!ChassisProtocol_IsCommandType(CHASSIS_PROTOCOL_ACK));
  assert(!ChassisProtocol_IsCommandType(0xFFU));
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestEncodeKnownFrames(void)
{
  uint8_t payload[TEST_MAX_PAYLOAD_LENGTH];
  uint8_t frame[128];
  size_t frame_length = 0U;

  for (size_t index = 0U; index < sizeof(payload); ++index)
  {
    payload[index] = (uint8_t)index;
  }

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST,
                                     0x11U,
                                     CHASSIS_PROTOCOL_FLAG_ACK_REQ,
                                     payload, 12U,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 22U);
  assert(frame[0] == CHASSIS_PROTOCOL_HEADER_FIRST);
  assert(frame[1] == CHASSIS_PROTOCOL_HEADER_SECOND);
  assert(frame[6] == 12U);
  assert(frame[7] == 0U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_CMD_PARAM_SET,
                                     0x22U,
                                     0x00U,
                                     payload, 8U,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 18U);
  assert(frame[6] == 8U);
  assert(frame[7] == 0U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL,
                                     0x23U,
                                     CHASSIS_PROTOCOL_FLAG_ACK_REQ,
                                     payload,
                                     CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 22U);
  assert(frame[6] == CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_CMD_LIFT_CONTROL,
                                     0x24U,
                                     CHASSIS_PROTOCOL_FLAG_ACK_REQ,
                                     payload,
                                     CHASSIS_PROTOCOL_LIFT_CONTROL_PAYLOAD_LENGTH,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 14U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_TELEM_BASE_STATE,
                                     0x33U,
                                     CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                     payload, 24U,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 34U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_TELEM_WHEEL_ODOM,
                                     0x34U,
                                     CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                     payload, 36U,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 46U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_TELEM_IMU,
                                     0x35U,
                                     CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                     payload, 46U,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 56U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_TELEM_TOF,
                                     0x36U,
                                     CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                     payload,
                                     CHASSIS_PROTOCOL_TELEM_TOF_PAYLOAD_LENGTH,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 36U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_TELEM_BATTERY,
                                     0x37U,
                                     CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                     payload, 16U,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 26U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_ACK,
                                     0x38U,
                                     CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                     payload, 12U,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 22U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_NACK,
                                     0x39U,
                                     CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                     payload, 12U,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 22U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_PARAM_VALUE,
                                     0x3AU,
                                     CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                     payload, 12U,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 22U);

  assert(ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                     CHASSIS_PROTOCOL_TELEM_LIFT_STATE,
                                     0x3BU,
                                     CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                     payload,
                                     CHASSIS_PROTOCOL_TELEM_LIFT_PAYLOAD_LENGTH,
                                     frame, sizeof(frame), &frame_length));
  assert(frame_length == 22U);

  assert(ChassisProtocol_EncodeFrame(
      CHASSIS_PROTOCOL_VERSION,
      CHASSIS_PROTOCOL_TELEM_MOTOR_DIAG,
      0x3CU,
      CHASSIS_PROTOCOL_FLAG_RESPONSE,
      payload,
      CHASSIS_PROTOCOL_TELEM_MOTOR_DIAG_PAYLOAD_LENGTH,
      frame, sizeof(frame), &frame_length));
  assert(frame_length == 42U);

  assert(!ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION,
                                      CHASSIS_PROTOCOL_CMD_PARAM_SET,
                                       0x3DU,
                                      0U,
                                      payload, 12U,
                                      frame, sizeof(frame), &frame_length));
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestHalfPacket(void)
{
  static const uint8_t payload[] = {
      0x64U, 0x00U, 0x38U, 0xFFU, 0x2CU, 0x01U,
      0x70U, 0xFEU, 0xFAU, 0x00U, 0x05U, 0x00U};
  uint8_t frame[32];
  ProtocolStreamSource source;
  ChassisProtocolParser parser;
  TestRing ring;
  Capture capture;
  size_t frame_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  frame_length = BuildFrame(CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST, 0x10U,
                            CHASSIS_PROTOCOL_FLAG_ACK_REQ, payload,
                            sizeof(payload), frame, sizeof(frame));

  TestRingWrite(&ring, frame, 3U);
  assert(ChassisProtocolParser_Process(&parser, &source, CaptureEvent,
                                      &capture) == 0U);
  assert(ring.consumed == 0U);

  TestRingWrite(&ring, &frame[3], frame_length - 3U);
  assert(ChassisProtocolParser_Process(&parser, &source, CaptureEvent,
                                      &capture) == 1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_type == CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST);
  assert(capture.last_payload_copied == sizeof(payload));
  assert(memcmp(capture.last_payload, payload, sizeof(payload)) == 0);
  assert(TestRingAvailable(&ring) == 0U);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestStickyPackets(void)
{
  static const uint8_t mode_payload[] = {0x01U, 0x02U, 0x03U, 0x00U};
  static const uint8_t ack_payload[] = {
      0x78U, 0x56U, 0x34U, 0x12U,
      0x86U, 0x10U, 0x00U, 0x00U,
      0xEFU, 0xCDU, 0xABU, 0x90U};
  uint8_t bytes[64];
  ProtocolStreamSource source;
  ChassisProtocolParser parser;
  TestRing ring;
  Capture capture;
  size_t first_length;
  size_t second_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  first_length = BuildFrame(CHASSIS_PROTOCOL_CMD_MODE, 0x20U, 0x00U,
                            mode_payload, sizeof(mode_payload),
                            bytes, sizeof(bytes));
  second_length = BuildFrame(CHASSIS_PROTOCOL_ACK, 0x21U,
                             CHASSIS_PROTOCOL_FLAG_RESPONSE,
                             ack_payload, sizeof(ack_payload),
                             &bytes[first_length], sizeof(bytes) - first_length);
  TestRingWrite(&ring, bytes, first_length + second_length);

  assert(ChassisProtocolParser_Process(&parser, &source, CaptureEvent,
                                      &capture) == 2U);
  assert(capture.frame_count == 2U);
  assert(capture.last_type == CHASSIS_PROTOCOL_ACK);
  assert(TestRingAvailable(&ring) == 0U);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestWrongHeaderRecovery(void)
{
  static const uint8_t noise[] = {0x00U, 0xAAU, 0x00U, 0xAAU};
  static const uint8_t payload[] = {0x11U, 0x22U, 0x33U, 0x44U};
  uint8_t frame[32];
  ProtocolStreamSource source;
  ChassisProtocolParser parser;
  TestRing ring;
  Capture capture;
  size_t frame_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  frame_length = BuildFrame(CHASSIS_PROTOCOL_CMD_MODE, 0x30U, 0x00U,
                            payload, sizeof(payload), frame, sizeof(frame));
  TestRingWrite(&ring, noise, sizeof(noise));
  TestRingWrite(&ring, frame, frame_length);

  assert(ChassisProtocolParser_Process(&parser, &source, CaptureEvent,
                                      &capture) == 1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_type == CHASSIS_PROTOCOL_CMD_MODE);
  assert(ChassisProtocolParser_GetStats(&parser).discarded_bytes >=
         sizeof(noise));
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestVersionErrorRecovery(void)
{
  static const uint8_t bad_payload[] = {0x00U, 0x00U, 0x00U, 0x00U};
  static const uint8_t good_payload[] = {0x01U, 0x00U, 0x00U, 0x00U};
  uint8_t bad_frame[32];
  uint8_t good_frame[32];
  ProtocolStreamSource source;
  ChassisProtocolParser parser;
  TestRing ring;
  Capture capture;
  size_t bad_length;
  size_t good_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  bad_length = BuildRawFrame(UINT8_C(0x01), CHASSIS_PROTOCOL_CMD_MODE, 0x31U,
                             0x00U, bad_payload, sizeof(bad_payload),
                             bad_frame, sizeof(bad_frame));
  good_length = BuildFrame(CHASSIS_PROTOCOL_CMD_MODE, 0x32U, 0x00U,
                           good_payload, sizeof(good_payload),
                           good_frame, sizeof(good_frame));
  TestRingWrite(&ring, bad_frame, bad_length);
  TestRingWrite(&ring, good_frame, good_length);

  assert(ChassisProtocolParser_Process(&parser, &source, CaptureEvent,
                                      &capture) == 2U);
  assert(capture.version_error_count == 1U);
  assert(capture.frame_count == 1U);
  assert(ChassisProtocolParser_GetStats(&parser).version_errors == 1U);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestLengthErrorRecovery(void)
{
  uint8_t oversized_payload[65];
  uint8_t oversized_frame[80];
  uint8_t good_frame[32];
  static const uint8_t good_payload[] = {0x41U, 0x42U, 0x43U, 0x44U};
  ProtocolStreamSource source;
  ChassisProtocolParser parser;
  TestRing ring;
  Capture capture;
  size_t oversized_length;
  size_t good_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  for (size_t index = 0U; index < sizeof(oversized_payload); ++index)
  {
    oversized_payload[index] = (uint8_t)index;
  }
  oversized_length = BuildRawFrame(CHASSIS_PROTOCOL_VERSION,
                                   CHASSIS_PROTOCOL_TELEM_IMU,
                                   0x40U,
                                   CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                   oversized_payload,
                                   sizeof(oversized_payload),
                                   oversized_frame,
                                   sizeof(oversized_frame));
  good_length = BuildFrame(CHASSIS_PROTOCOL_CMD_PARAM_GET, 0x41U, 0x00U,
                           good_payload, sizeof(good_payload),
                           good_frame, sizeof(good_frame));
  TestRingWrite(&ring, oversized_frame, oversized_length);
  TestRingWrite(&ring, good_frame, good_length);

  assert(ChassisProtocolParser_Process(&parser, &source, CaptureEvent,
                                      &capture) == 2U);
  assert(capture.length_error_count == 1U);
  assert(capture.frame_count == 1U);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestTypeLengthMismatchRecovery(void)
{
  static const uint8_t bad_payload[] = {
      0x34U, 0x12U, 0x04U, 0x00U,
      0x78U, 0x56U, 0x34U, 0x12U,
      0xEFU, 0xCDU, 0xABU, 0x90U};
  static const uint8_t good_payload[] = {0x12U, 0x34U, 0x56U, 0x78U};
  uint8_t bad_frame[32];
  uint8_t good_frame[32];
  ProtocolStreamSource source;
  ChassisProtocolParser parser;
  TestRing ring;
  Capture capture;
  size_t bad_length;
  size_t good_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  bad_length = BuildRawFrame(CHASSIS_PROTOCOL_VERSION,
                             CHASSIS_PROTOCOL_CMD_PARAM_SET,
                             0x50U,
                             CHASSIS_PROTOCOL_FLAG_ACK_REQ,
                             bad_payload,
                             sizeof(bad_payload),
                             bad_frame,
                             sizeof(bad_frame));
  good_length = BuildFrame(CHASSIS_PROTOCOL_CMD_PARAM_GET, 0x51U, 0x00U,
                           good_payload, sizeof(good_payload),
                           good_frame, sizeof(good_frame));
  TestRingWrite(&ring, bad_frame, bad_length);
  TestRingWrite(&ring, good_frame, good_length);

  assert(ChassisProtocolParser_Process(&parser, &source, CaptureEvent,
                                      &capture) == 2U);
  assert(capture.length_error_count == 1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_type == CHASSIS_PROTOCOL_CMD_PARAM_GET);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestCrcErrorRecovery(void)
{
  static const uint8_t payload[] = {0x51U, 0x52U, 0x53U, 0x54U};
  uint8_t bad_frame[32];
  uint8_t good_frame[32];
  ProtocolStreamSource source;
  ChassisProtocolParser parser;
  TestRing ring;
  Capture capture;
  size_t bad_length;
  size_t good_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = TestRingSource(&ring);
  bad_length = BuildFrame(CHASSIS_PROTOCOL_CMD_MODE, 0x60U, 0x00U,
                          payload, sizeof(payload), bad_frame, sizeof(bad_frame));
  bad_frame[bad_length - 1U] ^= UINT8_C(0x80);
  good_length = BuildFrame(CHASSIS_PROTOCOL_CMD_MODE, 0x61U, 0x00U,
                           payload, sizeof(payload),
                           good_frame, sizeof(good_frame));
  TestRingWrite(&ring, bad_frame, bad_length);
  TestRingWrite(&ring, good_frame, good_length);

  assert(ChassisProtocolParser_Process(&parser, &source, CaptureEvent,
                                      &capture) == 2U);
  assert(capture.crc_error_count == 1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_type == CHASSIS_PROTOCOL_CMD_MODE);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestWrappedZeroCopyFrame(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_TELEM_TOF_PAYLOAD_LENGTH];
  uint8_t frame[64];
  ProtocolStreamSource source;
  ChassisProtocolParser parser;
  TestRing ring;
  Capture capture;
  size_t frame_length;

  InitParserAndRing(&parser, &ring, &capture);
  ring.produced = 240U;
  ring.consumed = 240U;
  source = TestRingSource(&ring);
  for (size_t index = 0U; index < sizeof(payload); ++index)
  {
    payload[index] = (uint8_t)(index + 1U);
  }

  frame_length = BuildFrame(CHASSIS_PROTOCOL_TELEM_TOF, 0x70U,
                            CHASSIS_PROTOCOL_FLAG_RESPONSE,
                            payload, sizeof(payload), frame, sizeof(frame));
  TestRingWrite(&ring, frame, frame_length);

  assert(ChassisProtocolParser_Process(&parser, &source, CaptureEvent,
                                      &capture) == 1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_payload_span_count == 2U);
  assert(capture.last_payload_copied == sizeof(payload));
  assert(memcmp(capture.last_payload, payload, sizeof(payload)) == 0);
}

/** @brief 固定五路 ToF 槽位、位图顺序和 26 字节 payload 边界。 */
static void TestTofLayoutConstants(void)
{
  assert(CHASSIS_PROTOCOL_TOF_SLOT_LEFT_SIDE == 0);
  assert(CHASSIS_PROTOCOL_TOF_SLOT_LEFT_FRONT == 1);
  assert(CHASSIS_PROTOCOL_TOF_SLOT_FRONT_CENTER == 2);
  assert(CHASSIS_PROTOCOL_TOF_SLOT_RIGHT_FRONT == 3);
  assert(CHASSIS_PROTOCOL_TOF_SLOT_RIGHT_SIDE == 4);
  assert(CHASSIS_PROTOCOL_TOF_SLOT_COUNT ==
         CHASSIS_PROTOCOL_TELEM_TOF_SENSOR_COUNT);
  assert(CHASSIS_PROTOCOL_TELEM_TOF_DISTANCE_OFFSET +
         (CHASSIS_PROTOCOL_TELEM_TOF_SENSOR_COUNT * 2U) ==
         CHASSIS_PROTOCOL_TELEM_TOF_STATUS_OFFSET);
  assert(CHASSIS_PROTOCOL_TELEM_TOF_STATUS_OFFSET +
         CHASSIS_PROTOCOL_TELEM_TOF_SENSOR_COUNT ==
         CHASSIS_PROTOCOL_TELEM_TOF_VALID_MASK_OFFSET);
  assert(CHASSIS_PROTOCOL_TELEM_TOF_RESERVED_OFFSET + 2U ==
         CHASSIS_PROTOCOL_TELEM_TOF_PAYLOAD_LENGTH);
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  TestTypeDirections();
  TestTofLayoutConstants();
  TestEncodeKnownFrames();
  TestHalfPacket();
  TestStickyPackets();
  TestWrongHeaderRecovery();
  TestVersionErrorRecovery();
  TestLengthErrorRecovery();
  TestTypeLengthMismatchRecovery();
  TestCrcErrorRecovery();
  TestWrappedZeroCopyFrame();
  return 0;
}
