/**
 * @file hiwonder_imu_test.c
 * @brief JINGFANG 巡检机器人 hiwonder_imu_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "hiwonder_imu.h"

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define TEST_RING_SIZE 128U

typedef struct
{
  uint8_t data[TEST_RING_SIZE];
  size_t produced;
  size_t consumed;
} TestRing;

typedef struct
{
  HiwonderImuParser *parser;
  HiwonderImuSnapshot snapshot;
  size_t frame_count;
  size_t report_count;
  size_t config_count;
  size_t last_payload_span_count;
  uint8_t last_frame_id;
} FrameCapture;

/** @brief 比较浮点物理量并在超过容差时立即报告测试失败。 */
static void AssertNear(float actual, float expected, float tolerance)
{
  float delta = actual - expected;

  if (delta < 0.0f)
  {
    delta = -delta;
  }

  assert(delta <= tolerance);
}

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

/** @brief 返回 IMU 测试 ring 的双 span 视图，覆盖环回 payload。 */
static bool TestRingGetSpans(void *context, size_t offset, size_t length,
                             HiwonderImuByteSpan spans[2], size_t *span_count)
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

/** @brief 构造一条 Hiwonder 上报帧并写入 8 位累加校验。 */
static size_t BuildReportFrame(uint8_t frame_id,
                              const uint8_t *payload,
                              uint8_t payload_length,
                              uint8_t *out,
                              size_t out_capacity)
{
  size_t frame_length;

  assert(out != NULL);
  assert(out_capacity >= (size_t)(5U + payload_length));
  assert((payload != NULL) || (payload_length == 0U));

  frame_length = (size_t)(5U + payload_length);
  out[0] = HIWONDER_IMU_REPORT_HEADER_FIRST;
  out[1] = HIWONDER_IMU_REPORT_HEADER_SECOND;
  out[2] = frame_id;
  out[3] = payload_length;
  if (payload_length > 0U)
  {
    (void)memcpy(&out[4], payload, payload_length);
  }
  out[frame_length - 1U] = HiwonderImu_Checksum(out, frame_length - 1U);
  return frame_length;
}

/** @brief 记录 IMU 解析回调收到的有效帧，供用例检查粘包和重同步。 */
static void CaptureFrame(const HiwonderImuFrameView *frame, void *context)
{
  FrameCapture *capture = (FrameCapture *)context;

  assert(frame != NULL);
  assert(capture != NULL);

  capture->frame_count++;
  capture->last_frame_id = frame->frame_id;
  capture->last_payload_span_count = frame->payload_span_count;

  if (frame->frame_type == HIWONDER_IMU_FRAME_TYPE_REPORT)
  {
    assert(capture->parser != NULL);
    assert(HiwonderImu_DecodeReportFrame(capture->parser, frame,
                                         &capture->snapshot));
    capture->report_count++;
  }
  else
  {
    capture->config_count++;
  }
}

/** @brief 初始化 IMU 解析器、测试 ring 和帧捕获器。 */
static void InitParserAndRing(HiwonderImuParser *parser, TestRing *ring,
                              FrameCapture *capture)
{
  (void)memset(parser, 0, sizeof(*parser));
  (void)memset(ring, 0, sizeof(*ring));
  (void)memset(capture, 0, sizeof(*capture));
  HiwonderImuParser_Init(parser);
  capture->parser = parser;
}

/** @brief 创建绑定测试 ring 的 IMU 字节流数据源。 */
static HiwonderImuByteSource MakeSource(TestRing *ring)
{
  HiwonderImuByteSource source = {
      .context = ring,
      .available = TestRingAvailable,
      .peek = TestRingPeek,
      .get_spans = TestRingGetSpans,
      .consume = TestRingConsume};
  return source;
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestConfigFrames(void)
{
  uint8_t frame[8];
  size_t frame_length = 0U;
  uint8_t code = 0U;

  assert(HiwonderImu_EncodeBaudRate(921600U, &code));
  assert(code == 0x00U);
  assert(HiwonderImu_BuildConfigFrame(HIWONDER_IMU_CMD_BAUD, &code, 1U,
                                      false, frame, sizeof(frame),
                                      &frame_length));
  assert(frame_length == 6U);
  assert(memcmp(frame,
                (const uint8_t[]){0x55U, 0xAFU, 0x07U, 0x01U, 0x00U, 0x0CU},
                frame_length) == 0);

  assert(HiwonderImu_EncodeReturnRate(250U, &code));
  assert(code == 0x00U);
  assert(HiwonderImu_BuildConfigFrame(HIWONDER_IMU_CMD_RETURNRATE, &code, 1U,
                                      false, frame, sizeof(frame),
                                      &frame_length));
  assert(frame_length == 6U);
  assert(memcmp(frame,
                (const uint8_t[]){0x55U, 0xAFU, 0x0AU, 0x01U, 0x00U, 0x0FU},
                frame_length) == 0);

  code = 0x1FU;
  assert(HiwonderImu_BuildConfigFrame(HIWONDER_IMU_CMD_RETURNSET, &code, 1U,
                                      false, frame, sizeof(frame),
                                      &frame_length));
  assert(frame_length == 6U);
  assert(memcmp(frame,
                (const uint8_t[]){0x55U, 0xAFU, 0x08U, 0x01U, 0x1FU, 0x2CU},
                frame_length) == 0);

  code = 0x01U;
  assert(HiwonderImu_BuildConfigFrame(HIWONDER_IMU_CMD_REPORTCTRL, &code, 1U,
                                      false, frame, sizeof(frame),
                                      &frame_length));
  assert(frame_length == 6U);
  assert(memcmp(frame,
                (const uint8_t[]){0x55U, 0xAFU, 0x0FU, 0x01U, 0x01U, 0x15U},
                frame_length) == 0);

  code = 0x00U;
  assert(HiwonderImu_BuildConfigFrame(HIWONDER_IMU_CMD_SAVE, &code, 1U,
                                      false, frame, sizeof(frame),
                                      &frame_length));
  assert(frame_length == 6U);
  assert(memcmp(frame,
                (const uint8_t[]){0x55U, 0xAFU, 0x00U, 0x01U, 0x00U, 0x05U},
                frame_length) == 0);

  assert(HiwonderImu_BuildConfigFrame(HIWONDER_IMU_CMD_RETURNSET, NULL, 0U,
                                      true, frame, sizeof(frame),
                                      &frame_length));
  assert(frame_length == 5U);
  assert(memcmp(frame,
                (const uint8_t[]){0x55U, 0xAFU, 0x88U, 0x00U, 0x8CU},
                frame_length) == 0);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestDecodeTables(void)
{
  uint32_t baudrate = 0U;
  uint32_t return_rate = 0U;
  uint8_t code = 0xFFU;

  assert(HiwonderImu_DecodeBaudRate(0x00U, &baudrate));
  assert(baudrate == 921600U);
  assert(HiwonderImu_DecodeBaudRate(0x0AU, &baudrate));
  assert(baudrate == 2400U);
  assert(!HiwonderImu_EncodeBaudRate(12345U, &code));
  assert(!HiwonderImu_DecodeBaudRate(0xFFU, &baudrate));
  assert(baudrate == 0U);

  assert(HiwonderImu_DecodeReturnRate(0x00U, &return_rate));
  assert(return_rate == 250U);
  assert(HiwonderImu_DecodeReturnRate(0x09U, &return_rate));
  assert(return_rate == 1U);
  assert(!HiwonderImu_EncodeReturnRate(7U, &code));
  assert(!HiwonderImu_DecodeReturnRate(0xFFU, &return_rate));
  assert(return_rate == 0U);
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestReportDecodingAndStickyPackets(void)
{
  static const uint8_t attitude_payload[] = {
      0x00U, 0x40U, 0x00U, 0xC0U, 0x00U, 0x00U};
  static const uint8_t quaternion_payload[] = {
      0x00U, 0x40U, 0x00U, 0xE0U, 0x00U, 0x10U, 0x00U, 0x00U};
  static const uint8_t acc_gyro_payload[] = {
      0x00U, 0x20U, 0x00U, 0xE0U, 0x00U, 0x00U,
      0x20U, 0x00U, 0xC0U, 0xFFU, 0x00U, 0x00U,
      0x00U, 0x01U};
  static const uint8_t mag_payload[] = {
      0x64U, 0x00U, 0x38U, 0xFFU, 0x2CU, 0x01U};
  static const uint8_t baro_payload[] = {
      0xA0U, 0x86U, 0x01U, 0x00U,
      0x39U, 0x30U, 0x00U, 0x00U,
      0x6CU, 0x08U};
  uint8_t bytes[128];
  size_t offset = 0U;
  HiwonderImuParser parser;
  TestRing ring;
  FrameCapture capture;
  HiwonderImuByteSource source;
  size_t frame_length;

  InitParserAndRing(&parser, &ring, &capture);
  source = MakeSource(&ring);

  frame_length = BuildReportFrame(HIWONDER_IMU_FRAME_ATTITUDE,
                                  attitude_payload,
                                  sizeof(attitude_payload),
                                  &bytes[offset], sizeof(bytes) - offset);
  offset += frame_length;
  frame_length = BuildReportFrame(HIWONDER_IMU_FRAME_QUATERNION,
                                  quaternion_payload,
                                  sizeof(quaternion_payload),
                                  &bytes[offset], sizeof(bytes) - offset);
  offset += frame_length;
  frame_length = BuildReportFrame(HIWONDER_IMU_FRAME_ACC_GYRO,
                                  acc_gyro_payload,
                                  sizeof(acc_gyro_payload),
                                  &bytes[offset], sizeof(bytes) - offset);
  offset += frame_length;
  frame_length = BuildReportFrame(HIWONDER_IMU_FRAME_MAG,
                                  mag_payload,
                                  sizeof(mag_payload),
                                  &bytes[offset], sizeof(bytes) - offset);
  offset += frame_length;
  frame_length = BuildReportFrame(HIWONDER_IMU_FRAME_BARO,
                                  baro_payload,
                                  sizeof(baro_payload),
                                  &bytes[offset], sizeof(bytes) - offset);
  offset += frame_length;

  TestRingWrite(&ring, bytes, offset);

  assert(HiwonderImuParser_Process(&parser, &source, CaptureFrame, &capture) ==
         5U);
  assert(capture.frame_count == 5U);
  assert(capture.report_count == 5U);
  assert(capture.config_count == 0U);
  assert(capture.last_payload_span_count == 1U);
  assert((capture.snapshot.frame_mask & UINT32_C(0x1F)) == UINT32_C(0x1F));

  AssertNear(capture.snapshot.roll_deg, 90.0f, 0.01f);
  AssertNear(capture.snapshot.pitch_deg, -90.0f, 0.01f);
  AssertNear(capture.snapshot.yaw_deg, 0.0f, 0.01f);

  AssertNear(capture.snapshot.q0, 0.5f, 0.0005f);
  AssertNear(capture.snapshot.q1, -0.25f, 0.0005f);
  AssertNear(capture.snapshot.q2, 0.125f, 0.0005f);
  AssertNear(capture.snapshot.q3, 0.0f, 0.0005f);

  AssertNear(capture.snapshot.ax_g, 1.0f, 0.0005f);
  AssertNear(capture.snapshot.ay_g, -1.0f, 0.0005f);
  AssertNear(capture.snapshot.az_g, 0.0f, 0.0005f);
  AssertNear(capture.snapshot.gx_dps, 1.0f, 0.0005f);
  AssertNear(capture.snapshot.gy_dps, -2.0f, 0.0005f);
  AssertNear(capture.snapshot.gz_dps, 0.0f, 0.0005f);
  AssertNear(capture.snapshot.gyro_temperature_c, 1.0f, 0.0005f);

  assert(capture.snapshot.mx_raw == 100);
  assert(capture.snapshot.my_raw == -200);
  assert(capture.snapshot.mz_raw == 300);

  assert(capture.snapshot.pressure_pa == 100000);
  AssertNear(capture.snapshot.pressure_hpa, 1000.0f, 0.001f);
  assert(capture.snapshot.altitude_cm == 12345);
  AssertNear(capture.snapshot.altitude_m, 123.45f, 0.001f);
  AssertNear(capture.snapshot.baro_temperature_c, 21.56f, 0.001f);

  {
    HiwonderImuParserStats stats = HiwonderImuParser_GetStats(&parser);
    assert(stats.valid_frames == 5U);
    assert(stats.report_frames == 5U);
    assert(stats.config_frames == 0U);
    assert(stats.checksum_errors == 0U);
    assert(stats.length_errors == 0U);
  }
}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestHalfPacketAndResync(void)
{
  static const uint8_t attitude_payload[] = {
      0x00U, 0x40U, 0x00U, 0xC0U, 0x00U, 0x00U};
  uint8_t valid_frame[16];
  uint8_t bad_checksum_frame[16];
  uint8_t oversize_prefix[] = {
      0x55U, 0x55U, 0x01U, 0x40U};
  uint8_t buffer[64];
  HiwonderImuParser parser;
  TestRing ring;
  FrameCapture capture;
  HiwonderImuByteSource source;
  size_t frame_length;
  size_t accepted;

  InitParserAndRing(&parser, &ring, &capture);
  source = MakeSource(&ring);

  frame_length = BuildReportFrame(HIWONDER_IMU_FRAME_ATTITUDE,
                                  attitude_payload,
                                  sizeof(attitude_payload),
                                  valid_frame, sizeof(valid_frame));

  TestRingWrite(&ring, valid_frame, 2U);
  accepted = HiwonderImuParser_Process(&parser, &source, CaptureFrame,
                                       &capture);
  assert(accepted == 0U);
  assert(capture.frame_count == 0U);

  TestRingWrite(&ring, &valid_frame[2], frame_length - 2U);
  accepted = HiwonderImuParser_Process(&parser, &source, CaptureFrame,
                                       &capture);
  assert(accepted == 1U);
  assert(capture.frame_count == 1U);
  AssertNear(capture.snapshot.roll_deg, 90.0f, 0.01f);

  (void)memcpy(bad_checksum_frame, valid_frame, frame_length);
  bad_checksum_frame[frame_length - 1U] ^= 0x5AU;
  {
    size_t write_length = 0U;
    (void)memcpy(&buffer[write_length], bad_checksum_frame, frame_length);
    write_length += frame_length;
    (void)memcpy(&buffer[write_length], valid_frame, frame_length);
    write_length += frame_length;

    (void)memset(&parser, 0, sizeof(parser));
    (void)memset(&ring, 0, sizeof(ring));
    (void)memset(&capture, 0, sizeof(capture));
    HiwonderImuParser_Init(&parser);
    capture.parser = &parser;
    TestRingWrite(&ring, buffer, write_length);
    accepted = HiwonderImuParser_Process(&parser, &source, CaptureFrame,
                                         &capture);
    assert(accepted == 1U);
    assert(capture.frame_count == 1U);
    {
      HiwonderImuParserStats stats = HiwonderImuParser_GetStats(&parser);
      assert(stats.checksum_errors == 1U);
    }
  }

  {
    size_t write_length = 0U;

    (void)memset(&parser, 0, sizeof(parser));
    (void)memset(&ring, 0, sizeof(ring));
    (void)memset(&capture, 0, sizeof(capture));
    HiwonderImuParser_Init(&parser);
    capture.parser = &parser;

    (void)memcpy(&buffer[write_length], oversize_prefix,
                 sizeof(oversize_prefix));
    write_length += sizeof(oversize_prefix);
    (void)memcpy(&buffer[write_length], valid_frame, frame_length);
    write_length += frame_length;

    TestRingWrite(&ring, buffer, write_length);
    accepted = HiwonderImuParser_Process(&parser, &source, CaptureFrame,
                                         &capture);
    assert(accepted == 1U);
    assert(capture.frame_count == 1U);
    {
      HiwonderImuParserStats stats = HiwonderImuParser_GetStats(&parser);
      assert(stats.oversize_frames == 1U);
    }
  }

}

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestWrappedPayloadSpans(void)
{
  static const uint8_t attitude_payload[] = {
      0x00U, 0x40U, 0x00U, 0xC0U, 0x00U, 0x00U};
  uint8_t frame[16];
  uint8_t noise[123];
  HiwonderImuParser parser;
  TestRing ring;
  FrameCapture capture;
  HiwonderImuByteSource source;
  size_t frame_length;

  for (size_t index = 0U; index < sizeof(noise); ++index)
  {
    noise[index] = 0xA5U;
  }

  InitParserAndRing(&parser, &ring, &capture);
  source = MakeSource(&ring);

  frame_length = BuildReportFrame(HIWONDER_IMU_FRAME_ATTITUDE,
                                  attitude_payload,
                                  sizeof(attitude_payload),
                                  frame, sizeof(frame));
  TestRingWrite(&ring, noise, sizeof(noise));
  assert(HiwonderImuParser_Process(&parser, &source, CaptureFrame, &capture) ==
         0U);
  assert(capture.frame_count == 0U);

  TestRingWrite(&ring, frame, frame_length);
  assert(HiwonderImuParser_Process(&parser, &source, CaptureFrame, &capture) ==
         1U);
  assert(capture.frame_count == 1U);
  assert(capture.last_payload_span_count == 2U);
  AssertNear(capture.snapshot.roll_deg, 90.0f, 0.01f);
}

/** @brief 验证公开 IMU 解码接口拒绝超过双 span 的非法数量。 */
static void TestSpanCountBounds(void)
{
  static const uint8_t attitude_payload[] = {
      0x00U, 0x40U, 0x00U, 0xC0U, 0x00U, 0x00U};
  HiwonderImuParser parser;
  HiwonderImuFrameView frame = {0};
  HiwonderImuSnapshot snapshot = {0};

  HiwonderImuParser_Init(&parser);
  frame.frame_type = HIWONDER_IMU_FRAME_TYPE_REPORT;
  frame.frame_id = HIWONDER_IMU_FRAME_ATTITUDE;
  frame.payload_length = sizeof(attitude_payload);
  frame.payload[0].data = attitude_payload;
  frame.payload[0].length = sizeof(attitude_payload);
  frame.payload_span_count = 3U;
  assert(!HiwonderImu_DecodeReportFrame(&parser, &frame, &snapshot));
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  TestConfigFrames();
  TestDecodeTables();
  TestReportDecodingAndStickyPackets();
  TestHalfPacketAndResync();
  TestWrappedPayloadSpans();
  TestSpanCountBounds();
  return 0;
}
