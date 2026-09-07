/**
 * @file communication_codec_test.c
 * @brief 上位机通信公共编解码辅助函数的主机测试。
 *
 * 该测试不启动通信任务，也不访问 UART；只验证协议字段的小端编码、跨环
 * payload 读取、定点化饱和和遥测周期 deadline 计算，覆盖通信数据面最容易
 * 出现的字节序、边界和回绕错误。
 */
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "communication_internal.h"

/** @brief 测试断言失败时打印具体条件。 */
#define CHECK(condition)                                                        \
  do                                                                            \
  {                                                                             \
    if (!(condition))                                                           \
    {                                                                           \
      fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #condition,              \
              __FILE__, __LINE__);                                             \
      return 1;                                                                 \
    }                                                                           \
  } while (0)

/** @brief 验证 U16/I16/U32/I32 的协议小端编码保持补码位型。 */
static int TestLittleEndianEncoding(void)
{
  uint8_t bytes[8] = {0};

  Communication_WriteU16Le(bytes, UINT16_C(0xA1B2));
  CHECK(bytes[0] == 0xB2U && bytes[1] == 0xA1U);
  Communication_WriteI16Le(bytes, (int16_t)-2);
  CHECK(bytes[0] == 0xFEU && bytes[1] == 0xFFU);
  Communication_WriteU32Le(bytes, UINT32_C(0x10203040));
  CHECK(bytes[0] == 0x40U && bytes[1] == 0x30U &&
        bytes[2] == 0x20U && bytes[3] == 0x10U);
  Communication_WriteI32Le(bytes, INT32_MIN);
  CHECK(bytes[0] == 0x00U && bytes[1] == 0x00U &&
        bytes[2] == 0x00U && bytes[3] == 0x80U);
  return 0;
}

/** @brief 验证遥测窄化和浮点定点化在正负边界均饱和/四舍五入。 */
static int TestTelemetryQuantization(void)
{
  CHECK(Communication_ClampElapsedToU16(100U) == 100U);
  CHECK(Communication_ClampElapsedToU16(UINT32_MAX) == UINT16_MAX);
  CHECK(Communication_ComputeSampleAgeMs(110U, 100U) == 10U);
  CHECK(Communication_ComputeSampleAgeMs(100U, 102U) == 0U);
  CHECK(Communication_ComputeSampleAgeMs(5U, UINT32_MAX - 4U) == 10U);
  CHECK(Communication_ComputeSampleAgeMs(70000U, 0U) == UINT16_MAX);
  CHECK(Communication_ClampInt32ToI16(1234) == 1234);
  CHECK(Communication_ClampInt32ToI16(INT32_MIN) == INT16_MIN);
  CHECK(Communication_ClampInt32ToI16(INT32_MAX) == INT16_MAX);
  CHECK(Communication_RoundFloatToI32(1.49f, 100.0f) == 149);
  CHECK(Communication_RoundFloatToI32(1.50f, 100.0f) == 150);
  CHECK(Communication_RoundFloatToI32(-1.49f, 100.0f) == -149);
  CHECK(Communication_RoundFloatToI32(-1.50f, 100.0f) == -150);
  return 0;
}

/**
 * @brief 构造一个跨 DMA 环边界的 frame view，验证通信层读取不复制 payload。
 */
static int TestCrossRingPayloadReads(void)
{
  uint8_t first_data[] = {0x11U, 0x22U, 0x33U, 0x44U};
  uint8_t second_data[] = {0x55U, 0x66U, 0x77U, 0x88U,
                           0x99U, 0xAAU, 0xBBU, 0xCCU};
  ChassisProtocolFrameView frame = {0};
  uint8_t u8;
  uint16_t u16;
  uint32_t u32;
  uint64_t u64;

  frame.payload[0].data = first_data;
  frame.payload[0].length = sizeof(first_data);
  frame.payload[1].data = second_data;
  frame.payload[1].length = sizeof(second_data);
  frame.payload_span_count = 2U;
  frame.payload_length = (uint16_t)(sizeof(first_data) + sizeof(second_data));

  CHECK(Communication_ReadU8(&frame, 0U, &u8) && u8 == 0x11U);
  CHECK(Communication_ReadU16(&frame, 3U, &u16) && u16 == 0x5544U);
  CHECK(Communication_ReadU32(&frame, 2U, &u32) && u32 == 0x66554433U);
  CHECK(Communication_ReadU64(&frame, 4U, &u64) &&
        u64 == UINT64_C(0xCCBBAA9988776655));
  CHECK(!Communication_ReadU32(&frame, frame.payload_length - 2U, &u32));
  CHECK(!Communication_ReadU8(&frame, frame.payload_length, &u8));
  CHECK(!Communication_ReadU8(NULL, 0U, &u8));
  CHECK(!ChassisProtocol_ReadU8(frame.payload, 3U, 0U, &u8));
  return 0;
}

/** @brief 验证周期参数更新会从当前时刻重新安排 deadline。 */
static int TestPeriodScheduling(void)
{
  uint32_t period = 100U;
  uint32_t next_due = 500U;

  Communication_SetPeriod(&period, &next_due, 1000U, 20U);
  CHECK(period == 20U && next_due == 1020U);
  Communication_SetPeriod(&period, &next_due, 2000U, 0U);
  CHECK(period == 20U && next_due == 1020U);
  Communication_SetPeriod(NULL, &next_due, 0U, 10U);
  Communication_SetPeriod(&period, NULL, 0U, 10U);
  return 0;
}

/** @brief 运行通信编解码辅助回归测试。 */
int main(void)
{
  CHECK(TestLittleEndianEncoding() == 0);
  CHECK(TestTelemetryQuantization() == 0);
  CHECK(TestCrossRingPayloadReads() == 0);
  CHECK(TestPeriodScheduling() == 0);
  puts("communication_codec_test: PASS");
  return 0;
}
