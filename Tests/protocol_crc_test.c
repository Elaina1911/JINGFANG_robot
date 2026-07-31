/**
 * @file protocol_crc_test.c
 * @brief JINGFANG 巡检机器人 protocol_crc_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "protocol_crc.h"

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** @brief 验证 CRC16 公开检查值与 Modbus 参考向量一致。 */
static void TestCheckValue(void)
{
  static const uint8_t input[] = {
      '1', '2', '3', '4', '5', '6', '7', '8', '9'};
  uint8_t encoded[2];
  uint16_t crc;

  assert(ProtocolCrc16_Calculate(input, sizeof(input), &crc));
  assert(crc == UINT16_C(0x4B37));
  assert(ProtocolCrc16_StoreLittleEndian(crc, encoded));
  assert(encoded[0] == UINT8_C(0x37));
  assert(encoded[1] == UINT8_C(0x4B));
  assert(ProtocolCrc16_VerifyLittleEndian(input, sizeof(input), encoded));
}

/** @brief 验证协议连续数据和跨 span 数据的 CRC 结果一致。 */
static void TestProtocolVectors(void)
{
  static const uint8_t data_frame[] = {
      0xAA, 0x55, 0x00, 0x00, 0x00, 0x03, 0x00,
      0x00, 0x00, 0x03, 0x01, 0x02, 0x03};
  static const uint8_t data_frame_crc[] = {0x07, 0x7C};
  static const uint8_t ack[] = {0xAA, 0x55, 0x00, 0x00, 0x00};
  static const uint8_t ack_crc[] = {0x2D, 0xD4};

  assert(ProtocolCrc16_VerifyLittleEndian(
      data_frame, sizeof(data_frame), data_frame_crc));
  assert(ProtocolCrc16_VerifyLittleEndian(ack, sizeof(ack), ack_crc));
}

/** @brief 验证 CRC 空指针、零长度等非法参数返回失败。 */
static void TestInvalidArguments(void)
{
  uint8_t encoded[2];
  uint16_t crc;

  assert(!ProtocolCrc16_Calculate(NULL, 1U, &crc));
  assert(!ProtocolCrc16_Calculate(encoded, sizeof(encoded), NULL));
  assert(!ProtocolCrc16_StoreLittleEndian(UINT16_C(0), NULL));
  assert(!ProtocolCrc16_VerifyLittleEndian(encoded, sizeof(encoded), NULL));
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  TestCheckValue();
  TestProtocolVectors();
  TestInvalidArguments();
  return 0;
}
