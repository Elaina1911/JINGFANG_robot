#include "protocol_crc.h"

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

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

static void TestInvalidArguments(void)
{
  uint8_t encoded[2];
  uint16_t crc;

  assert(!ProtocolCrc16_Calculate(NULL, 1U, &crc));
  assert(!ProtocolCrc16_Calculate(encoded, sizeof(encoded), NULL));
  assert(!ProtocolCrc16_StoreLittleEndian(UINT16_C(0), NULL));
  assert(!ProtocolCrc16_VerifyLittleEndian(encoded, sizeof(encoded), NULL));
}

int main(void)
{
  TestCheckValue();
  TestProtocolVectors();
  TestInvalidArguments();
  return 0;
}
