#include "protocol_crc.h"

#include "platform_crc.h"

bool ProtocolCrc16_Calculate(const uint8_t *data, size_t length,
                             uint16_t *result)
{
  return Platform_Crc16ModbusCalculate(data, length, result);
}

bool ProtocolCrc16_CalculateSegments(const uint8_t *first,
                                     size_t first_length,
                                     const uint8_t *second,
                                     size_t second_length,
                                     uint16_t *result)
{
  return Platform_Crc16ModbusCalculateSegments(
      first, first_length, second, second_length, result);
}

bool ProtocolCrc16_StoreLittleEndian(uint16_t crc, uint8_t output[2])
{
  if (output == NULL)
  {
    return false;
  }

  output[0] = (uint8_t)(crc & UINT16_C(0x00FF));
  output[1] = (uint8_t)(crc >> 8U);
  return true;
}

bool ProtocolCrc16_VerifyLittleEndian(const uint8_t *data, size_t length,
                                      const uint8_t expected[2])
{
  uint16_t calculated;

  if ((expected == NULL) ||
      !ProtocolCrc16_Calculate(data, length, &calculated))
  {
    return false;
  }

  return (expected[0] == (uint8_t)(calculated & UINT16_C(0x00FF))) &&
         (expected[1] == (uint8_t)(calculated >> 8U));
}
