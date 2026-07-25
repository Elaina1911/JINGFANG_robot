#include "platform_crc.h"

static uint16_t Crc16Update(uint16_t crc, const uint8_t *data, size_t length)
{
  for (size_t byte_index = 0U; byte_index < length; ++byte_index)
  {
    crc ^= data[byte_index];
    for (uint8_t bit_index = 0U; bit_index < 8U; ++bit_index)
    {
      crc = ((crc & 1U) != 0U) ? (uint16_t)((crc >> 1U) ^ UINT16_C(0xA001))
                               : (uint16_t)(crc >> 1U);
    }
  }

  return crc;
}

bool Platform_Crc16ModbusCalculate(const uint8_t *data, size_t length,
                                   uint16_t *result)
{
  if ((result == NULL) || ((data == NULL) && (length != 0U)))
  {
    return false;
  }

  *result = Crc16Update(UINT16_C(0xFFFF), data, length);
  return true;
}

bool Platform_Crc16ModbusCalculateSegments(const uint8_t *first,
                                           size_t first_length,
                                           const uint8_t *second,
                                           size_t second_length,
                                           uint16_t *result)
{
  uint16_t crc;

  if ((result == NULL) || ((first == NULL) && (first_length != 0U)) ||
      ((second == NULL) && (second_length != 0U)))
  {
    return false;
  }

  crc = Crc16Update(UINT16_C(0xFFFF), first, first_length);
  *result = Crc16Update(crc, second, second_length);
  return true;
}
