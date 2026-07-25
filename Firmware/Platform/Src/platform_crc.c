#include "platform_crc.h"

#include "crc.h"

bool Platform_Crc16ModbusCalculate(const uint8_t *data, size_t length,
                                   uint16_t *result)
{
  if ((result == NULL) || ((data == NULL) && (length != 0U)))
  {
    return false;
  }

#if SIZE_MAX > UINT32_MAX
  if (length > UINT32_MAX)
  {
    return false;
  }
#endif

  *result = (uint16_t)HAL_CRC_Calculate(
      &hcrc, (uint32_t *)(uintptr_t)data, (uint32_t)length);
  return true;
}

bool Platform_Crc16ModbusCalculateSegments(const uint8_t *first,
                                           size_t first_length,
                                           const uint8_t *second,
                                           size_t second_length,
                                           uint16_t *result)
{
  uint32_t crc;

  if ((result == NULL) || ((first == NULL) && (first_length != 0U)) ||
      ((second == NULL) && (second_length != 0U)))
  {
    return false;
  }

#if SIZE_MAX > UINT32_MAX
  if ((first_length > UINT32_MAX) || (second_length > UINT32_MAX))
  {
    return false;
  }
#endif

  if (first_length == 0U)
  {
    return Platform_Crc16ModbusCalculate(second, second_length, result);
  }

  crc = HAL_CRC_Calculate(&hcrc, (uint32_t *)(uintptr_t)first,
                          (uint32_t)first_length);
  if (second_length != 0U)
  {
    crc = HAL_CRC_Accumulate(&hcrc, (uint32_t *)(uintptr_t)second,
                             (uint32_t)second_length);
  }

  *result = (uint16_t)crc;
  return true;
}

bool Platform_Crc16ModbusSelfTest(void)
{
  static const uint8_t check_input[] = {
      '1', '2', '3', '4', '5', '6', '7', '8', '9'};
  uint16_t result;

  return Platform_Crc16ModbusCalculate(check_input, sizeof(check_input),
                                       &result) &&
         (result == UINT16_C(0x4B37));
}
