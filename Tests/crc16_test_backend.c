/**
 * @file crc16_test_backend.c
 * @brief JINGFANG 巡检机器人 crc16_test_backend.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "platform_crc.h"

/** @brief 实现主机测试使用的 CRC16 更新后端，与目标平台结果交叉校验。 */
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

/** @brief 提供主机测试环境的连续 CRC16 后端实现。 */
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

/** @brief 提供主机测试环境的跨 ring 双片段 CRC16 后端实现。 */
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
