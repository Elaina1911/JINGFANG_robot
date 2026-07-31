/**
 * @file protocol_crc.c
 * @brief 协议层 CRC16-Modbus 包装和小端校验辅助。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明模块边界、状态流转和错误处理。
 */
#include "protocol_crc.h"

#include "platform_crc.h"

/** @brief 对连续字节计算 CRC16-Modbus。 */
bool ProtocolCrc16_Calculate(const uint8_t *data, size_t length,
                             uint16_t *result)
{
  return Platform_Crc16ModbusCalculate(data, length, result);
}

/** @brief 对最多两个跨环片段连续计算 CRC16-Modbus，避免拼接副本。 */
bool ProtocolCrc16_CalculateSegments(const uint8_t *first,
                                     size_t first_length,
                                     const uint8_t *second,
                                     size_t second_length,
                                     uint16_t *result)
{
  return Platform_Crc16ModbusCalculateSegments(
      first, first_length, second, second_length, result);
}

/** @brief 将 CRC 低字节在前写入 output[2]。 */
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

/** @brief 计算数据 CRC 并与低字节在前的 expected[2] 比较。 */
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
