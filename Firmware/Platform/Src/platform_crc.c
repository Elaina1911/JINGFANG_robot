/**
 * @file platform_crc.c
 * @brief STM32H7 CRC 外设的 CRC16-Modbus 平台适配。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明模块边界、状态流转和错误处理。
 */
#include "platform_crc.h"

#include "crc.h"

/**
 * @brief 使用已配置的 CRC 外设计算连续数据 CRC16-Modbus。
 * @note 具体多项式、初值、输入/输出反射由 CubeMX CRC 外设配置决定；SelfTest 用
 * `123456789 -> 0x4B37` 验证固件配置与协议约定一致。
 */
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

/** @brief 先 HAL_CRC_Calculate 再 HAL_CRC_Accumulate 处理跨环两段数据。 */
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

/** @brief 执行 Modbus 标准向量自检，返回 CRC 外设配置是否正确。 */
bool Platform_Crc16ModbusSelfTest(void)
{
  static const uint8_t check_input[] = {
      '1', '2', '3', '4', '5', '6', '7', '8', '9'};
  uint16_t result;

  return Platform_Crc16ModbusCalculate(check_input, sizeof(check_input),
                                       &result) &&
         (result == UINT16_C(0x4B37));
}
