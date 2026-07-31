/**
 * @file platform_crc.h
 * @brief STM32H7 CRC16-Modbus 外设适配接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef PLATFORM_CRC_H
#define PLATFORM_CRC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 使用 CRC 外设计算连续数据 CRC16-Modbus。 */
bool Platform_Crc16ModbusCalculate(const uint8_t *data, size_t length,
                                   uint16_t *result);
/** @brief 使用 Calculate+Accumulate 计算跨环双 span CRC。 */
bool Platform_Crc16ModbusCalculateSegments(const uint8_t *first,
                                           size_t first_length,
                                           const uint8_t *second,
                                           size_t second_length,
                                           uint16_t *result);
/** @brief 用 `123456789` 标准向量检查 CRC 外设配置。 */
bool Platform_Crc16ModbusSelfTest(void);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_CRC_H */
