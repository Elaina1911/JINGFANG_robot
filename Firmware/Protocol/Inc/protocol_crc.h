/**
 * @file protocol_crc.h
 * @brief 协议 CRC16-Modbus 连续/跨环计算接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef PROTOCOL_CRC_H
#define PROTOCOL_CRC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 对连续数据计算 CRC16-Modbus。 */
bool ProtocolCrc16_Calculate(const uint8_t *data, size_t length,
                             uint16_t *result);
/** @brief 对两个连续 span 计算同一条 CRC 流。 */
bool ProtocolCrc16_CalculateSegments(const uint8_t *first,
                                     size_t first_length,
                                     const uint8_t *second,
                                     size_t second_length,
                                     uint16_t *result);
/** @brief 以低字节在前格式保存 CRC。 */
bool ProtocolCrc16_StoreLittleEndian(uint16_t crc, uint8_t output[2]);
/** @brief 校验低字节在前的 CRC 字段。 */
bool ProtocolCrc16_VerifyLittleEndian(const uint8_t *data, size_t length,
                                      const uint8_t expected[2]);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_CRC_H */
