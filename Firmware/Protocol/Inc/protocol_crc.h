#ifndef PROTOCOL_CRC_H
#define PROTOCOL_CRC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool ProtocolCrc16_Calculate(const uint8_t *data, size_t length,
                             uint16_t *result);
bool ProtocolCrc16_CalculateSegments(const uint8_t *first,
                                     size_t first_length,
                                     const uint8_t *second,
                                     size_t second_length,
                                     uint16_t *result);
bool ProtocolCrc16_StoreLittleEndian(uint16_t crc, uint8_t output[2]);
bool ProtocolCrc16_VerifyLittleEndian(const uint8_t *data, size_t length,
                                      const uint8_t expected[2]);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_CRC_H */
