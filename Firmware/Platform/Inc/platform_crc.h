#ifndef PLATFORM_CRC_H
#define PLATFORM_CRC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool Platform_Crc16ModbusCalculate(const uint8_t *data, size_t length,
                                   uint16_t *result);
bool Platform_Crc16ModbusCalculateSegments(const uint8_t *first,
                                           size_t first_length,
                                           const uint8_t *second,
                                           size_t second_length,
                                           uint16_t *result);
bool Platform_Crc16ModbusSelfTest(void);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_CRC_H */
