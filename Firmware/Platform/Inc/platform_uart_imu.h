#ifndef PLATFORM_UART_IMU_H
#define PLATFORM_UART_IMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PLATFORM_UART_IMU_RX_BUFFER_SIZE  UINT32_C(1024)
#define PLATFORM_UART_IMU_SIGNAL_DATA     UINT32_C(0x00000001)
#define PLATFORM_UART_IMU_SIGNAL_ERROR    UINT32_C(0x00000002)

bool PlatformUartImu_Start(osThreadId_t owner_task);
bool PlatformUartImu_Recover(void);
bool PlatformUartImu_SetBaudRate(uint32_t baudrate);
bool PlatformUartImu_Transmit(const uint8_t *data, size_t length,
                              uint32_t timeout_ms);
size_t PlatformUartImu_Available(void);
bool PlatformUartImu_Peek(size_t offset, uint8_t *value);
bool PlatformUartImu_GetSpans(size_t offset, size_t length,
                              const uint8_t **first, size_t *first_length,
                              const uint8_t **second, size_t *second_length);
bool PlatformUartImu_Consume(size_t length);
bool PlatformUartImu_TrimOverrun(size_t *dropped_bytes);
uint32_t PlatformUartImu_TakeErrors(void);
bool PlatformUartImu_ErrorRequiresRecovery(uint32_t errors);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_UART_IMU_H */
