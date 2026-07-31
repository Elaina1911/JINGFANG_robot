#ifndef PLATFORM_UART_RX_H
#define PLATFORM_UART_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PLATFORM_UART_RX_BUFFER_SIZE  UINT32_C(1024)
#define PLATFORM_UART_RX_SIGNAL_DATA   UINT32_C(0x00000001)
#define PLATFORM_UART_RX_SIGNAL_ERROR  UINT32_C(0x00000002)

bool PlatformUartRx_Start(osThreadId_t owner_task);
bool PlatformUartRx_Recover(void);
size_t PlatformUartRx_Available(void);
bool PlatformUartRx_Peek(size_t offset, uint8_t *value);
bool PlatformUartRx_GetSpans(size_t offset, size_t length,
                             const uint8_t **first, size_t *first_length,
                             const uint8_t **second, size_t *second_length);
bool PlatformUartRx_Consume(size_t length);
bool PlatformUartRx_TrimOverrun(size_t *dropped_bytes);
uint32_t PlatformUartRx_TakeErrors(void);
bool PlatformUartRx_ErrorRequiresRecovery(uint32_t errors);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_UART_RX_H */
