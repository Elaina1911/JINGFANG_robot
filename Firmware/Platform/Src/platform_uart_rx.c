#include "platform_uart_rx.h"

#include "main.h"
#include "platform_uart_dma_rx.h"
#include "usart.h"

#if defined(__GNUC__)
__attribute__((section(".dma_buffer.usart1_rx"), aligned(32)))
#endif
static uint8_t rx_dma_buffer[PLATFORM_UART_RX_BUFFER_SIZE];

static PlatformUartDmaRx rx_instance;

bool PlatformUartRx_Start(osThreadId_t owner_task)
{
  if (!PlatformUartDmaRx_Init(&rx_instance, &huart1, rx_dma_buffer,
                              (uint16_t)PLATFORM_UART_RX_BUFFER_SIZE,
                              PLATFORM_UART_RX_SIGNAL_DATA,
                              PLATFORM_UART_RX_SIGNAL_ERROR))
  {
    return false;
  }

  return PlatformUartDmaRx_Start(&rx_instance, owner_task);
}

bool PlatformUartRx_Recover(void)
{
  return PlatformUartDmaRx_Recover(&rx_instance);
}

size_t PlatformUartRx_Available(void)
{
  return PlatformUartDmaRx_Available(&rx_instance);
}

bool PlatformUartRx_Peek(size_t offset, uint8_t *value)
{
  return PlatformUartDmaRx_Peek(&rx_instance, offset, value);
}

bool PlatformUartRx_GetSpans(size_t offset, size_t length,
                             const uint8_t **first, size_t *first_length,
                             const uint8_t **second, size_t *second_length)
{
  return PlatformUartDmaRx_GetSpans(&rx_instance, offset, length, first,
                                    first_length, second, second_length);
}

bool PlatformUartRx_Consume(size_t length)
{
  return PlatformUartDmaRx_Consume(&rx_instance, length);
}

bool PlatformUartRx_TrimOverrun(size_t *dropped_bytes)
{
  return PlatformUartDmaRx_TrimOverrun(&rx_instance, dropped_bytes);
}

uint32_t PlatformUartRx_TakeErrors(void)
{
  return PlatformUartDmaRx_TakeErrors(&rx_instance);
}

bool PlatformUartRx_ErrorRequiresRecovery(uint32_t errors)
{
  return PlatformUartDmaRx_ErrorRequiresRecovery(errors);
}
