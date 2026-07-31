#include "platform_uart_imu.h"

#include "main.h"
#include "platform_uart_dma_rx.h"
#include "usart.h"

#if defined(__GNUC__)
__attribute__((section(".dma_buffer.usart2_rx"), aligned(32)))
#endif
static uint8_t imu_rx_dma_buffer[PLATFORM_UART_IMU_RX_BUFFER_SIZE];

static PlatformUartDmaRx imu_rx_instance;

bool PlatformUartImu_Start(osThreadId_t owner_task)
{
  if (!PlatformUartDmaRx_Init(&imu_rx_instance, &huart2, imu_rx_dma_buffer,
                              (uint16_t)PLATFORM_UART_IMU_RX_BUFFER_SIZE,
                              PLATFORM_UART_IMU_SIGNAL_DATA,
                              PLATFORM_UART_IMU_SIGNAL_ERROR))
  {
    return false;
  }

  return PlatformUartDmaRx_Start(&imu_rx_instance, owner_task);
}

bool PlatformUartImu_Recover(void)
{
  return PlatformUartDmaRx_Recover(&imu_rx_instance);
}

bool PlatformUartImu_SetBaudRate(uint32_t baudrate)
{
  return PlatformUartDmaRx_ReconfigureBaud(&imu_rx_instance, baudrate);
}

bool PlatformUartImu_Transmit(const uint8_t *data, size_t length,
                              uint32_t timeout_ms)
{
  if ((data == NULL) || (length == 0U))
  {
    return false;
  }

  return HAL_UART_Transmit(&huart2, (uint8_t *)data, (uint16_t)length,
                           timeout_ms) == HAL_OK;
}

size_t PlatformUartImu_Available(void)
{
  return PlatformUartDmaRx_Available(&imu_rx_instance);
}

bool PlatformUartImu_Peek(size_t offset, uint8_t *value)
{
  return PlatformUartDmaRx_Peek(&imu_rx_instance, offset, value);
}

bool PlatformUartImu_GetSpans(size_t offset, size_t length,
                              const uint8_t **first, size_t *first_length,
                              const uint8_t **second, size_t *second_length)
{
  return PlatformUartDmaRx_GetSpans(&imu_rx_instance, offset, length, first,
                                    first_length, second, second_length);
}

bool PlatformUartImu_Consume(size_t length)
{
  return PlatformUartDmaRx_Consume(&imu_rx_instance, length);
}

bool PlatformUartImu_TrimOverrun(size_t *dropped_bytes)
{
  return PlatformUartDmaRx_TrimOverrun(&imu_rx_instance, dropped_bytes);
}

uint32_t PlatformUartImu_TakeErrors(void)
{
  return PlatformUartDmaRx_TakeErrors(&imu_rx_instance);
}

bool PlatformUartImu_ErrorRequiresRecovery(uint32_t errors)
{
  return PlatformUartDmaRx_ErrorRequiresRecovery(errors);
}
