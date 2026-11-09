/**
 * @file stm32h7xx_hal.h
 * @brief 主机测试使用的最小 STM32 HAL UART 替身声明。
 *
 * 该替身仅覆盖 UART DMA 接收平台层测试所访问的类型、错误位和函数，避免
 * 主机测试依赖 ARM CMSIS 内联汇编或 STM32 设备头文件。
 */
#ifndef JINGFANG_TEST_STM32H7XX_HAL_H
#define JINGFANG_TEST_STM32H7XX_HAL_H

#include <stdint.h>

typedef struct { uint32_t unused; } I2C_HandleTypeDef;
uint32_t HAL_GetTick(void);

typedef enum
{
  HAL_OK = 0,
  HAL_ERROR = 1
} HAL_StatusTypeDef;

typedef struct
{
  uint32_t BaudRate;
} UART_InitTypeDef;

typedef struct
{
  UART_InitTypeDef Init;
  uint32_t ErrorCode;
} UART_HandleTypeDef;

#define HAL_UART_ERROR_NONE UINT32_C(0x00000000)
#define HAL_UART_ERROR_PE   UINT32_C(0x00000001)
#define HAL_UART_ERROR_NE   UINT32_C(0x00000002)
#define HAL_UART_ERROR_FE   UINT32_C(0x00000004)
#define HAL_UART_ERROR_ORE  UINT32_C(0x00000008)
#define HAL_UART_ERROR_DMA  UINT32_C(0x00000010)
#define HAL_UART_ERROR_RTO  UINT32_C(0x00000020)

#define UART_CLEAR_PEF  UINT32_C(0x00000001)
#define UART_CLEAR_FEF  UINT32_C(0x00000002)
#define UART_CLEAR_NEF  UINT32_C(0x00000004)
#define UART_CLEAR_OREF UINT32_C(0x00000008)
#define UART_CLEAR_IDLEF UINT32_C(0x00000010)
#define UART_CLEAR_RTOF UINT32_C(0x00000020)

#define UART_RXDATA_FLUSH_REQUEST UINT32_C(0x00000001)

/** @brief 主机测试记录的 UART HAL 调用桩。 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart,
                                               uint8_t *buffer,
                                               uint16_t length);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_DeInit(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart,
                                    uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout_ms);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
                                        uint8_t *data,
                                        uint16_t length);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart);

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);

/** @brief 主机测试钩子：记录 UART 标志清除和接收数据冲刷请求。 */
void TestHalUartClearFlag(UART_HandleTypeDef *huart, uint32_t flags);
void TestHalUartSendRequest(UART_HandleTypeDef *huart, uint32_t request);

#define __HAL_UART_CLEAR_FLAG(huart, flags) \
  TestHalUartClearFlag((huart), (flags))
#define __HAL_UART_SEND_REQ(huart, request) \
  TestHalUartSendRequest((huart), (request))

#endif /* JINGFANG_TEST_STM32H7XX_HAL_H */
