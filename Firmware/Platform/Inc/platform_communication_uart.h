/**
 * @file platform_communication_uart.h
 * @brief 根据产品配置选择上位机通信使用的 UART HAL 实例。
 *
 * USART3 与 UART8 的引脚、DMA 和中断均由 CubeMX 维护。本文件只完成业务实例
 * 绑定，避免接收、发送和回调路径分别写死不同 UART。
 */
#ifndef PLATFORM_COMMUNICATION_UART_H
#define PLATFORM_COMMUNICATION_UART_H

#include "app_config.h"
#include "usart.h"

/**
 * @brief 返回当前编译配置选中的上位机通信 UART。
 * @return USART3 或 UART8 的 HAL 句柄，生命周期覆盖整个固件运行期。
 */
static inline UART_HandleTypeDef *PlatformCommunicationUart_Handle(void)
{
#if (APP_COMMUNICATION_UART == APP_COMMUNICATION_UART_UART8)
  return &huart8;
#else
  return &huart3;
#endif
}

#endif /* PLATFORM_COMMUNICATION_UART_H */
