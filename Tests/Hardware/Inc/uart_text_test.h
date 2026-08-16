/**
 * @file uart_text_test.h
 * @brief USART3 纯 ASCII 文本收发测试入口。
 */
#ifndef UART_TEXT_TEST_H
#define UART_TEXT_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 运行 USART3 文本发送和可选物理回环接收测试。
 *
 * 测试每秒发送一行可读 ASCII 文本；若 PB10/PB11 做物理回环，接收端还会
 * 统计能够重新识别的完整文本行。该目标不发送二进制压力帧，便于串口助手
 * 直接确认波特率、数据位和接线是否正确。
 */
void HardwareTest_RunUartText(void);

#ifdef __cplusplus
}
#endif

#endif /* UART_TEXT_TEST_H */
