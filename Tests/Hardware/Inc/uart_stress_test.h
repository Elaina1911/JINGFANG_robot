/**
 * @file uart_stress_test.h
 * @brief USART1 DMA 收发压力测试入口。
 */
#ifndef UART_STRESS_TEST_H
#define UART_STRESS_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 运行 PB14/PB15 对应 USART1 的 DMA 收发压力测试。
 *
 * 该入口只用于独立硬件测试固件，不会启动正式上位机通信、底盘控制或
 * 电机输出。测试要求外部回环：PB14(TX) 与 PB15(RX) 短接，或由 PC/CH343
 * 将收到的测试帧原样回显到 RX。
 */
void HardwareTest_RunUartStress(void);

#ifdef __cplusplus
}
#endif

#endif /* UART_STRESS_TEST_H */
