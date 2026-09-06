/**
 * @file hardware_test_config.h
 * @brief 传感器实机测试目标的公共配置。
 */
#ifndef HARDWARE_TEST_CONFIG_H
#define HARDWARE_TEST_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 电机轴到车轮轴的减速比，按 30:1 计算。 */
#define HARDWARE_TEST_ENCODER_GEAR_RATIO 30U
#define HARDWARE_TEST_ENCODER_POLE_PAIRS 12U
/** @brief 每车轮机械圈 AB 霍尔计数：12 极对 × 四倍频 × 减速比。 */
#define HARDWARE_TEST_ENCODER_COUNTS_PER_REVOLUTION \
  (HARDWARE_TEST_ENCODER_POLE_PAIRS * 4U * HARDWARE_TEST_ENCODER_GEAR_RATIO)
/** @brief AB 编码器停止超时，单位 ms。 */
#define HARDWARE_TEST_ENCODER_STOP_TIMEOUT_MS 1000U
/** @brief AB 编码器窗口测速最小计数差。 */
#define HARDWARE_TEST_ENCODER_WINDOW_MIN_COUNTS 2U

/** @brief 诊断文本周期，单位 ms。 */
#define HARDWARE_TEST_LOG_PERIOD_MS 100U
/** @brief 任务轮询周期，单位 ms。 */
#define HARDWARE_TEST_POLL_PERIOD_MS 20U

/** @brief PF12 电池测量结果的输出周期，单位 ms。 */
#define HARDWARE_TEST_ADC_REPORT_PERIOD_MS 500U
/** @brief ADC 单次转换轮询超时，单位 ms。 */
#define HARDWARE_TEST_ADC_POLL_TIMEOUT_MS 20U
/** @brief ADC1 规则组转换总数；PF12 位于最后一个转换序号。 */
#define HARDWARE_TEST_ADC1_CONVERSION_COUNT 3U
/** @brief 每轮滤波使用的有效样本数；另外先读取并丢弃一个稳定样本。 */
#define HARDWARE_TEST_ADC_FILTER_SAMPLE_COUNT 32U
/** @brief 相邻 ADC 有效样本之间的间隔，单位 ms。 */
#define HARDWARE_TEST_ADC_SAMPLE_INTERVAL_MS 2U
/**
 * @brief 一阶 IIR 新输入权重的二进制移位数。
 *
 * 滤波公式为 y += (x - y) / 2^N；当前 N=3，即每轮新均值权重为 1/8，
 * 在约 500 ms 的更新周期下适合观察变化较慢的电池电压。
 */
#define HARDWARE_TEST_ADC_IIR_SHIFT 3U
/** @brief ADC 换算采用的模拟参考电压，单位 mV。 */
#define HARDWARE_TEST_ADC_REFERENCE_MV 3300U
/** @brief 电池正极到 PF12 采样点的上拉分压电阻，单位 kΩ。 */
#define HARDWARE_TEST_BATTERY_DIVIDER_HIGH_KOHM 100U
/** @brief PF12 采样点到 GND 的下拉分压电阻，单位 kΩ。 */
#define HARDWARE_TEST_BATTERY_DIVIDER_LOW_KOHM 33U

#if HARDWARE_TEST_ADC_FILTER_SAMPLE_COUNT < 3U
#error "HARDWARE_TEST_ADC_FILTER_SAMPLE_COUNT must be at least 3"
#endif

#if (HARDWARE_TEST_ADC_IIR_SHIFT == 0U) || \
    (HARDWARE_TEST_ADC_IIR_SHIFT > 15U)
#error "HARDWARE_TEST_ADC_IIR_SHIFT must be in range 1..15"
#endif

/** @brief IMU 默认目标波特率。 */
#define HARDWARE_TEST_IMU_TARGET_BAUDRATE 921600U
/** @brief IMU 首次探测窗口，单位 ms。 */
#define HARDWARE_TEST_IMU_BOOT_PROBE_MS 300U
/** @brief IMU 重新尝试间隔，单位 ms。 */
#define HARDWARE_TEST_IMU_RETRY_DELAY_MS 1000U
/** @brief IMU 样本超时，单位 ms。 */
#define HARDWARE_TEST_IMU_SAMPLE_TIMEOUT_MS 100U
/** @brief IMU 运行时配置命令发送超时，单位 ms。 */
#define HARDWARE_TEST_IMU_COMMAND_TIMEOUT_MS 20U
/** @brief IMU 十轴数据全量主动上报。 */
#define HARDWARE_TEST_IMU_REPORT_FLAGS 0x1FU
/** @brief Hiwonder 250 Hz 返回速率编码。 */
#define HARDWARE_TEST_IMU_RETURN_RATE_CODE 0x00U

/** @brief 前方 ToF 停止距离，单位 mm。 */
#define HARDWARE_TEST_TOF_FRONT_STOP_MM 300U
/** @brief 前方 ToF 释放距离，单位 mm。 */
#define HARDWARE_TEST_TOF_FRONT_RELEASE_MM 400U
/** @brief 侧向 ToF 停止距离，单位 mm。 */
#define HARDWARE_TEST_TOF_SIDE_STOP_MM 200U
/** @brief 侧向 ToF 释放距离，单位 mm。 */
#define HARDWARE_TEST_TOF_SIDE_RELEASE_MM 300U
/** @brief ToF 样本超时，单位 ms。 */
#define HARDWARE_TEST_TOF_SAMPLE_TIMEOUT_MS 150U
/** @brief ToF 设备恢复初始退避，单位 ms。 */
#define HARDWARE_TEST_TOF_RECOVERY_INITIAL_DELAY_MS 500U
/** @brief ToF 设备恢复最大退避，单位 ms。 */
#define HARDWARE_TEST_TOF_RECOVERY_MAX_DELAY_MS 5000U

/** @brief USART3 收发压力测试固定帧长度，必须小于 DMA 接收环容量。 */
#define HARDWARE_TEST_UART_STRESS_FRAME_SIZE 512U
/** @brief USART3 压力测试统计报告周期，单位 ms。 */
#define HARDWARE_TEST_UART_STRESS_REPORT_PERIOD_MS 2000U
/** @brief 压力测试启动 DMA 发送时允许的 HAL 超时，单位 ms。 */
#define HARDWARE_TEST_UART_STRESS_TX_TIMEOUT_MS 20U

/** @brief ASCII 文本测试发送周期，单位 ms。 */
#define HARDWARE_TEST_UART_TEXT_PERIOD_MS 1000U
/** @brief ASCII 文本测试统计报告周期，单位 ms。 */
#define HARDWARE_TEST_UART_TEXT_REPORT_PERIOD_MS 2000U
/** @brief ASCII 文本测试阻塞发送超时，单位 ms。 */
#define HARDWARE_TEST_UART_TEXT_TX_TIMEOUT_MS 100U
/** @brief ASCII 文本测试单行缓冲容量，必须覆盖一整行诊断文本。 */
#define HARDWARE_TEST_UART_TEXT_LINE_SIZE 160U

#endif /* HARDWARE_TEST_CONFIG_H */
