/**
 * @file platform.h
 * @brief 平台资源注册、统一毫秒时基和启动失败停机公共接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化平台公共资源。
 *
 * 注册 I2C1/I2C2 总线互斥体并运行 CRC16 自检；任一步失败都会进入不可恢复
 * 的安全停机，不允许应用层在平台未就绪时继续启动传感器或执行器。
 */
void Platform_Init(void);

/**
 * @brief 返回 HAL 系统滴答提供的单调毫秒计数。
 * @return 自启动以来的毫秒数，按 uint32_t 自然回绕。
 */
uint32_t Platform_TimeMilliseconds(void);

/**
 * @brief 将毫秒超时向上换算为 CMSIS-RTOS tick。
 * @param milliseconds 输入超时，单位 ms；0 也至少返回 1 tick。
 * @return 不溢出 uint32_t 的 tick 数。
 */
uint32_t Platform_MillisecondsToKernelTicks(uint32_t milliseconds);

/**
 * @brief 进入平台级不可恢复停机状态。
 *
 * 该接口关闭中断后永久停留在死循环中，供启动自检或硬件资源注册失败路径
 * 使用；调用者不能依赖它返回。
 */
void Platform_Panic(void);

/**
 * @brief 平台级故障停机的板级输出钩子。
 *
 * 默认实现为空操作；电机板级模块提供强定义，在进入不可恢复停机前清零并
 * 关闭所有 PWM。这样平台层不依赖具体电机驱动，同时保留最后一道硬件停机路径。
 */
void Platform_PanicStopOutputs(void);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_H */
