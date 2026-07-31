/**
 * @file main.h
 * @brief 主机测试使用的 Cortex-M 屏障和中断状态替身。
 */
#ifndef JINGFANG_TEST_MAIN_H
#define JINGFANG_TEST_MAIN_H

#include <stdint.h>

/** @brief 主机没有 DMA/CPU 重排要求，屏障替身保持编译期语义。 */
#define __DMB() ((void)0)

/** @brief 主机测试始终模拟为可响应中断的线程上下文。 */
static inline uint32_t __get_PRIMASK(void)
{
  return 0U;
}

static inline void __disable_irq(void)
{
}

static inline void __enable_irq(void)
{
}

/** @brief 主机测试始终模拟为任务上下文而非中断上下文。 */
static inline uint32_t __get_IPSR(void)
{
  return 0U;
}

#endif /* JINGFANG_TEST_MAIN_H */
