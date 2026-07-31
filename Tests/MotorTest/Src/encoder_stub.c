/**
 * @file encoder_stub.c
 * @brief 独立电机测试固件对 CubeMX TIM7 回调的无编码器桩。
 *
 * 正式固件的 `main.c` 保留 TIM7 AB 采样回调；测试固件不链接编码器服务，
 * 因此这里只提供空实现，确保测试目标不会初始化或读取编码器。
 */
#include <stdint.h>

/** @brief 忽略正式固件中的 TIM7 编码器采样回调。 */
void EncoderBoard_SampleFromISR(uint32_t now_ms)
{
  (void)now_ms;
}
