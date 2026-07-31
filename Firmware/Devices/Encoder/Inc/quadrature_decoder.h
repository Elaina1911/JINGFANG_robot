/**
 * @file quadrature_decoder.h
 * @brief 可换引脚的 AB 相四倍频解码核心接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef QUADRATURE_DECODER_H
#define QUADRATURE_DECODER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /** 有符号累计边沿计数，完整 AB 周期为 4 计数。 */
  int32_t count;
  /** 漏边沿、毛刺或非法 phase_state 的累计次数。 */
  uint32_t invalid_transitions;
  /** 最近一次 AB 两位状态。 */
  uint8_t state;
  bool has_state;
  /** 为左右轮机械安装差异提供的软件方向反相。 */
  bool direction_inverted;
} QuadratureDecoder;

/** @brief 初始化解码器并配置方向。 */
bool QuadratureDecoder_Init(QuadratureDecoder *decoder,
                            bool direction_inverted);
/** @brief 清零位置与错误统计。 */
void QuadratureDecoder_Reset(QuadratureDecoder *decoder);
/** @brief 解码一次 AB 两位采样，返回本次 -1/0/+1 增量。 */
int8_t QuadratureDecoder_Update(QuadratureDecoder *decoder,
                                uint8_t phase_state);
/** @brief 读取累计四倍频计数。 */
int32_t QuadratureDecoder_GetCount(const QuadratureDecoder *decoder);
/** @brief 读取非法状态转移累计次数。 */
uint32_t QuadratureDecoder_GetInvalidTransitionCount(
  const QuadratureDecoder *decoder);
/** @brief 读取当前 AB 状态。 */
uint8_t QuadratureDecoder_GetState(const QuadratureDecoder *decoder);

#ifdef __cplusplus
}
#endif

#endif /* QUADRATURE_DECODER_H */
