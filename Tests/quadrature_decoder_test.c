/**
 * @file quadrature_decoder_test.c
 * @brief JINGFANG 巡检机器人 quadrature_decoder_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "quadrature_decoder.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

/** @brief 按给定 AB 状态序列驱动解码器，模拟连续 GPIO 采样。 */
static void Feed(QuadratureDecoder *decoder,
                 const uint8_t *states,
                 size_t state_count)
{
  for (size_t index = 0U; index < state_count; ++index)
  {
    (void)QuadratureDecoder_Update(decoder, states[index]);
  }
}

/** @brief 验证 AB 相正向状态转移累计四倍频计数。 */
static void Test_ForwardSequence(void)
{
  static const uint8_t sequence[] = {0U, 1U, 3U, 2U, 0U};
  QuadratureDecoder decoder;

  assert(QuadratureDecoder_Init(&decoder, false));
  Feed(&decoder, sequence, sizeof(sequence) / sizeof(sequence[0]));
  assert(QuadratureDecoder_GetCount(&decoder) == 4);
  assert(QuadratureDecoder_GetInvalidTransitionCount(&decoder) == 0U);
}

/** @brief 验证 AB 相反向状态转移产生负计数。 */
static void Test_ReverseSequence(void)
{
  static const uint8_t sequence[] = {0U, 2U, 3U, 1U, 0U};
  QuadratureDecoder decoder;

  assert(QuadratureDecoder_Init(&decoder, false));
  Feed(&decoder, sequence, sizeof(sequence) / sizeof(sequence[0]));
  assert(QuadratureDecoder_GetCount(&decoder) == -4);
  assert(QuadratureDecoder_GetInvalidTransitionCount(&decoder) == 0U);
}

/** @brief 验证相位不变不会伪造边沿。 */
static void Test_NoChangeDoesNotMove(void)
{
  static const uint8_t sequence[] = {1U, 1U, 1U, 1U};
  QuadratureDecoder decoder;

  assert(QuadratureDecoder_Init(&decoder, false));
  Feed(&decoder, sequence, sizeof(sequence) / sizeof(sequence[0]));
  assert(QuadratureDecoder_GetCount(&decoder) == 0);
  assert(QuadratureDecoder_GetState(&decoder) == 1U);
}

/** @brief 验证非法跳变只计错并重新同步，不污染位置。 */
static void Test_InvalidTransitionsResync(void)
{
  static const uint8_t sequence[] = {0U, 3U, 2U, 1U};
  QuadratureDecoder decoder;

  assert(QuadratureDecoder_Init(&decoder, false));
  Feed(&decoder, sequence, sizeof(sequence) / sizeof(sequence[0]));
  assert(QuadratureDecoder_GetInvalidTransitionCount(&decoder) == 2U);
  assert(QuadratureDecoder_GetCount(&decoder) == 1);
  assert(QuadratureDecoder_GetState(&decoder) == 1U);
}

/** @brief 验证方向反相只交换 FI/BI，不改变零停机模式。 */
static void Test_DirectionInversion(void)
{
  static const uint8_t sequence[] = {0U, 1U, 3U, 2U, 0U};
  QuadratureDecoder decoder;

  assert(QuadratureDecoder_Init(&decoder, true));
  Feed(&decoder, sequence, sizeof(sequence) / sizeof(sequence[0]));
  assert(QuadratureDecoder_GetCount(&decoder) == -4);
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_ForwardSequence();
  Test_ReverseSequence();
  Test_NoChangeDoesNotMove();
  Test_InvalidTransitionsResync();
  Test_DirectionInversion();
  puts("quadrature_decoder_test: ok");
  return 0;
}
