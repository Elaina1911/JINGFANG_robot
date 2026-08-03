/**
 * @file quadrature_decoder.c
 * @brief 与 GPIO 引脚无关的 AB 相四倍频状态转移解码器。
 *
 * phase_state 的 bit0=A、bit1=B。每次任一相边沿后由板级层采样两相并调用
 * Update，因此一个完整 AB 周期产生 4 个计数。12 极对对应的机械每圈换算由
 * wheel_speed_estimator 配置处理，本解码器只维护无单位累计边沿数。
 */
#include "quadrature_decoder.h"

#include <limits.h>
#include <stddef.h>

#define QUADRATURE_STATE_MASK     0x03U
#define QUADRATURE_DELTA_INVALID  2

/**
 * @brief 查询两位历史状态到当前状态对应的 -1、0、+1 或非法跳变。
 *
 * 正方向定义为 00 -> 01 -> 11 -> 10 -> 00（A 超前 B）。同时翻转两位通常
 * 表示漏采边沿或毛刺，返回 QUADRATURE_DELTA_INVALID，不猜测运动方向。
 */
static int8_t QuadratureDecoder_TransitionDelta(uint8_t previous,
                                                uint8_t current)
{
  static const int8_t transition_delta[16] = {
     0,  1, -1,  QUADRATURE_DELTA_INVALID,
    -1,  0,  QUADRATURE_DELTA_INVALID,  1,
     1,  QUADRATURE_DELTA_INVALID,  0, -1,
     QUADRATURE_DELTA_INVALID, -1,  1,  0
  };

  return transition_delta[((previous & QUADRATURE_STATE_MASK) << 2U) |
                          (current & QUADRATURE_STATE_MASK)];
}

/** @brief 累加一个合法边沿，并为 int32_t 累计计数定义环绕行为。 */
static void QuadratureDecoder_AddDelta(QuadratureDecoder *decoder,
                                       int8_t delta)
{
  if (delta > 0)
  {
    decoder->count = (decoder->count == INT32_MAX) ?
                       INT32_MIN : (decoder->count + 1);
  }
  else if (delta < 0)
  {
    decoder->count = (decoder->count == INT32_MIN) ?
                       INT32_MAX : (decoder->count - 1);
  }
}

/** @brief 设置软件方向并清零计数、状态和非法跳变统计。 */
bool QuadratureDecoder_Init(QuadratureDecoder *decoder,
                            bool direction_inverted)
{
  if (decoder == NULL)
  {
    return false;
  }

  decoder->direction_inverted = direction_inverted;
  QuadratureDecoder_Reset(decoder);
  return true;
}

/** @brief 清零累计位置，并要求下一次采样只建立初始 AB 状态。 */
void QuadratureDecoder_Reset(QuadratureDecoder *decoder)
{
  if (decoder == NULL)
  {
    return;
  }

  decoder->count = 0;
  decoder->invalid_transitions = 0U;
  decoder->state = 0U;
  decoder->has_state = false;
}

/**
 * @brief 提交一次 AB 两位采样并更新四倍频累计计数。
 *
 * 第一次采样不产生位移；重复状态返回 0；非法两位跳变累计错误但不修改位置；
 * 合法跳变在可选方向反相后返回 -1 或 +1。
 */
int8_t QuadratureDecoder_Update(QuadratureDecoder *decoder,
                                uint8_t phase_state)
{
  int8_t delta;

  if ((decoder == NULL) ||
      ((phase_state & (uint8_t)~QUADRATURE_STATE_MASK) != 0U))
  {
    if (decoder != NULL)
    {
      decoder->invalid_transitions++;
    }
    return 0;
  }

  if (!decoder->has_state)
  {
    decoder->state = phase_state;
    decoder->has_state = true;
    return 0;
  }

  delta = QuadratureDecoder_TransitionDelta(decoder->state, phase_state);
  decoder->state = phase_state;

  if (delta == QUADRATURE_DELTA_INVALID)
  {
    decoder->invalid_transitions++;
    return 0;
  }

  if (decoder->direction_inverted)
  {
    delta = (int8_t)-delta;
  }
  QuadratureDecoder_AddDelta(decoder, delta);
  return delta;
}

/** @brief 返回有符号累计四倍频计数。 */
int32_t QuadratureDecoder_GetCount(const QuadratureDecoder *decoder)
{
  return (decoder == NULL) ? 0 : decoder->count;
}

/** @brief 返回自复位以来检测到的非法两位跳变次数。 */
uint32_t QuadratureDecoder_GetInvalidTransitionCount(
  const QuadratureDecoder *decoder)
{
  return (decoder == NULL) ? 0U : decoder->invalid_transitions;
}

/** @brief 返回最近一次有效输入的 AB 两位状态。 */
uint8_t QuadratureDecoder_GetState(const QuadratureDecoder *decoder)
{
  return (decoder == NULL) ? 0U : decoder->state;
}
