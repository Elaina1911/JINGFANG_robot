#include "quadrature_decoder.h"

#include <limits.h>
#include <stddef.h>

#define QUADRATURE_STATE_MASK     0x03U
#define QUADRATURE_DELTA_INVALID  2

static int8_t QuadratureDecoder_TransitionDelta(uint8_t previous,
                                                uint8_t current)
{
  /*
   * State encoding is bit0=A, bit1=B. Positive direction is
   * 0 -> 1 -> 3 -> 2 -> 0, which is A leading B.
   */
  static const int8_t transition_delta[16] = {
     0,  1, -1,  QUADRATURE_DELTA_INVALID,
    -1,  0,  QUADRATURE_DELTA_INVALID,  1,
     1,  QUADRATURE_DELTA_INVALID,  0, -1,
     QUADRATURE_DELTA_INVALID, -1,  1,  0
  };

  return transition_delta[((previous & QUADRATURE_STATE_MASK) << 2U) |
                          (current & QUADRATURE_STATE_MASK)];
}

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

int32_t QuadratureDecoder_GetCount(const QuadratureDecoder *decoder)
{
  return (decoder == NULL) ? 0 : decoder->count;
}

uint32_t QuadratureDecoder_GetInvalidTransitionCount(
  const QuadratureDecoder *decoder)
{
  return (decoder == NULL) ? 0U : decoder->invalid_transitions;
}

uint8_t QuadratureDecoder_GetState(const QuadratureDecoder *decoder)
{
  return (decoder == NULL) ? 0U : decoder->state;
}
