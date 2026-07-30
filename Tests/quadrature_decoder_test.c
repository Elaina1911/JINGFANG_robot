#include "quadrature_decoder.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static void Feed(QuadratureDecoder *decoder,
                 const uint8_t *states,
                 size_t state_count)
{
  for (size_t index = 0U; index < state_count; ++index)
  {
    (void)QuadratureDecoder_Update(decoder, states[index]);
  }
}

static void Test_ForwardSequence(void)
{
  static const uint8_t sequence[] = {0U, 1U, 3U, 2U, 0U};
  QuadratureDecoder decoder;

  assert(QuadratureDecoder_Init(&decoder, false));
  Feed(&decoder, sequence, sizeof(sequence) / sizeof(sequence[0]));
  assert(QuadratureDecoder_GetCount(&decoder) == 4);
  assert(QuadratureDecoder_GetInvalidTransitionCount(&decoder) == 0U);
}

static void Test_ReverseSequence(void)
{
  static const uint8_t sequence[] = {0U, 2U, 3U, 1U, 0U};
  QuadratureDecoder decoder;

  assert(QuadratureDecoder_Init(&decoder, false));
  Feed(&decoder, sequence, sizeof(sequence) / sizeof(sequence[0]));
  assert(QuadratureDecoder_GetCount(&decoder) == -4);
  assert(QuadratureDecoder_GetInvalidTransitionCount(&decoder) == 0U);
}

static void Test_NoChangeDoesNotMove(void)
{
  static const uint8_t sequence[] = {1U, 1U, 1U, 1U};
  QuadratureDecoder decoder;

  assert(QuadratureDecoder_Init(&decoder, false));
  Feed(&decoder, sequence, sizeof(sequence) / sizeof(sequence[0]));
  assert(QuadratureDecoder_GetCount(&decoder) == 0);
  assert(QuadratureDecoder_GetState(&decoder) == 1U);
}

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

static void Test_DirectionInversion(void)
{
  static const uint8_t sequence[] = {0U, 1U, 3U, 2U, 0U};
  QuadratureDecoder decoder;

  assert(QuadratureDecoder_Init(&decoder, true));
  Feed(&decoder, sequence, sizeof(sequence) / sizeof(sequence[0]));
  assert(QuadratureDecoder_GetCount(&decoder) == -4);
}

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
