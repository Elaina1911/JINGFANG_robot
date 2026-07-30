#ifndef QUADRATURE_DECODER_H
#define QUADRATURE_DECODER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  int32_t count;
  uint32_t invalid_transitions;
  uint8_t state;
  bool has_state;
  bool direction_inverted;
} QuadratureDecoder;

bool QuadratureDecoder_Init(QuadratureDecoder *decoder,
                            bool direction_inverted);
void QuadratureDecoder_Reset(QuadratureDecoder *decoder);
int8_t QuadratureDecoder_Update(QuadratureDecoder *decoder,
                                uint8_t phase_state);
int32_t QuadratureDecoder_GetCount(const QuadratureDecoder *decoder);
uint32_t QuadratureDecoder_GetInvalidTransitionCount(
  const QuadratureDecoder *decoder);
uint8_t QuadratureDecoder_GetState(const QuadratureDecoder *decoder);

#ifdef __cplusplus
}
#endif

#endif /* QUADRATURE_DECODER_H */
