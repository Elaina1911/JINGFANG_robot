#ifndef ENCODER_BOARD_H
#define ENCODER_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ENCODER_BOARD_SAMPLE_FREQUENCY_HZ 20000U

typedef enum
{
  ENCODER_BOARD_WHEEL_LEFT = 0,
  ENCODER_BOARD_WHEEL_RIGHT,
  ENCODER_BOARD_WHEEL_COUNT
} EncoderBoardWheel;

typedef struct
{
  bool left_direction_inverted;
  bool right_direction_inverted;
} EncoderBoardConfig;

typedef struct
{
  int32_t count[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t edge_count[ENCODER_BOARD_WHEEL_COUNT];
  int8_t last_delta[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t last_edge_time_ms[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t last_edge_period_ms[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t invalid_transition_count[ENCODER_BOARD_WHEEL_COUNT];
  uint8_t phase_state[ENCODER_BOARD_WHEEL_COUNT];
} EncoderBoardSnapshot;

/*
 * Board mapping from the current schematic:
 *   left / DRV1:  A=PC5, B=PC4
 *   right/ DRV2:  A=PA5, B=PA4
 * The pins stay concentrated in encoder_board.c and CubeMX. The quadrature
 * decoder has no HAL dependency, so changing pins does not touch it.
 */
bool EncoderBoard_Init(const EncoderBoardConfig *config);
bool EncoderBoard_GetSnapshot(EncoderBoardSnapshot *snapshot);
void EncoderBoard_SampleFromISR(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_BOARD_H */
