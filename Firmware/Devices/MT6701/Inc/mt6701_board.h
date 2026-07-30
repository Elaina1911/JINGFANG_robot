#ifndef MT6701_BOARD_H
#define MT6701_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "mt6701.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  MT6701_BOARD_WHEEL_LEFT = 0,
  MT6701_BOARD_WHEEL_RIGHT,
  MT6701_BOARD_WHEEL_COUNT
} Mt6701BoardWheel;

typedef struct
{
  bool left_direction_inverted;
  bool right_direction_inverted;
} Mt6701BoardConfig;

typedef struct
{
  uint32_t sample_time_ms;
  uint32_t valid_mask;
  Mt6701Snapshot wheel[MT6701_BOARD_WHEEL_COUNT];
} Mt6701BoardSnapshot;

/*
 * Current schematic binding:
 *   left  MT6701: SPI4, SCK=PE2, DO/MISO=PE5, CSN=PF5
 *   right MT6701: SPI1, SCK=PB3, DO/MISO=PG9, CSN=PE4
 * MOSI pins PE6/PD7 are configured because STM32 HAL clocks the SSI frame
 * through full-duplex SPI; MT6701 has no data input and can leave MOSI NC.
 */
bool Mt6701Board_Init(const Mt6701BoardConfig *config);
bool Mt6701Board_Update(uint32_t now_ms, Mt6701BoardSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* MT6701_BOARD_H */
