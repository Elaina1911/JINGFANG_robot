#ifndef MT6701_H
#define MT6701_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MT6701_ANGLE_BITS 14U
#define MT6701_ANGLE_COUNTS_PER_REVOLUTION (1UL << MT6701_ANGLE_BITS)
#define MT6701_ANGLE_MASK ((uint16_t)(MT6701_ANGLE_COUNTS_PER_REVOLUTION - 1UL))
#define MT6701_STATUS_BITS 4U
#define MT6701_PAYLOAD_BITS (MT6701_ANGLE_BITS + MT6701_STATUS_BITS)
#define MT6701_CRC_BITS 6U
#define MT6701_SSI_FRAME_BITS (MT6701_PAYLOAD_BITS + MT6701_CRC_BITS)
#define MT6701_SSI_FRAME_MASK ((uint32_t)((1UL << MT6701_SSI_FRAME_BITS) - 1UL))
#define MT6701_PAYLOAD_MASK ((uint32_t)((1UL << MT6701_PAYLOAD_BITS) - 1UL))

typedef enum
{
  MT6701_MAGNETIC_FIELD_NORMAL = 0,
  MT6701_MAGNETIC_FIELD_TOO_STRONG = 1,
  MT6701_MAGNETIC_FIELD_TOO_WEAK = 2,
  MT6701_MAGNETIC_FIELD_RESERVED = 3
} Mt6701MagneticFieldStatus;

typedef struct
{
  uint16_t raw_angle;
  uint32_t angle_milli_degree;
  Mt6701MagneticFieldStatus magnetic_field;
  bool push_active;
  bool overspeed;
  bool crc_ok;
  uint8_t expected_crc;
  uint8_t received_crc;
} Mt6701Sample;

typedef bool (*Mt6701ReadFrameFn)(void *context, uint32_t *frame);

typedef struct
{
  Mt6701ReadFrameFn read_frame;
  void *context;
  bool direction_inverted;
} Mt6701Config;

typedef struct
{
  uint32_t sequence;
  uint32_t sample_time_ms;
  bool valid;
  Mt6701Sample sample;
  int32_t position_count;
  int32_t rpm_milli;
  uint32_t transfer_error_count;
  uint32_t crc_error_count;
  uint32_t status_error_count;
} Mt6701Snapshot;

typedef struct
{
  Mt6701Config config;
  Mt6701Snapshot snapshot;
  uint16_t last_raw_angle;
  uint32_t last_good_time_ms;
  bool initialized;
  bool have_last_good_sample;
} Mt6701;

uint8_t Mt6701_CalculateCrc6(uint32_t payload);
bool Mt6701_ParseFrame(uint32_t frame, Mt6701Sample *sample);
bool Mt6701_Init(Mt6701 *encoder, const Mt6701Config *config);
bool Mt6701_ReadSample(Mt6701 *encoder, Mt6701Sample *sample);
bool Mt6701_Update(Mt6701 *encoder, uint32_t now_ms,
                   Mt6701Snapshot *snapshot);
bool Mt6701_GetLastSnapshot(const Mt6701 *encoder,
                            Mt6701Snapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* MT6701_H */
