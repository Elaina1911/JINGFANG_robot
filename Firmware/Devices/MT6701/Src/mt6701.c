#include "mt6701.h"

#include <stddef.h>
#include <string.h>

#define MT6701_CRC_POLYNOMIAL 0x03U
#define MT6701_STATUS_MAGNETIC_FIELD_MASK 0x03U
#define MT6701_STATUS_PUSH_MASK 0x04U
#define MT6701_STATUS_OVERSPEED_MASK 0x08U
#define MT6701_RPM_MILLI_PER_COUNT_MINUTE 60000000LL

static bool Mt6701_ConfigValid(const Mt6701Config *config)
{
  return (config != NULL) && (config->read_frame != NULL);
}

static bool Mt6701_SampleStatusUsable(const Mt6701Sample *sample)
{
  return (sample != NULL) && sample->crc_ok &&
         (sample->magnetic_field == MT6701_MAGNETIC_FIELD_NORMAL) &&
         !sample->overspeed;
}

static int32_t Mt6701_UnwrapDelta(uint16_t current, uint16_t previous)
{
  int32_t delta = (int32_t)current - (int32_t)previous;
  const int32_t half_revolution =
    (int32_t)(MT6701_ANGLE_COUNTS_PER_REVOLUTION / 2UL);

  if (delta > half_revolution)
  {
    delta -= (int32_t)MT6701_ANGLE_COUNTS_PER_REVOLUTION;
  }
  else if (delta < -half_revolution)
  {
    delta += (int32_t)MT6701_ANGLE_COUNTS_PER_REVOLUTION;
  }

  return delta;
}

static int32_t Mt6701_ApplyDirection(const Mt6701 *encoder, int32_t value)
{
  return encoder->config.direction_inverted ? -value : value;
}

uint8_t Mt6701_CalculateCrc6(uint32_t payload)
{
  uint8_t crc = 0U;

  payload &= MT6701_PAYLOAD_MASK;
  for (int32_t bit = (int32_t)MT6701_PAYLOAD_BITS - 1; bit >= 0; --bit)
  {
    uint8_t input_bit = (uint8_t)((payload >> (uint32_t)bit) & 0x01U);
    uint8_t feedback = (uint8_t)(((crc >> (MT6701_CRC_BITS - 1U)) ^
                                  input_bit) & 0x01U);

    crc = (uint8_t)((crc << 1U) & ((1U << MT6701_CRC_BITS) - 1U));
    if (feedback != 0U)
    {
      crc ^= MT6701_CRC_POLYNOMIAL;
    }
  }

  return (uint8_t)(crc & ((1U << MT6701_CRC_BITS) - 1U));
}

bool Mt6701_ParseFrame(uint32_t frame, Mt6701Sample *sample)
{
  uint32_t payload;
  uint8_t status;

  if (sample == NULL)
  {
    return false;
  }

  frame &= MT6701_SSI_FRAME_MASK;
  payload = (frame >> MT6701_CRC_BITS) & MT6701_PAYLOAD_MASK;
  status = (uint8_t)(payload & ((1U << MT6701_STATUS_BITS) - 1U));

  (void)memset(sample, 0, sizeof(*sample));
  sample->raw_angle = (uint16_t)((payload >> MT6701_STATUS_BITS) &
                                 MT6701_ANGLE_MASK);
  sample->angle_milli_degree =
    (uint32_t)(((uint64_t)sample->raw_angle * 360000ULL) /
               MT6701_ANGLE_COUNTS_PER_REVOLUTION);
  sample->magnetic_field =
    (Mt6701MagneticFieldStatus)(status & MT6701_STATUS_MAGNETIC_FIELD_MASK);
  sample->push_active = (status & MT6701_STATUS_PUSH_MASK) != 0U;
  sample->overspeed = (status & MT6701_STATUS_OVERSPEED_MASK) != 0U;
  sample->received_crc = (uint8_t)(frame & ((1U << MT6701_CRC_BITS) - 1U));
  sample->expected_crc = Mt6701_CalculateCrc6(payload);
  sample->crc_ok = sample->received_crc == sample->expected_crc;
  return true;
}

bool Mt6701_Init(Mt6701 *encoder, const Mt6701Config *config)
{
  if ((encoder == NULL) || !Mt6701_ConfigValid(config))
  {
    return false;
  }

  (void)memset(encoder, 0, sizeof(*encoder));
  encoder->config = *config;
  encoder->initialized = true;
  return true;
}

bool Mt6701_ReadSample(Mt6701 *encoder, Mt6701Sample *sample)
{
  uint32_t frame;

  if ((encoder == NULL) || (sample == NULL) || !encoder->initialized)
  {
    return false;
  }
  if (!encoder->config.read_frame(encoder->config.context, &frame))
  {
    return false;
  }

  return Mt6701_ParseFrame(frame, sample);
}

bool Mt6701_Update(Mt6701 *encoder, uint32_t now_ms,
                   Mt6701Snapshot *snapshot)
{
  Mt6701Sample sample;
  Mt6701Snapshot next_snapshot;

  if ((encoder == NULL) || !encoder->initialized)
  {
    return false;
  }

  next_snapshot = encoder->snapshot;
  next_snapshot.sequence++;
  next_snapshot.sample_time_ms = now_ms;
  next_snapshot.valid = false;
  next_snapshot.rpm_milli = 0;

  if (!Mt6701_ReadSample(encoder, &sample))
  {
    next_snapshot.transfer_error_count++;
    encoder->snapshot = next_snapshot;
    if (snapshot != NULL)
    {
      *snapshot = next_snapshot;
    }
    return false;
  }

  next_snapshot.sample = sample;
  if (!sample.crc_ok)
  {
    next_snapshot.crc_error_count++;
    encoder->snapshot = next_snapshot;
    if (snapshot != NULL)
    {
      *snapshot = next_snapshot;
    }
    return true;
  }

  if (!Mt6701_SampleStatusUsable(&sample))
  {
    next_snapshot.status_error_count++;
    encoder->snapshot = next_snapshot;
    if (snapshot != NULL)
    {
      *snapshot = next_snapshot;
    }
    return true;
  }

  if (!encoder->have_last_good_sample)
  {
    next_snapshot.position_count =
      Mt6701_ApplyDirection(encoder, (int32_t)sample.raw_angle);
    next_snapshot.rpm_milli = 0;
    encoder->have_last_good_sample = true;
  }
  else
  {
    uint32_t elapsed_ms = now_ms - encoder->last_good_time_ms;
    int32_t delta = Mt6701_UnwrapDelta(sample.raw_angle,
                                       encoder->last_raw_angle);

    delta = Mt6701_ApplyDirection(encoder, delta);
    next_snapshot.position_count += delta;
    if (elapsed_ms != 0U)
    {
      int64_t rpm_milli =
        ((int64_t)delta * MT6701_RPM_MILLI_PER_COUNT_MINUTE) /
        ((int64_t)MT6701_ANGLE_COUNTS_PER_REVOLUTION *
         (int64_t)elapsed_ms);

      next_snapshot.rpm_milli = (int32_t)rpm_milli;
    }
    else
    {
      next_snapshot.rpm_milli = encoder->snapshot.rpm_milli;
    }
  }

  next_snapshot.valid = true;
  encoder->last_raw_angle = sample.raw_angle;
  encoder->last_good_time_ms = now_ms;
  encoder->snapshot = next_snapshot;
  if (snapshot != NULL)
  {
    *snapshot = next_snapshot;
  }
  return true;
}

bool Mt6701_GetLastSnapshot(const Mt6701 *encoder,
                            Mt6701Snapshot *snapshot)
{
  if ((encoder == NULL) || (snapshot == NULL) || !encoder->initialized)
  {
    return false;
  }

  *snapshot = encoder->snapshot;
  return true;
}
