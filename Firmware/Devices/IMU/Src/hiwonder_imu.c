#include "hiwonder_imu.h"

#include <string.h>

static bool HiwonderImu_ReadSpanByte(const HiwonderImuByteSpan spans[2],
                                     size_t span_count, size_t offset,
                                     uint8_t *value)
{
  size_t current = 0U;

  if ((spans == NULL) || (value == NULL))
  {
    return false;
  }

  for (size_t index = 0U; index < span_count; ++index)
  {
    const HiwonderImuByteSpan *span = &spans[index];

    if ((span->data == NULL) || (offset >= (current + span->length)))
    {
      current += span->length;
      continue;
    }

    *value = span->data[offset - current];
    return true;
  }

  return false;
}

static bool HiwonderImu_ReadLe16(const HiwonderImuByteSpan spans[2],
                                 size_t span_count, size_t offset,
                                 int16_t *value)
{
  uint8_t lo;
  uint8_t hi;

  if ((value == NULL) ||
      !HiwonderImu_ReadSpanByte(spans, span_count, offset, &lo) ||
      !HiwonderImu_ReadSpanByte(spans, span_count, offset + 1U, &hi))
  {
    return false;
  }

  *value = (int16_t)((uint16_t)lo | ((uint16_t)hi << 8U));
  return true;
}

static bool HiwonderImu_ReadLe32(const HiwonderImuByteSpan spans[2],
                                 size_t span_count, size_t offset,
                                 int32_t *value)
{
  uint8_t b0;
  uint8_t b1;
  uint8_t b2;
  uint8_t b3;

  if ((value == NULL) ||
      !HiwonderImu_ReadSpanByte(spans, span_count, offset, &b0) ||
      !HiwonderImu_ReadSpanByte(spans, span_count, offset + 1U, &b1) ||
      !HiwonderImu_ReadSpanByte(spans, span_count, offset + 2U, &b2) ||
      !HiwonderImu_ReadSpanByte(spans, span_count, offset + 3U, &b3))
  {
    return false;
  }

  *value = (int32_t)((uint32_t)b0 | ((uint32_t)b1 << 8U) |
                     ((uint32_t)b2 << 16U) | ((uint32_t)b3 << 24U));
  return true;
}

static float HiwonderImu_AccLsbPerG(uint8_t range_code)
{
  switch (range_code & 0x03U)
  {
    case 0U:
      return 16384.0f;
    case 1U:
      return 8192.0f;
    case 2U:
      return 4096.0f;
    default:
      return 2048.0f;
  }
}

static float HiwonderImu_GyroLsbPerDps(uint8_t range_code)
{
  switch (range_code & 0x03U)
  {
    case 0U:
      return 128.0f;
    case 1U:
      return 64.0f;
    case 2U:
      return 32.0f;
    default:
      return 16.0f;
  }
}

static bool HiwonderImu_IsValidReportFrame(uint8_t frame_id, uint8_t length)
{
  switch ((HiwonderImuFrameId)frame_id)
  {
    case HIWONDER_IMU_FRAME_ATTITUDE:
      return length == 6U;

    case HIWONDER_IMU_FRAME_QUATERNION:
      return length == 8U;

    case HIWONDER_IMU_FRAME_ACC_GYRO:
      return length == 14U;

    case HIWONDER_IMU_FRAME_MAG:
      return length == 6U;

    case HIWONDER_IMU_FRAME_BARO:
      return length == 10U;

    default:
      return false;
  }
}

uint8_t HiwonderImu_Checksum(const uint8_t *data, size_t length)
{
  uint16_t sum = 0U;

  if (data == NULL)
  {
    return 0U;
  }

  for (size_t index = 0U; index < length; ++index)
  {
    sum = (uint16_t)(sum + data[index]);
  }

  return (uint8_t)sum;
}

bool HiwonderImu_BuildConfigFrame(uint8_t command_id,
                                  const uint8_t *data,
                                  size_t data_length,
                                  bool read_command,
                                  uint8_t *out,
                                  size_t out_capacity,
                                  size_t *out_length)
{
  size_t frame_length;
  uint8_t frame_id;

  if ((out == NULL) || (out_length == NULL) ||
      (!read_command && (data_length > HIWONDER_IMU_MAX_PAYLOAD_LENGTH)) ||
      (out_capacity < (5U + (read_command ? 0U : data_length))))
  {
    return false;
  }

  frame_id = read_command ? (uint8_t)(command_id | 0x80U) : command_id;
  frame_length = 5U + (read_command ? 0U : data_length);
  out[0] = HIWONDER_IMU_REPORT_HEADER_FIRST;
  out[1] = HIWONDER_IMU_CONFIG_HEADER_SECOND;
  out[2] = frame_id;
  out[3] = read_command ? 0U : (uint8_t)data_length;
  if ((!read_command) && (data_length > 0U))
  {
    if (data == NULL)
    {
      return false;
    }
    (void)memcpy(&out[4], data, data_length);
  }
  out[frame_length - 1U] = HiwonderImu_Checksum(out, frame_length - 1U);
  *out_length = frame_length;
  return true;
}

void HiwonderImuParser_Init(HiwonderImuParser *parser)
{
  if (parser == NULL)
  {
    return;
  }

  (void)memset(parser, 0, sizeof(*parser));
  parser->acc_range_code = 0x01U;
  parser->gyro_range_code = 0x02U;
  parser->max_payload_length = HIWONDER_IMU_MAX_PAYLOAD_LENGTH;
}

void HiwonderImuParser_SetRangeCodes(HiwonderImuParser *parser,
                                     uint8_t acc_range_code,
                                     uint8_t gyro_range_code)
{
  if (parser == NULL)
  {
    return;
  }

  parser->acc_range_code = (uint8_t)(acc_range_code & 0x03U);
  parser->gyro_range_code = (uint8_t)(gyro_range_code & 0x03U);
}

HiwonderImuParserStats HiwonderImuParser_GetStats(
    const HiwonderImuParser *parser)
{
  HiwonderImuParserStats stats = {0};

  if (parser != NULL)
  {
    stats = parser->stats;
  }

  return stats;
}

bool HiwonderImu_DecodeReportFrame(const HiwonderImuParser *parser,
                                   const HiwonderImuFrameView *frame,
                                   HiwonderImuSnapshot *snapshot)
{
  int16_t raw16;
  int32_t raw32;
  float acc_lsb;
  float gyro_lsb;

  if ((parser == NULL) || (frame == NULL) || (snapshot == NULL) ||
      (frame->frame_type != HIWONDER_IMU_FRAME_TYPE_REPORT))
  {
    return false;
  }

  switch ((HiwonderImuFrameId)frame->frame_id)
  {
    case HIWONDER_IMU_FRAME_ATTITUDE:
      if (frame->payload_length != 6U)
      {
        return false;
      }
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 0U,
                                &raw16))
      {
        return false;
      }
      snapshot->roll_deg = (float)raw16 * 180.0f / 32768.0f;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 2U,
                                &raw16))
      {
        return false;
      }
      snapshot->pitch_deg = (float)raw16 * 180.0f / 32768.0f;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 4U,
                                &raw16))
      {
        return false;
      }
      snapshot->yaw_deg = (float)raw16 * 180.0f / 32768.0f;
      snapshot->frame_mask |= HIWONDER_IMU_FRAME_MASK_ATTITUDE;
      return true;

    case HIWONDER_IMU_FRAME_QUATERNION:
      if (frame->payload_length != 8U)
      {
        return false;
      }
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 0U,
                                &raw16))
      {
        return false;
      }
      snapshot->q0 = (float)raw16 / 32768.0f;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 2U,
                                &raw16))
      {
        return false;
      }
      snapshot->q1 = (float)raw16 / 32768.0f;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 4U,
                                &raw16))
      {
        return false;
      }
      snapshot->q2 = (float)raw16 / 32768.0f;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 6U,
                                &raw16))
      {
        return false;
      }
      snapshot->q3 = (float)raw16 / 32768.0f;
      snapshot->frame_mask |= HIWONDER_IMU_FRAME_MASK_QUATERNION;
      return true;

    case HIWONDER_IMU_FRAME_ACC_GYRO:
      if (frame->payload_length != 14U)
      {
        return false;
      }
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 0U,
                                &raw16))
      {
        return false;
      }
      acc_lsb = HiwonderImu_AccLsbPerG(parser->acc_range_code);
      snapshot->ax_g = (float)raw16 / acc_lsb;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 2U,
                                &raw16))
      {
        return false;
      }
      snapshot->ay_g = (float)raw16 / acc_lsb;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 4U,
                                &raw16))
      {
        return false;
      }
      snapshot->az_g = (float)raw16 / acc_lsb;
      gyro_lsb = HiwonderImu_GyroLsbPerDps(parser->gyro_range_code);
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 6U,
                                &raw16))
      {
        return false;
      }
      snapshot->gx_dps = (float)raw16 / gyro_lsb;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 8U,
                                &raw16))
      {
        return false;
      }
      snapshot->gy_dps = (float)raw16 / gyro_lsb;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 10U,
                                &raw16))
      {
        return false;
      }
      snapshot->gz_dps = (float)raw16 / gyro_lsb;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 12U,
                                &raw16))
      {
        return false;
      }
      snapshot->gyro_temperature_c = (float)raw16 / 256.0f;
      snapshot->frame_mask |= HIWONDER_IMU_FRAME_MASK_ACC_GYRO;
      return true;

    case HIWONDER_IMU_FRAME_MAG:
      if (frame->payload_length != 6U)
      {
        return false;
      }
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 0U,
                                &raw16))
      {
        return false;
      }
      snapshot->mx_raw = raw16;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 2U,
                                &raw16))
      {
        return false;
      }
      snapshot->my_raw = raw16;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 4U,
                                &raw16))
      {
        return false;
      }
      snapshot->mz_raw = raw16;
      snapshot->frame_mask |= HIWONDER_IMU_FRAME_MASK_MAG;
      return true;

    case HIWONDER_IMU_FRAME_BARO:
      if (frame->payload_length != 10U)
      {
        return false;
      }
      if (!HiwonderImu_ReadLe32(frame->payload, frame->payload_span_count, 0U,
                                &raw32))
      {
        return false;
      }
      snapshot->pressure_pa = raw32;
      snapshot->pressure_hpa = (float)raw32 / 100.0f;
      if (!HiwonderImu_ReadLe32(frame->payload, frame->payload_span_count, 4U,
                                &raw32))
      {
        return false;
      }
      snapshot->altitude_cm = raw32;
      snapshot->altitude_m = (float)raw32 / 100.0f;
      if (!HiwonderImu_ReadLe16(frame->payload, frame->payload_span_count, 8U,
                                &raw16))
      {
        return false;
      }
      snapshot->baro_temperature_c = (float)raw16 / 100.0f;
      snapshot->frame_mask |= HIWONDER_IMU_FRAME_MASK_BARO;
      return true;

    default:
      return false;
  }
}

bool HiwonderImu_EncodeBaudRate(uint32_t baudrate, uint8_t *code)
{
  if (code == NULL)
  {
    return false;
  }

  switch (baudrate)
  {
    case 921600U:
      *code = 0x00U;
      return true;
    case 460800U:
      *code = 0x01U;
      return true;
    case 256000U:
      *code = 0x02U;
      return true;
    case 230400U:
      *code = 0x03U;
      return true;
    case 115200U:
      *code = 0x04U;
      return true;
    case 57600U:
      *code = 0x05U;
      return true;
    case 38400U:
      *code = 0x06U;
      return true;
    case 19200U:
      *code = 0x07U;
      return true;
    case 9600U:
      *code = 0x08U;
      return true;
    case 4800U:
      *code = 0x09U;
      return true;
    case 2400U:
      *code = 0x0AU;
      return true;
    default:
      return false;
  }
}

bool HiwonderImu_DecodeBaudRate(uint8_t code, uint32_t *baudrate)
{
  if (baudrate == NULL)
  {
    return false;
  }

  switch (code)
  {
    case 0x00U:
      *baudrate = 921600U;
      return true;
    case 0x01U:
      *baudrate = 460800U;
      return true;
    case 0x02U:
      *baudrate = 256000U;
      return true;
    case 0x03U:
      *baudrate = 230400U;
      return true;
    case 0x04U:
      *baudrate = 115200U;
      return true;
    case 0x05U:
      *baudrate = 57600U;
      return true;
    case 0x06U:
      *baudrate = 38400U;
      return true;
    case 0x07U:
      *baudrate = 19200U;
      return true;
    case 0x08U:
      *baudrate = 9600U;
      return true;
    case 0x09U:
      *baudrate = 4800U;
      return true;
    case 0x0AU:
      *baudrate = 2400U;
      return true;
    default:
      *baudrate = 0U;
      return false;
  }
}

bool HiwonderImu_EncodeReturnRate(uint32_t hertz, uint8_t *code)
{
  if (code == NULL)
  {
    return false;
  }

  switch (hertz)
  {
    case 250U:
      *code = 0x00U;
      return true;
    case 200U:
      *code = 0x01U;
      return true;
    case 125U:
      *code = 0x02U;
      return true;
    case 100U:
      *code = 0x03U;
      return true;
    case 50U:
      *code = 0x04U;
      return true;
    case 20U:
      *code = 0x05U;
      return true;
    case 10U:
      *code = 0x06U;
      return true;
    case 5U:
      *code = 0x07U;
      return true;
    case 2U:
      *code = 0x08U;
      return true;
    case 1U:
      *code = 0x09U;
      return true;
    default:
      return false;
  }
}

bool HiwonderImu_DecodeReturnRate(uint8_t code, uint32_t *hertz)
{
  if (hertz == NULL)
  {
    return false;
  }

  switch (code)
  {
    case 0x00U:
      *hertz = 250U;
      return true;
    case 0x01U:
      *hertz = 200U;
      return true;
    case 0x02U:
      *hertz = 125U;
      return true;
    case 0x03U:
      *hertz = 100U;
      return true;
    case 0x04U:
      *hertz = 50U;
      return true;
    case 0x05U:
      *hertz = 20U;
      return true;
    case 0x06U:
      *hertz = 10U;
      return true;
    case 0x07U:
      *hertz = 5U;
      return true;
    case 0x08U:
      *hertz = 2U;
      return true;
    case 0x09U:
      *hertz = 1U;
      return true;
    default:
      *hertz = 0U;
      return false;
  }
}

size_t HiwonderImuParser_Process(HiwonderImuParser *parser,
                                 HiwonderImuByteSource *source,
                                 HiwonderImuFrameCallback callback,
                                 void *context)
{
  size_t accepted = 0U;

  if ((parser == NULL) || (source == NULL) || (source->available == NULL) ||
      (source->peek == NULL) || (source->get_spans == NULL) ||
      (source->consume == NULL))
  {
    return 0U;
  }

  while (source->available(source->context) >= 2U)
  {
    uint8_t first;
    uint8_t second;

    if (!source->peek(source->context, 0U, &first) ||
        !source->peek(source->context, 1U, &second))
    {
      break;
    }

    if (first != HIWONDER_IMU_REPORT_HEADER_FIRST)
    {
      parser->stats.discarded_bytes++;
      (void)source->consume(source->context, 1U);
      continue;
    }

    if ((second != HIWONDER_IMU_REPORT_HEADER_SECOND) &&
        (second != HIWONDER_IMU_CONFIG_HEADER_SECOND))
    {
      parser->stats.discarded_bytes++;
      (void)source->consume(source->context, 1U);
      continue;
    }

    if (source->available(source->context) < 4U)
    {
      break;
    }

    uint8_t frame_id;
    uint8_t payload_length;
    size_t frame_length;
    HiwonderImuByteSpan checksum_spans[2];
    size_t checksum_span_count = 0U;
    uint8_t checksum = 0U;
    uint8_t received_checksum;
    HiwonderImuFrameView frame = {
        .frame_type =
            (second == HIWONDER_IMU_REPORT_HEADER_SECOND)
                ? HIWONDER_IMU_FRAME_TYPE_REPORT
                : HIWONDER_IMU_FRAME_TYPE_CONFIG,
        .frame_id = 0U,
        .payload_length = 0U,
        .payload = {{0}},
        .payload_span_count = 0U};

    if (!source->peek(source->context, 2U, &frame_id) ||
        !source->peek(source->context, 3U, &payload_length))
    {
      break;
    }

    if (payload_length > parser->max_payload_length)
    {
      parser->stats.oversize_frames++;
      parser->stats.discarded_bytes++;
      (void)source->consume(source->context, 1U);
      continue;
    }

    frame_length = 5U + (size_t)payload_length;
    if (source->available(source->context) < frame_length)
    {
      break;
    }

    if (!source->get_spans(source->context, 0U, frame_length - 1U,
                           checksum_spans, &checksum_span_count) ||
        !source->peek(source->context, frame_length - 1U, &received_checksum))
    {
      break;
    }

    for (size_t index = 0U; index < checksum_span_count; ++index)
    {
      const HiwonderImuByteSpan *span = &checksum_spans[index];

      for (size_t byte_index = 0U; byte_index < span->length; ++byte_index)
      {
        checksum = (uint8_t)(checksum + span->data[byte_index]);
      }
    }

    if (checksum != received_checksum)
    {
      parser->stats.checksum_errors++;
      parser->stats.discarded_bytes++;
      (void)source->consume(source->context, 1U);
      continue;
    }

    frame.frame_id = frame_id;
    frame.payload_length = payload_length;
    if (payload_length > 0U)
    {
      if (!source->get_spans(source->context, 4U, payload_length, frame.payload,
                             &frame.payload_span_count))
      {
        break;
      }
    }

    if (frame.frame_type == HIWONDER_IMU_FRAME_TYPE_REPORT)
    {
      if (!HiwonderImu_IsValidReportFrame(frame_id, payload_length))
      {
        parser->stats.length_errors++;
        parser->stats.discarded_bytes += (uint32_t)frame_length;
        (void)source->consume(source->context, frame_length);
        continue;
      }
      parser->stats.report_frames++;
    }
    else
    {
      parser->stats.config_frames++;
    }

    parser->stats.valid_frames++;
    if (callback != NULL)
    {
      callback(&frame, context);
    }
    accepted++;
    (void)source->consume(source->context, frame_length);
  }

  return accepted;
}
