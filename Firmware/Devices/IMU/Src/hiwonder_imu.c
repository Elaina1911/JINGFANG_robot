/**
 * @file hiwonder_imu.c
 * @brief Hiwonder 十轴 UART IMU 协议的无 HAL 解析与配置帧编码实现。
 *
 * 上报帧为 `55 55 ID LEN DATA SUM`，配置帧为 `55 AF ID LEN DATA SUM`；SUM
 * 是从两个帧头开始到 DATA 末尾的 8 位累加和。解析器只引用环形缓冲区 span，
 * 支持 55 55/55 AF 混流、半包、粘包、错头和错误校验恢复。
 */
#include "hiwonder_imu.h"

#include <string.h>

/** @brief 从最多两个 span 的逻辑连续空间读取一个字节，不复制整帧。 */
static bool HiwonderImu_ReadSpanByte(const HiwonderImuByteSpan spans[2],
                                     size_t span_count, size_t offset,
                                     uint8_t *value)
{
  size_t current = 0U;

  if ((spans == NULL) || (span_count > 2U) || (value == NULL))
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

/** @brief 从 IMU payload 读取小端有符号 16 位原始量。 */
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

/** @brief 从 IMU payload 读取小端有符号 32 位原始量。 */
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

/** @brief 将加速度量程码转换为每 g 的 LSB 数（±2/4/8/16 g）。 */
static float HiwonderImu_AccLsbPerG(uint8_t range_code)
{
  static const float lsb_per_g[4] = {
    16384.0f, 8192.0f, 4096.0f, 2048.0f
  };

  return lsb_per_g[range_code & 0x03U];
}

/** @brief 将陀螺量程码转换为每 dps 的 LSB 数（±250/500/1000/2000）。 */
static float HiwonderImu_GyroLsbPerDps(uint8_t range_code)
{
  static const float lsb_per_dps[4] = {
    128.0f, 64.0f, 32.0f, 16.0f
  };

  return lsb_per_dps[range_code & 0x03U];
}

typedef struct
{
  /** 该报告 ID 要求的 DATA 长度，单位 byte。 */
  uint8_t payload_length;
  /** 该报告更新到快照中的字段位图。 */
  uint32_t frame_mask;
} HiwonderImuReportDescriptor;

/**
 * @brief 按报告 ID 直接索引的 IMU 元数据表。
 *
 * ID 0 保留为空项，合法报告 ID 为 1..5。表项同时提供长度和快照掩码，
 * 解析阶段可以 O(1) 完成合法性判断，具体物理量字段仍由后续 switch 解码。
 */
static const HiwonderImuReportDescriptor hiwonder_imu_report_descriptors[6] = {
  [0U] = {0U, 0U},
  [HIWONDER_IMU_FRAME_ATTITUDE] = {
    6U, HIWONDER_IMU_FRAME_MASK_ATTITUDE
  },
  [HIWONDER_IMU_FRAME_QUATERNION] = {
    8U, HIWONDER_IMU_FRAME_MASK_QUATERNION
  },
  [HIWONDER_IMU_FRAME_ACC_GYRO] = {
    14U, HIWONDER_IMU_FRAME_MASK_ACC_GYRO
  },
  [HIWONDER_IMU_FRAME_MAG] = {
    6U, HIWONDER_IMU_FRAME_MASK_MAG
  },
  [HIWONDER_IMU_FRAME_BARO] = {
    10U, HIWONDER_IMU_FRAME_MASK_BARO
  }
};

/** @brief 通过报告 ID 查找 IMU 元数据，未知 ID 返回 NULL。 */
static const HiwonderImuReportDescriptor *
HiwonderImu_FindReportDescriptor(uint8_t frame_id)
{
  if (frame_id >= (uint8_t)(sizeof(hiwonder_imu_report_descriptors) /
                            sizeof(hiwonder_imu_report_descriptors[0])))
  {
    return NULL;
  }

  if (hiwonder_imu_report_descriptors[frame_id].payload_length == 0U)
  {
    return NULL;
  }

  return &hiwonder_imu_report_descriptors[frame_id];
}

/** @brief 校验五类主动上报帧 ID 与固定 payload 长度是否匹配。 */
static bool HiwonderImu_IsValidReportFrame(uint8_t frame_id, uint8_t length)
{
  const HiwonderImuReportDescriptor *descriptor =
    HiwonderImu_FindReportDescriptor(frame_id);

  return (descriptor != NULL) && (descriptor->payload_length == length);
}

/** @brief 计算 Hiwonder 帧头至 DATA 末尾的 8 位累加和。 */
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

/**
 * @brief 编码配置读/写帧。
 *
 * 读命令将 command_id 置 bit7 且 LEN=0；写命令 LEN 为 data_length。输出末尾
 * 追加从两个帧头开始计算的低 8 位累加和，供配置帧校验使用。
 */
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

/** @brief 清零解析统计并设置默认量程和最大 payload=32。 */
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

/** @brief 更新后续 Acc/Gyro 原始量换算所使用的 2 位量程码。 */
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

/** @brief 返回半包、超长、校验失败和有效帧统计快照。 */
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

/**
 * @brief 将一个已校验的报告帧解码到物理量快照。
 *
 * 姿态角按 raw*180/32768；四元数按 raw/32768；加速度按量程换算为 g；
 * 角速度换算为 dps；气压为 Pa、海拔为 cm、温度为摄氏度。frame_mask 允许
 * 服务层把五种不同频率的报告帧合并到同一个 latest snapshot。
 */
bool HiwonderImu_DecodeReportFrame(const HiwonderImuParser *parser,
                                   const HiwonderImuFrameView *frame,
                                   HiwonderImuSnapshot *snapshot)
{
  int16_t raw16;
  int32_t raw32;
  float acc_lsb;
  float gyro_lsb;
  const HiwonderImuReportDescriptor *descriptor;

  if ((parser == NULL) || (frame == NULL) || (snapshot == NULL) ||
      (frame->frame_type != HIWONDER_IMU_FRAME_TYPE_REPORT))
  {
    return false;
  }

  descriptor = HiwonderImu_FindReportDescriptor(frame->frame_id);
  if ((descriptor == NULL) ||
      (frame->payload_length != descriptor->payload_length))
  {
    return false;
  }

  switch ((HiwonderImuFrameId)frame->frame_id)
  {
    case HIWONDER_IMU_FRAME_ATTITUDE:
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
      snapshot->frame_mask |= descriptor->frame_mask;
      return true;

    case HIWONDER_IMU_FRAME_QUATERNION:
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
      snapshot->frame_mask |= descriptor->frame_mask;
      return true;

    case HIWONDER_IMU_FRAME_ACC_GYRO:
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
      snapshot->frame_mask |= descriptor->frame_mask;
      return true;

    case HIWONDER_IMU_FRAME_MAG:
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
      snapshot->frame_mask |= descriptor->frame_mask;
      return true;

    case HIWONDER_IMU_FRAME_BARO:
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
      snapshot->frame_mask |= descriptor->frame_mask;
      return true;

    default:
      return false;
  }
}

/** @brief 将 921600/115200 等支持的波特率映射为模块配置码。 */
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

/** @brief 将模块返回的 BAUD 配置码解码为整数波特率。 */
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

/** @brief 将主动上报频率（最高 250 Hz）映射为配置码。 */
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

/** @brief 将主动上报频率配置码解码为整数 Hz。 */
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

/**
 * @brief 从 IMU DMA 环形源解析并同步消费完整帧。
 *
 * 遇到错头或 checksum 错误只消费一个字节重新找帧头；长度超过 32 也不按
 * 声明长度跳过，避免恶意长度吞掉后续数据。合法报告帧要求 ID/LEN 固定匹配，
 * 配置帧则允许任意不超限 payload。payload span 仅在 callback 返回前有效。
 * @return 本次回调的合法帧数，不包括被丢弃的错误帧。
 */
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

    /* 错头逐字节滑动，保留可能作为下一个帧头的第二个 0x55。 */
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

    /* 超长 LEN 不可信，只丢一个字节而不是跳过未知长度。 */
    if (payload_length > parser->max_payload_length)
    {
      parser->stats.oversize_frames++;
      parser->stats.discarded_bytes++;
      (void)source->consume(source->context, 1U);
      continue;
    }

    frame_length = 5U + (size_t)payload_length;
    /* 头和 LEN 已知但数据不足，保留半包等待下一次输入。 */
    if (source->available(source->context) < frame_length)
    {
      break;
    }

    if (!source->get_spans(source->context, 0U, frame_length - 1U,
                           checksum_spans, &checksum_span_count) ||
        ((checksum_span_count != 1U) && (checksum_span_count != 2U)) ||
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
      /* 校验错误只滑动一个字节，兼容粘包中紧随其后的合法帧。 */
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
      if ((frame.payload_span_count != 1U) &&
          (frame.payload_span_count != 2U))
      {
        parser->stats.discarded_bytes++;
        (void)source->consume(source->context, 1U);
        continue;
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
