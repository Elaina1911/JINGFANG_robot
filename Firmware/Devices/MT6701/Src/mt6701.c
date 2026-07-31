/**
 * @file mt6701.c
 * @brief MT6701 三线 SSI 24 位帧解析、校验、解圈和测速实现。
 *
 * 帧从高到低为 angle[13:0]、status[3:0]、crc[5:0]。本文件不绑定 SPI 句柄
 * 和片选引脚，两个轮子的 SPI 读取均通过 Mt6701ReadFrameFn 注入。
 */
#include "mt6701.h"

#include <stddef.h>
#include <string.h>

#define MT6701_CRC_POLYNOMIAL 0x03U
#define MT6701_STATUS_MAGNETIC_FIELD_MASK 0x03U
#define MT6701_STATUS_PUSH_MASK 0x04U
#define MT6701_STATUS_OVERSPEED_MASK 0x08U
#define MT6701_RPM_MILLI_PER_COUNT_MINUTE 60000000LL

/** @brief 检查板级 24 位读取回调是否已绑定。 */
static bool Mt6701_ConfigValid(const Mt6701Config *config)
{
  return (config != NULL) && (config->read_frame != NULL);
}

/** @brief 判断 CRC、磁场强度和超速状态是否允许该采样参与里程计。 */
static bool Mt6701_SampleStatusUsable(const Mt6701Sample *sample)
{
  return (sample != NULL) && sample->crc_ok &&
         (sample->magnetic_field == MT6701_MAGNETIC_FIELD_NORMAL) &&
         !sample->overspeed;
}

/**
 * @brief 将 14 位角度差归一化到 [-8192, 8192]，消除跨零跳变。
 * @note 假设两次有效采样间转动不超过半圈；overspeed 状态用于拒绝不可靠采样。
 */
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

/** @brief 按左右轮机械安装配置反相角度增量。 */
static int32_t Mt6701_ApplyDirection(const Mt6701 *encoder, int32_t value)
{
  return encoder->config.direction_inverted ? -value : value;
}

/**
 * @brief 计算 MT6701 18 位 angle+status payload 的 CRC6。
 *
 * 按最高位到最低位输入，初值为 0，多项式低位表示为 0x03，最终仅保留 6 位。
 */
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

/**
 * @brief 拆解 24 位 SSI 帧并计算角度、状态和 CRC 结果。
 * @return 参数有效时返回 true；CRC 是否正确由 sample->crc_ok 单独报告。
 */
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

/** @brief 绑定板级读取回调、方向配置并清零历史快照。 */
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

/** @brief 通过注入的 SPI/SSI 回调读取一帧并完成纯协议解析。 */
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

/**
 * @brief 更新连续位置和 milli-rpm 快照。
 *
 * SPI 传输失败返回 false 并累计 transfer_error；CRC 或磁场/超速异常返回 true，
 * 但 snapshot.valid=false 且不推进最后有效角度。首个有效采样仅建立位置基准；
 * 后续采样经跨零解圈后累计 position_count，并按有效采样时间差计算 milli-rpm。
 */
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

/** @brief 复制最近一次快照，包括无效采样的错误计数和状态。 */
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
