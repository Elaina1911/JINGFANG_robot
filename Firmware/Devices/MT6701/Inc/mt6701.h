/**
 * @file mt6701.h
 * @brief 与 SPI 引脚解耦的 MT6701 三线 SSI 编码器接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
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
  /** 0..16383 的 14 位绝对角度。 */
  uint16_t raw_angle;
  /** 角度换算值，单位 0.001 度。 */
  uint32_t angle_milli_degree;
  /** 磁场强度状态；过强/过弱时位置只能作诊断参考。 */
  Mt6701MagneticFieldStatus magnetic_field;
  /** 推挽/磁铁状态位，原样保留。 */
  bool push_active;
  /** 编码器内部超速状态位。 */
  bool overspeed;
  /** 本帧 CRC6 校验是否通过。 */
  bool crc_ok;
  /** 按 payload 计算出的 CRC6。 */
  uint8_t expected_crc;
  /** SSI 帧携带的 CRC6。 */
  uint8_t received_crc;
} Mt6701Sample;

typedef bool (*Mt6701ReadFrameFn)(void *context, uint32_t *frame);

typedef struct
{
  /** 板级层读取完整 24 位 SSI 帧的回调。 */
  Mt6701ReadFrameFn read_frame;
  /** 传给 read_frame 的板级上下文，例如 SPI 句柄和 CS 引脚。 */
  void *context;
  /** 是否将角度增量方向取反。 */
  bool direction_inverted;
} Mt6701Config;

typedef struct
{
  /** 当前快照序号，每次有效 Update 递增。 */
  uint32_t sequence;
  /** 本次读取时间，单位 ms。 */
  uint32_t sample_time_ms;
  /** 本次采样是否满足 CRC、状态和传输检查。 */
  bool valid;
  /** 最近一次解析出的原始 SSI 字段。 */
  Mt6701Sample sample;
  /** 跨零解圈后的连续 14 位计数累计量。 */
  int32_t position_count;
  /** 由相邻有效采样计算的 milli-rpm。 */
  int32_t rpm_milli;
  /** SPI 传输失败累计次数。 */
  uint32_t transfer_error_count;
  /** CRC 校验失败累计次数。 */
  uint32_t crc_error_count;
  /** 磁场/超速等状态异常累计次数。 */
  uint32_t status_error_count;
} Mt6701Snapshot;

typedef struct
{
  /** 板级读取回调、方向反相等固定配置。 */
  Mt6701Config config;
  /** 对外发布的最新解码快照。 */
  Mt6701Snapshot snapshot;
  /** 上一次有效绝对角度，用于跨零判断。 */
  uint16_t last_raw_angle;
  /** 上一次有效角度采样时间，单位 ms。 */
  uint32_t last_good_time_ms;
  /** 初始化成功后才允许 Update/GetLastSnapshot。 */
  bool initialized;
  /** 是否已经建立上一帧有效角度基准。 */
  bool have_last_good_sample;
} Mt6701;

/** @brief 对 18 位 angle+status payload 计算 CRC6。 */
uint8_t Mt6701_CalculateCrc6(uint32_t payload);
/** @brief 解析 24 位 SSI 帧；CRC 结果写入 sample。 */
bool Mt6701_ParseFrame(uint32_t frame, Mt6701Sample *sample);
/** @brief 绑定板级读取回调和方向配置。 */
bool Mt6701_Init(Mt6701 *encoder, const Mt6701Config *config);
/** @brief 读取并解析一次原始采样。 */
bool Mt6701_ReadSample(Mt6701 *encoder, Mt6701Sample *sample);
/** @brief 更新解圈位置、速度和错误统计快照。 */
bool Mt6701_Update(Mt6701 *encoder, uint32_t now_ms,
                   Mt6701Snapshot *snapshot);
/** @brief 读取最近一次快照。 */
bool Mt6701_GetLastSnapshot(const Mt6701 *encoder,
                            Mt6701Snapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* MT6701_H */
