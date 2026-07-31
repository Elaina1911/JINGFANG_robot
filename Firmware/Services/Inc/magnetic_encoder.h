/**
 * @file magnetic_encoder.h
 * @brief 双 MT6701 磁编码器统一轮速反馈服务。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef MAGNETIC_ENCODER_H
#define MAGNETIC_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#include "mt6701_board.h"
#include "wheel_feedback.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /** 两路机械方向反相配置。 */
  bool left_direction_inverted;
  bool right_direction_inverted;
} MagneticEncoderConfig;

typedef struct
{
  /** 快照序号和发布时间。 */
  uint32_t sequence;
  uint32_t published_time_ms;
  uint32_t valid_mask;
  Mt6701Snapshot wheel[MT6701_BOARD_WHEEL_COUNT];
} MagneticEncoderSnapshot;

/** @brief 启动 SPI4 左轮和 SPI1 右轮 MT6701 服务。 */
bool MagneticEncoder_Start(const MagneticEncoderConfig *config);
/** @brief 更新两路 MT6701 解圈/测速快照。 */
void MagneticEncoder_Update(uint32_t now_ms);
/** @brief 读取最近一次磁编码器快照。 */
bool MagneticEncoder_GetSnapshot(MagneticEncoderSnapshot *snapshot);
/** @brief 输出底盘统一轮速反馈（source=MAGNETIC）。 */
bool MagneticEncoder_GetWheelSpeedFeedback(
  WheelSpeedFeedbackSnapshot *feedback);

#ifdef __cplusplus
}
#endif

#endif /* MAGNETIC_ENCODER_H */
