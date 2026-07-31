/**
 * @file encoder.h
 * @brief AB 霍尔编码器统一轮速反馈服务。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#include "encoder_board.h"
#include "wheel_feedback.h"

typedef struct
{
  /** 每机械圈四倍频计数，13 极对通常配置为 52。 */
  uint16_t counts_per_revolution;
  uint32_t stop_timeout_ms;
  uint8_t window_min_counts;
  bool left_direction_inverted;
  bool right_direction_inverted;
} EncoderConfig;

typedef struct
{
  /** 发布序号与本地采样时间。 */
  uint32_t sequence;
  uint32_t published_time_ms;
  int32_t count[ENCODER_BOARD_WHEEL_COUNT];
  int32_t rpm_milli[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t edge_count[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t last_edge_time_ms[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t last_edge_period_ms[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t invalid_transition_count[ENCODER_BOARD_WHEEL_COUNT];
  uint8_t phase_state[ENCODER_BOARD_WHEEL_COUNT];
} EncoderSnapshot;

/** @brief 启动两路 AB 解码和测速服务。 */
bool Encoder_Start(const EncoderConfig *config);
/** @brief 更新两路轮速估计并发布快照。 */
void Encoder_Update(uint32_t now_ms);
/** @brief 读取 AB 编码器诊断快照。 */
bool Encoder_GetSnapshot(EncoderSnapshot *snapshot);
/** @brief 输出底盘统一轮速反馈（source=AB_HALL）。 */
bool Encoder_GetWheelSpeedFeedback(WheelSpeedFeedbackSnapshot *feedback);

#endif /* ENCODER_H */
