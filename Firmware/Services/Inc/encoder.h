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
  /** 每车轮机械圈四倍频计数；电机轴霍尔需包含减速比。 */
  uint16_t counts_per_revolution;
  /** 无新边沿后输出零速的超时，单位 ms。 */
  uint32_t stop_timeout_ms;
  /** 窗口测速至少需要的计数差。 */
  uint8_t window_min_counts;
  /** 左轮计数方向是否相对逻辑正方向取反。 */
  bool left_direction_inverted;
  /** 右轮计数方向是否相对逻辑正方向取反。 */
  bool right_direction_inverted;
} EncoderConfig;

typedef struct
{
  /** 发布序号与本地采样时间。 */
  uint32_t sequence;
  /** 完整快照发布的本地时间，单位 ms。 */
  uint32_t published_time_ms;
  /** 左右轮四倍频累计位置，单位 count。 */
  int32_t count[ENCODER_BOARD_WHEEL_COUNT];
  /** 左右轮带方向机械转速，单位 milli-rpm。 */
  int32_t rpm_milli[ENCODER_BOARD_WHEEL_COUNT];
  /** 最近窗口内边沿数，用于诊断测速质量。 */
  uint32_t edge_count[ENCODER_BOARD_WHEEL_COUNT];
  /** 最近边沿本地时间，单位 ms。 */
  uint32_t last_edge_time_ms[ENCODER_BOARD_WHEEL_COUNT];
  /** 最近两边沿周期，单位 ms；没有足够样本时为 0。 */
  uint32_t last_edge_period_ms[ENCODER_BOARD_WHEEL_COUNT];
  /** 非法相位跳变累计次数。 */
  uint32_t invalid_transition_count[ENCODER_BOARD_WHEEL_COUNT];
  /** 最近 AB 相位状态，低两位有效。 */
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
