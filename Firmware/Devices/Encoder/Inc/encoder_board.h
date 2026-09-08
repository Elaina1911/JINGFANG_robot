/**
 * @file encoder_board.h
 * @brief 两路 AB 霍尔定时器编码器计数、边沿统计和板级接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef ENCODER_BOARD_H
#define ENCODER_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 两路 AB 编码器对应的轮子索引。 */
typedef enum
{
  ENCODER_BOARD_WHEEL_LEFT = 0,
  ENCODER_BOARD_WHEEL_RIGHT,
  ENCODER_BOARD_WHEEL_COUNT
} EncoderBoardWheel;

/** @brief 编码器板级方向反相配置，便于更换接线而不改解码器。 */
typedef struct
{
  /** 左轮 AB 解码方向是否取反；只影响 count/last_delta 符号。 */
  bool left_direction_inverted;
  /** 右轮 AB 解码方向是否取反；只影响 count/last_delta 符号。 */
  bool right_direction_inverted;
} EncoderBoardConfig;

/**
 * @brief 从 ISR 快照出的 AB 编码器计数与测速信息。
 * @param count 四倍频累计计数，单位 edge；有符号表示方向。
 * @param edge_count 最近统计窗口的边沿数。
 * @param last_edge_period_ms 最近两次有效边沿间隔，单位 ms。
 * @param invalid_transition_count 非法 AB 状态跳变次数。
 */
typedef struct
{
  /** 左右轮四倍频累计位置，单位 count；由硬件编码器计数器扩展。 */
  int32_t count[ENCODER_BOARD_WHEEL_COUNT];
  /** 最近一次快照前的有效边沿累计数量。 */
  uint32_t edge_count[ENCODER_BOARD_WHEEL_COUNT];
  /** 最近一次边沿方向增量，单位 count，通常为 -1/0/+1。 */
  int8_t last_delta[ENCODER_BOARD_WHEEL_COUNT];
  /** 最近一次边沿时间，单位 ms；0 表示从未捕获边沿。 */
  uint32_t last_edge_time_ms[ENCODER_BOARD_WHEEL_COUNT];
  /** 最近两次有效边沿周期，单位 ms。 */
  uint32_t last_edge_period_ms[ENCODER_BOARD_WHEEL_COUNT];
  /** AB 状态非法跳变累计次数，用于接线/噪声诊断。 */
  uint32_t invalid_transition_count[ENCODER_BOARD_WHEEL_COUNT];
  /** 最近一次稳定的 A/B 两位相位，低两位有效。 */
  uint8_t phase_state[ENCODER_BOARD_WHEEL_COUNT];
} EncoderBoardSnapshot;

/*
 * 当前板级 AB 霍尔映射；正式 App 默认使用该反馈源，MT6701 作为可选反馈：
 *   left / DRV1:  A=PD12, B=PD13
 *   right/ DRV2:  A=PC6, B=PC7
 * The pins stay concentrated in encoder_board.c and CubeMX. The quadrature
 * decoder has no HAL dependency, so changing pins does not touch it.
 */
/** @brief 初始化并启动 TIM4/TIM8 两路硬件正交编码器接口。 */
bool EncoderBoard_Init(const EncoderBoardConfig *config);
/**
 * @brief 在任务上下文读取 CNT 并生成累计计数与边沿统计快照。
 * @param snapshot 输出快照。
 * @param now_ms 与上层测速器一致的单调毫秒时间。
 */
bool EncoderBoard_GetSnapshot(EncoderBoardSnapshot *snapshot, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_BOARD_H */
