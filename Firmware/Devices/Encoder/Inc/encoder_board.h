/**
 * @file encoder_board.h
 * @brief 两路 AB 霍尔 GPIO 采样、边沿统计和可换引脚板级接口。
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

#define ENCODER_BOARD_SAMPLE_FREQUENCY_HZ 20000U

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
  /** 左右轮四倍频累计位置，单位 count；由采样 ISR 写入快照。 */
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
 * Legacy old-board/test mapping; the production board uses MT6701:
 *   left / DRV1:  A=PC5, B=PC4
 *   right/ DRV2:  A=PC7, B=PC6
 * The pins stay concentrated in encoder_board.c and CubeMX. The quadrature
 * decoder has no HAL dependency, so changing pins does not touch it.
 */
/** @brief 初始化两路解码器并建立当前 GPIO 相位安全初态。 */
bool EncoderBoard_Init(const EncoderBoardConfig *config);
/** @brief 在任务上下文原子复制最近一次编码器快照。 */
bool EncoderBoard_GetSnapshot(EncoderBoardSnapshot *snapshot);
/** @brief 由 TIM7 ISR 高频采样 AB GPIO，不能执行阻塞操作。 */
void EncoderBoard_SampleFromISR(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_BOARD_H */
