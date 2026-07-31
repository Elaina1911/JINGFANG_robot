/**
 * @file wheel_feedback.h
 * @brief AB 霍尔与 MT6701 两种轮速来源共用的快照和来源标识。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef WHEEL_FEEDBACK_H
#define WHEEL_FEEDBACK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 左右轮索引，数组顺序必须保持与电机/编码器板级绑定一致。 */
typedef enum
{
  WHEEL_ID_LEFT = 0,
  WHEEL_ID_RIGHT,
  WHEEL_ID_COUNT
} WheelId;

#define WHEEL_ID_MASK(wheel) (1UL << (uint32_t)(wheel))
#define WHEEL_ID_ALL_MASK (WHEEL_ID_MASK(WHEEL_ID_LEFT) | \
                           WHEEL_ID_MASK(WHEEL_ID_RIGHT))

/** @brief 当前轮速快照的物理来源；AB 霍尔和 MT6701 只能启用一种。 */
typedef enum
{
  WHEEL_SPEED_FEEDBACK_SOURCE_NONE = 0,
  WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL,
  WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC
} WheelSpeedFeedbackSource;

typedef struct
{
  uint32_t sequence; /**< 快照序号，每次发布递增。 */
  uint32_t sample_time_ms; /**< 采样时间，单位 ms。 */
  uint32_t valid_mask; /**< 每一位对应一路轮速是否有效。 */
  WheelSpeedFeedbackSource source[WHEEL_ID_COUNT]; /**< 每路实际来源。 */
  int32_t rpm_milli[WHEEL_ID_COUNT]; /**< 轮速，单位 milli-rpm。 */
  int32_t position_count[WHEEL_ID_COUNT]; /**< 累计编码器计数，方向带符号。 */
} WheelSpeedFeedbackSnapshot;

#ifdef __cplusplus
}
#endif

#endif /* WHEEL_FEEDBACK_H */
