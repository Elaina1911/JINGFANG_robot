/**
 * @file mt6701_board.h
 * @brief 左右 MT6701 的 SPI1/SPI4 片选绑定和独立有效位快照接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef MT6701_BOARD_H
#define MT6701_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "mt6701.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 两路 MT6701 对应的轮子索引。 */
typedef enum
{
  MT6701_BOARD_WHEEL_LEFT = 0,
  MT6701_BOARD_WHEEL_RIGHT,
  MT6701_BOARD_WHEEL_COUNT
} Mt6701BoardWheel;

/** @brief MT6701 方向反相配置，适配左右安装方向差异。 */
typedef struct
{
  bool left_direction_inverted;
  bool right_direction_inverted;
} Mt6701BoardConfig;

/** @brief 两路 SSI 采样结果及本次更新有效位。 */
typedef struct
{
  /** 两路 SPI 读取完成的本地时间，单位 ms。 */
  uint32_t sample_time_ms;
  /** 每一位表示对应轮的 MT6701 本次读取是否有效。 */
  uint32_t valid_mask;
  /** 左右轮各自的原始角度、解圈位置和速度快照。 */
  Mt6701Snapshot wheel[MT6701_BOARD_WHEEL_COUNT];
} Mt6701BoardSnapshot;

/*
 * Current schematic binding:
 *   left  MT6701: SPI4, SCK=PE2, DO/MISO=PE5, CSN=PF5
 *   right MT6701: SPI1, SCK=PB3, DO/MISO=PG9, CSN=PE4
 * MOSI pins PE6/PD7 are configured because STM32 HAL clocks the SSI frame
 * through full-duplex SPI; MT6701 has no data input and can leave MOSI NC.
 */
/** @brief 初始化 SPI1/SPI4、片选 GPIO 和两颗 MT6701 状态。 */
bool Mt6701Board_Init(const Mt6701BoardConfig *config);
/** @brief 读取两颗磁编码器并更新快照；单路失败不污染另一侧有效位。 */
bool Mt6701Board_Update(uint32_t now_ms, Mt6701BoardSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* MT6701_BOARD_H */
