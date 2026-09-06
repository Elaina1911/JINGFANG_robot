/**
 * @file dock_ir.h
 * @brief 回仓红外三路接收器的边沿采集和 NEC 解码接口。
 *
 * 当前底盘固定使用 PF6/PF7/PF8 连接左/中/右三路 38 kHz 解调接收模块。
 * 接收模块已经在硬件内部完成 38 kHz 载波解调，因此 MCU 只处理 OUT 引脚
 * 输出的低有效包络脉冲，不生成 38 kHz PWM。
 */
#ifndef DOCK_IR_H
#define DOCK_IR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 三路回仓红外接收器的物理顺序。 */
typedef enum
{
  DOCK_IR_SENSOR_LEFT = 0,
  DOCK_IR_SENSOR_CENTER,
  DOCK_IR_SENSOR_RIGHT,
  DOCK_IR_SENSOR_COUNT
} DockIrSensor;

/** @brief 最近一次有效 NEC 帧超过该时间后，不再认为当前通道持续看到信标。 */
#define DOCK_IR_ACTIVE_TIMEOUT_MS 300U

/** @brief 单路红外接收器的诊断快照。 */
typedef struct
{
  uint32_t edge_count; /**< EXTI 捕获到的有效边沿累计数。 */
  uint32_t valid_frame_count; /**< 通过 NEC 反码校验的完整帧累计数。 */
  uint32_t repeat_frame_count; /**< NEC repeat 帧累计数。 */
  uint32_t decode_error_count; /**< 已进入帧后遇到非法时序的累计数。 */
  uint32_t last_low_us; /**< 最近一段低电平持续时间，单位 us。 */
  uint32_t last_high_us; /**< 最近一段高电平持续时间，单位 us。 */
  uint32_t last_frame_age_ms; /**< 最近有效帧年龄；从未收到时为 UINT32_MAX。 */
  uint32_t raw_code; /**< 最近有效 NEC 32 位原始码，按接收 bit 顺序 LSB-first 组装。 */
  uint8_t address; /**< 最近有效帧地址字节。 */
  uint8_t command; /**< 最近有效帧命令字节。 */
  bool level_low; /**< 读取快照时模块 OUT 是否处于低电平。 */
  bool frame_valid; /**< 是否至少成功解码过一帧。 */
  bool active; /**< 最近 DOCK_IR_ACTIVE_TIMEOUT_MS 内是否收到完整帧或 repeat。 */
} DockIrChannelSnapshot;

/** @brief 三路接收器的一致性快照。 */
typedef struct
{
  uint32_t sequence; /**< 任一路捕获有效边沿时递增，便于判断接收数据是否持续刷新。 */
  uint8_t active_mask; /**< bit0/1/2 对应左/中/右通道 active。 */
  DockIrChannelSnapshot channel[DOCK_IR_SENSOR_COUNT];
} DockIrSnapshot;

/**
 * @brief 初始化 PF6/PF7/PF8 双边沿 EXTI、DWT 微秒计时和三路 NEC 解码器。
 * @return 资源和时钟可用时返回 true。
 *
 * @note 本驱动当前独占 EXTI9_5_IRQn 中的 EXTI6/7/8。PF6/PF7/PF8 使用
 *       GPIO_PULLUP，符合常见 38 kHz 解调接收头“空闲高、接收低”的输出语义。
 */
bool DockIr_Start(void);

/** @brief 关闭三路 EXTI 并恢复内部状态；不会改变其他外设。 */
void DockIr_Stop(void);

/**
 * @brief 原子复制三路最新状态并计算帧年龄/active 位。
 * @return 驱动已经启动且输出指针有效时返回 true。
 */
bool DockIr_GetSnapshot(DockIrSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* DOCK_IR_H */
