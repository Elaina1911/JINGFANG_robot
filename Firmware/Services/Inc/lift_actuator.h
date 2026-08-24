/**
 * @file lift_actuator.h
 * @brief 升降杆非阻塞命令、超时停机和状态快照服务。
 *
 * 通信任务只发布 latest-value 命令，App 固定周期是唯一硬件写入者。命令发布和
 * 状态读取使用无锁版本校验，不阻塞高频串口接收路径。
 */
#ifndef LIFT_ACTUATOR_H
#define LIFT_ACTUATOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 上位机可请求的升降动作。 */
typedef enum
{
  LIFT_ACTUATOR_ACTION_STOP = 0,
  LIFT_ACTUATOR_ACTION_UP,
  LIFT_ACTUATOR_ACTION_DOWN
} LiftActuatorAction;

/** @brief 升降状态位；用于 TELEM_LIFT_STATE 的 status_flags。 */
#define LIFT_ACTUATOR_STATUS_INITIALIZED   UINT8_C(0x01)
#define LIFT_ACTUATOR_STATUS_COMMAND_SEEN  UINT8_C(0x02)
#define LIFT_ACTUATOR_STATUS_COMMAND_FRESH UINT8_C(0x04)
#define LIFT_ACTUATOR_STATUS_TIMEOUT_STOP  UINT8_C(0x08)
#define LIFT_ACTUATOR_STATUS_SAFETY_STOP   UINT8_C(0x10)
#define LIFT_ACTUATOR_STATUS_DRIVER_ERROR  UINT8_C(0x20)
#define LIFT_ACTUATOR_STATUS_MAILBOX_ERROR UINT8_C(0x40)

/** @brief 供遥测读取的升降杆一致性快照。 */
typedef struct
{
  LiftActuatorAction actual_action;    /**< 当前实际写入 DRV3 的动作。 */
  LiftActuatorAction requested_action; /**< 最近一次上位机请求动作。 */
  uint8_t source;                      /**< 上位机提供的命令来源。 */
  uint8_t status_flags;                /**< LIFT_ACTUATOR_STATUS_* 位图。 */
  uint16_t hold_ms;                    /**< 本次运行命令的有效期。 */
  uint32_t command_time_ms;            /**< 最近命令的本地接收时间。 */
  uint32_t command_age_ms;             /**< 调用 GetSnapshot 时的命令年龄。 */
} LiftActuatorSnapshot;

/** @brief 初始化 DRV3，并保证上电状态为 STOP 双低。 */
bool LiftActuator_Init(void);

/**
 * @brief 从通信任务发布一条升降 latest-value 命令。
 * @param action STOP/UP/DOWN；STOP 的 hold_ms 必须为 0。
 * @param source 命令来源编号，原样用于诊断遥测。
 * @param hold_ms UP/DOWN 的有效期，必须非零且已由协议层限制上限。
 * @param now_ms 本地接收时间。
 */
bool LiftActuator_SubmitCommand(LiftActuatorAction action,
                                uint8_t source,
                                uint16_t hold_ms,
                                uint32_t now_ms);

/**
 * @brief 在 App 固定周期应用命令、超时和安全停机。
 * @param now_ms 当前本地时间。
 * @param safety_stop 急停或关键系统故障要求停止时为 true。
 */
void LiftActuator_Update(uint32_t now_ms, bool safety_stop);

/** @brief 获取供通信遥测使用的无锁一致性快照。 */
bool LiftActuator_GetSnapshot(uint32_t now_ms,
                              LiftActuatorSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* LIFT_ACTUATOR_H */
