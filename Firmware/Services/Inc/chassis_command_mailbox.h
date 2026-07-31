/**
 * @file chassis_command_mailbox.h
 * @brief 通信任务与控制任务之间的 latest-value 命令邮箱。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef CHASSIS_COMMAND_MAILBOX_H
#define CHASSIS_COMMAND_MAILBOX_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_command.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /** seqlock 偶数版本，便于诊断本次读取是否稳定。 */
  uint32_t sequence;
  /** 命令字段快照，单位见 chassis_command.h。 */
  ChassisCommand command;
} ChassisCommandSnapshot;

/** @brief 发布完整命令，覆盖邮箱中旧值。 */
bool ChassisCommandMailbox_Publish(const ChassisCommand *command);
/** @brief 读取一份首尾 sequence 一致的命令快照。 */
bool ChassisCommandMailbox_Read(ChassisCommandSnapshot *snapshot);
/** @brief 清零邮箱并禁用运动。 */
void ChassisCommandMailbox_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_COMMAND_MAILBOX_H */
