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
  uint32_t sequence;
  ChassisCommand command;
} ChassisCommandSnapshot;

bool ChassisCommandMailbox_Publish(const ChassisCommand *command);
bool ChassisCommandMailbox_Read(ChassisCommandSnapshot *snapshot);
void ChassisCommandMailbox_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_COMMAND_MAILBOX_H */

