/**
 * @file communication_command_sequence_host_stubs.c
 * @brief 命令序列号测试的业务依赖替身。
 *
 * 该测试只调用 sequence window 的两个纯状态函数，其他命令动作依赖均在此
 * 明确桩化，防止主机测试链接真实 RobotState、UART 或 mailbox 实现。
 */
#include "chassis_protocol.h"
#include "communication_internal.h"
#include "robot_state.h"

uint32_t Platform_TimeMilliseconds(void)
{
  return 0U;
}

void Communication_WriteU32Le(uint8_t *buffer, uint32_t value)
{
  (void)buffer;
  (void)value;
}

bool Communication_SendFrame(uint8_t type,
                             uint8_t flags,
                             const uint8_t *payload,
                             uint16_t payload_length)
{
  (void)type;
  (void)flags;
  (void)payload;
  (void)payload_length;
  return true;
}

bool ChassisCommandMailbox_Publish(const ChassisCommand *command)
{
  (void)command;
  return true;
}

bool Communication_ReadU8(const ChassisProtocolFrameView *frame,
                          size_t offset,
                          uint8_t *value)
{
  if ((frame == NULL) || (value == NULL) ||
      (frame->payload_span_count == 0U) ||
      (offset >= frame->payload[0].length))
  {
    return false;
  }

  *value = frame->payload[0].data[offset];
  return true;
}

bool Communication_ReadI16(const ChassisProtocolFrameView *frame,
                           size_t offset,
                           int16_t *value)
{
  (void)frame;
  (void)offset;
  (void)value;
  return false;
}

bool Communication_ReadU16(const ChassisProtocolFrameView *frame,
                           size_t offset,
                           uint16_t *value)
{
  (void)frame;
  (void)offset;
  (void)value;
  return false;
}

bool Communication_ReadU64(const ChassisProtocolFrameView *frame,
                           size_t offset,
                           uint64_t *value)
{
  (void)frame;
  (void)offset;
  (void)value;
  return false;
}

void RobotState_NotifyCommand(uint32_t now_ms)
{
  (void)now_ms;
}

void RobotState_ClearFaults(RobotFaultMask faults)
{
  (void)faults;
}

void RobotState_RequestDisable(void)
{
}

bool RobotState_RequestEnable(uint32_t now_ms)
{
  (void)now_ms;
  return true;
}

void RobotState_AssertEstop(void)
{
}

void RobotState_ReleaseEstop(void)
{
}

bool Communication_HandleParamGet(const ChassisProtocolEvent *event,
                                  uint32_t now_ms,
                                  uint8_t *response_status)
{
  (void)event;
  (void)now_ms;
  (void)response_status;
  return false;
}

bool Communication_HandleParamSet(const ChassisProtocolEvent *event,
                                  uint32_t now_ms,
                                  uint8_t *response_status)
{
  (void)event;
  (void)now_ms;
  (void)response_status;
  return false;
}
