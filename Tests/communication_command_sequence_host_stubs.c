/**
 * @file communication_command_sequence_host_stubs.c
 * @brief 命令序列号测试的业务依赖替身。
 *
 * 该测试只调用 sequence window 的两个纯状态函数，其他命令动作依赖均在此
 * 明确桩化，防止主机测试链接真实 RobotState、UART 或 mailbox 实现。
 */
#include "chassis_protocol.h"
#include "communication_internal.h"
#include "lift_actuator.h"
#include "robot_state.h"

#include <string.h>

uint32_t test_command_notify_count;
uint32_t test_command_publish_count;
uint32_t test_sent_frame_count;
uint32_t test_last_notify_ms;
uint8_t test_last_sent_frame_type;
ChassisCommand test_last_published_command;
uint32_t test_clear_faults_count;
RobotFaultMask test_last_cleared_faults;
uint32_t test_lift_submit_count;
LiftActuatorAction test_lift_last_action;
uint8_t test_lift_last_source;
uint16_t test_lift_last_hold_ms;
uint32_t test_lift_last_command_ms;
uint32_t test_request_enable_count;
uint32_t test_request_disable_count;
bool test_request_enable_result = true;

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
  (void)flags;
  (void)payload;
  (void)payload_length;
  test_sent_frame_count++;
  test_last_sent_frame_type = type;
  return true;
}

bool ChassisCommandMailbox_Publish(const ChassisCommand *command)
{
  if (command == NULL)
  {
    return false;
  }

  test_command_publish_count++;
  test_last_published_command = *command;
  return true;
}

bool LiftActuator_SubmitCommand(LiftActuatorAction action,
                                uint8_t source,
                                uint16_t hold_ms,
                                uint32_t now_ms)
{
  test_lift_submit_count++;
  test_lift_last_action = action;
  test_lift_last_source = source;
  test_lift_last_hold_ms = hold_ms;
  test_lift_last_command_ms = now_ms;
  return true;
}

/** @brief 从单 span 测试 payload 复制定长字节。 */
static bool TestReadBytes(const ChassisProtocolFrameView *frame,
                          size_t offset,
                          uint8_t *destination,
                          size_t length)
{
  if ((frame == NULL) || (destination == NULL) ||
      (frame->payload_span_count == 0U) ||
      (offset > frame->payload[0].length) ||
      (length > (frame->payload[0].length - offset)))
  {
    return false;
  }

  (void)memcpy(destination, &frame->payload[0].data[offset], length);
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
  uint8_t bytes[2];

  if ((value == NULL) || !TestReadBytes(frame, offset, bytes, sizeof(bytes)))
  {
    return false;
  }

  *value = (int16_t)((uint16_t)bytes[0] |
                     ((uint16_t)bytes[1] << 8U));
  return true;
}

bool Communication_ReadU16(const ChassisProtocolFrameView *frame,
                           size_t offset,
                           uint16_t *value)
{
  uint8_t bytes[2];

  if ((value == NULL) || !TestReadBytes(frame, offset, bytes, sizeof(bytes)))
  {
    return false;
  }

  *value = (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8U);
  return true;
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
  test_command_notify_count++;
  test_last_notify_ms = now_ms;
}

void RobotState_ClearFaults(RobotFaultMask faults)
{
  test_clear_faults_count++;
  test_last_cleared_faults = faults;
}

void RobotState_RequestDisable(void)
{
  test_request_disable_count++;
}

bool RobotState_RequestEnable(uint32_t now_ms)
{
  (void)now_ms;
  test_request_enable_count++;
  return test_request_enable_result;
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
