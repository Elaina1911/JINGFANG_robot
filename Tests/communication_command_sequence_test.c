/**
 * @file communication_command_sequence_test.c
 * @brief 8 位底盘命令序列号新旧判断主机测试。
 *
 * 测试覆盖首次接收、重复序号、正常递增、半范围边界以及 255->0 回绕，
 * 防止通信重传或乱序时旧速度命令覆盖最新命令。
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "communication_internal.h"

/** @brief 通信命令模块导出的共享上下文定义。 */
CommunicationContext communication_context;

/** @brief 测试断言失败时打印具体条件。 */
#define CHECK(condition)                                                        \
  do                                                                            \
  {                                                                             \
    if (!(condition))                                                           \
    {                                                                           \
      fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #condition,              \
              __FILE__, __LINE__);                                             \
      return 1;                                                                 \
    }                                                                           \
  } while (0)

/** @brief 验证尚未建立序号窗口时任何序号都不会被误判为旧帧。 */
static int TestInitialWindow(void)
{
  memset(&communication_context, 0, sizeof(communication_context));
  CHECK(!Communication_CommandSequenceIsStale(0U));
  CHECK(!Communication_CommandSequenceIsStale(127U));
  CHECK(!Communication_CommandSequenceIsStale(255U));
  return 0;
}

/** @brief 验证半范围规则、重复帧和 8 位回绕行为。 */
static int TestHalfRangeAndWrap(void)
{
  Communication_RecordAcceptedCommand(100U, 100U);
  CHECK(!Communication_CommandSequenceIsStale(100U));
  CHECK(!Communication_CommandSequenceIsStale(101U));
  CHECK(!Communication_CommandSequenceIsStale(227U));
  CHECK(Communication_CommandSequenceIsStale(228U));
  CHECK(Communication_CommandSequenceIsStale(99U));

  Communication_RecordAcceptedCommand(200U, 255U);
  CHECK(!Communication_CommandSequenceIsStale(0U));
  CHECK(!Communication_CommandSequenceIsStale(1U));
  CHECK(Communication_CommandSequenceIsStale(254U));

  Communication_RecordAcceptedCommand(300U, 0U);
  CHECK(!Communication_CommandSequenceIsStale(127U));
  CHECK(Communication_CommandSequenceIsStale(128U));
  return 0;
}

/** @brief 验证记录接受命令会同时更新时间、序号和窗口有效标志。 */
static int TestRecordState(void)
{
  Communication_RecordAcceptedCommand(12345U, 42U);
  CHECK(communication_context.last_command_frame_valid);
  CHECK(communication_context.last_command_frame_ms == 12345U);
  CHECK(communication_context.last_command_frame_seq == 42U);
  return 0;
}

/**
 * @brief 验证实板验收前 ACTIVE 请求在命令层被拒绝。
 *
 * 该测试刻意构造一条完整 MODE 帧；门禁必须在调用 RobotState_RequestEnable
 * 前返回 BAD_STATE，防止仅依赖末端 MotorOutput 清零。
 */
static int TestMotionOutputGate(void)
{
  uint8_t mode_payload[4] = {COMMUNICATION_MODE_ACTIVE, 1U, 0U, 0U};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MODE;
  event.frame.sequence = 1U;
  event.frame.known_type = true;
  event.frame.payload[0].data = mode_payload;
  event.frame.payload[0].length = sizeof(mode_payload);
  event.frame.payload_span_count = 1U;

#if (APP_MOTION_OUTPUT_ENABLED == 0U)
  CHECK(!Communication_HandleCommandFrame(&event, 100U));
  CHECK(!communication_context.motion_armed);
  CHECK(communication_context.current_mode == COMMUNICATION_MODE_STANDBY);
#else
  (void)event;
#endif
  return 0;
}

/** @brief 运行命令序列号判定回归测试。 */
int main(void)
{
  CHECK(TestInitialWindow() == 0);
  CHECK(TestHalfRangeAndWrap() == 0);
  CHECK(TestRecordState() == 0);
  CHECK(TestMotionOutputGate() == 0);
  puts("communication_command_sequence_test: PASS");
  return 0;
}
