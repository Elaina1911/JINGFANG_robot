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
#include "lift_actuator.h"
#include "robot_state.h"

/** @brief 通信命令模块导出的共享上下文定义。 */
CommunicationContext communication_context;

extern uint32_t test_command_notify_count;
extern uint32_t test_command_publish_count;
extern uint32_t test_sent_frame_count;
extern uint32_t test_last_notify_ms;
extern uint8_t test_last_sent_frame_type;
extern ChassisCommand test_last_published_command;
extern uint32_t test_clear_faults_count;
extern RobotFaultMask test_last_cleared_faults;
extern uint32_t test_lift_submit_count;
extern LiftActuatorAction test_lift_last_action;
extern uint8_t test_lift_last_source;
extern uint16_t test_lift_last_hold_ms;
extern uint32_t test_lift_last_command_ms;
extern uint32_t test_request_enable_count;
extern uint32_t test_request_disable_count;
extern bool test_request_enable_result;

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
  CHECK(Communication_ClassifyCommandSequence(0U) ==
        COMMUNICATION_COMMAND_SEQUENCE_NEW);
  CHECK(Communication_ClassifyCommandSequence(127U) ==
        COMMUNICATION_COMMAND_SEQUENCE_NEW);
  CHECK(Communication_ClassifyCommandSequence(255U) ==
        COMMUNICATION_COMMAND_SEQUENCE_NEW);
  return 0;
}

/** @brief 验证半范围规则、重复帧和 8 位回绕行为。 */
static int TestHalfRangeAndWrap(void)
{
  Communication_RecordAcceptedCommand(100U, 100U);
  CHECK(Communication_ClassifyCommandSequence(100U) ==
        COMMUNICATION_COMMAND_SEQUENCE_DUPLICATE);
  CHECK(Communication_ClassifyCommandSequence(101U) ==
        COMMUNICATION_COMMAND_SEQUENCE_NEW);
  CHECK(Communication_ClassifyCommandSequence(227U) ==
        COMMUNICATION_COMMAND_SEQUENCE_NEW);
  CHECK(Communication_ClassifyCommandSequence(228U) ==
        COMMUNICATION_COMMAND_SEQUENCE_STALE);
  CHECK(Communication_ClassifyCommandSequence(99U) ==
        COMMUNICATION_COMMAND_SEQUENCE_STALE);

  Communication_RecordAcceptedCommand(200U, 255U);
  CHECK(Communication_ClassifyCommandSequence(0U) ==
        COMMUNICATION_COMMAND_SEQUENCE_NEW);
  CHECK(Communication_ClassifyCommandSequence(1U) ==
        COMMUNICATION_COMMAND_SEQUENCE_NEW);
  CHECK(Communication_ClassifyCommandSequence(254U) ==
        COMMUNICATION_COMMAND_SEQUENCE_STALE);

  Communication_RecordAcceptedCommand(300U, 0U);
  CHECK(Communication_ClassifyCommandSequence(127U) ==
        COMMUNICATION_COMMAND_SEQUENCE_NEW);
  CHECK(Communication_ClassifyCommandSequence(128U) ==
        COMMUNICATION_COMMAND_SEQUENCE_STALE);
  return 0;
}

/** @brief 将 int16/uint16 按协议小端序写入 Twist 测试 payload。 */
static void WriteU16Le(uint8_t *destination, uint16_t value)
{
  destination[0] = (uint8_t)(value & UINT16_C(0x00FF));
  destination[1] = (uint8_t)(value >> 8U);
}

/** @brief 验证手动方向键可转换为满量程前进目标，并保留 TTL。 */
static int TestManualButtonCommand(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_MANUAL;
  communication_context.motion_armed = true;
  test_command_notify_count = 0U;
  test_command_publish_count = 0U;
  test_sent_frame_count = 0U;

  WriteU16Le(&payload[4], 1000U);
  WriteU16Le(&payload[6], 120U);
  payload[9] = CHASSIS_PROTOCOL_MANUAL_BUTTON_FORWARD;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL;
  event.frame.sequence = 43U;
  event.frame.flags = CHASSIS_PROTOCOL_FLAG_ACK_REQ;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 100U));
  CHECK(test_command_notify_count == 1U);
  CHECK(test_command_publish_count == 1U);
  CHECK(test_last_published_command.twist.linear_mm_per_s ==
        APP_MAX_LINEAR_MM_PER_S);
  CHECK(test_last_published_command.twist.angular_mrad_per_s == 0);
  CHECK(test_last_published_command.twist.ttl_ms == 120U);
  CHECK(test_sent_frame_count == 1U);
  CHECK(test_last_sent_frame_type == CHASSIS_PROTOCOL_ACK);
  return 0;
}

/** @brief 验证 MANUAL 空闲后的第一帧非零控制会自动重新申请运动使能。 */
static int TestManualNonzeroCommandAutoEnables(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_MANUAL;
  test_request_enable_count = 0U;
  test_request_disable_count = 0U;
  test_request_enable_result = true;
  WriteU16Le(&payload[4], 300U);
  payload[9] = CHASSIS_PROTOCOL_MANUAL_BUTTON_FORWARD;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL;
  event.frame.sequence = 52U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 430U));
  CHECK(test_request_enable_count == 1U);
  CHECK(test_request_disable_count == 0U);
  CHECK(communication_context.motion_armed);
  CHECK(test_last_published_command.enabled);
  CHECK(test_last_published_command.twist.linear_mm_per_s > 0);
  return 0;
}

/** @brief 验证松手中立帧只停车并退回待命，不退出 MANUAL 会话。 */
static int TestManualNeutralCommandDisablesOnce(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_MANUAL;
  communication_context.motion_armed = true;
  test_request_enable_count = 0U;
  test_request_disable_count = 0U;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL;
  event.frame.sequence = 53U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 440U));
  CHECK(test_request_enable_count == 0U);
  CHECK(test_request_disable_count == 1U);
  CHECK(!communication_context.motion_armed);
  CHECK(!test_last_published_command.enabled);
  CHECK(test_last_published_command.twist.linear_mm_per_s == 0);
  CHECK(test_last_published_command.twist.angular_mrad_per_s == 0);
  CHECK(communication_context.current_mode == COMMUNICATION_MODE_MANUAL);
  return 0;
}

/** @brief 验证切换 MANUAL 只建立会话，不在零输入时进入 ACTIVE。 */
static int TestManualModeSelectionStaysDisarmed(void)
{
  uint8_t payload[4] = {COMMUNICATION_MODE_MANUAL, 6U, 0U, 0U};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.command.sample_time_ms = 400U;
  communication_context.command_timeout_ms = 250U;
  test_request_enable_count = 0U;
  test_request_disable_count = 0U;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MODE;
  event.frame.sequence = 54U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 450U));
  CHECK(test_request_enable_count == 0U);
  CHECK(test_request_disable_count == 1U);
  CHECK(!communication_context.motion_armed);
  CHECK(communication_context.current_mode == COMMUNICATION_MODE_MANUAL);
  return 0;
}

/** @brief 验证摇杆轴按产品速度上限和比例定点换算。 */
static int TestManualJoystickScaling(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_MANUAL;
  communication_context.motion_armed = true;
  test_command_publish_count = 0U;
  WriteU16Le(&payload[0], (uint16_t)(int16_t)500);
  WriteU16Le(&payload[2], (uint16_t)(int16_t)-250);
  WriteU16Le(&payload[4], 800U);
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL;
  event.frame.sequence = 45U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 200U));
  CHECK(test_command_publish_count == 1U);
  CHECK(test_last_published_command.twist.linear_mm_per_s ==
        (APP_MAX_LINEAR_MM_PER_S * 500 * 800) / 1000000);
  CHECK(test_last_published_command.twist.angular_mrad_per_s ==
        (APP_MAX_ANGULAR_MRAD_PER_S * -250 * 800) / 1000000);
  return 0;
}

/** @brief 验证原始连续速度比例生效，且末尾 uint16 保留字段必须为零。 */
static int TestManualContinuousScaleAndReserved(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_MANUAL;
  communication_context.motion_armed = true;
  WriteU16Le(&payload[4], 300U);
  payload[9] = CHASSIS_PROTOCOL_MANUAL_BUTTON_FORWARD;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL;
  event.frame.sequence = 60U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 500U));
  CHECK(test_last_published_command.twist.linear_mm_per_s ==
        (APP_MAX_LINEAR_MM_PER_S * 300) / 1000);

  payload[10] = 1U;
  event.frame.sequence = 61U;
  CHECK(!Communication_HandleCommandFrame(&event, 510U));

  payload[10] = 0U;
  payload[11] = 1U;
  event.frame.sequence = 62U;
  CHECK(!Communication_HandleCommandFrame(&event, 520U));
  return 0;
}

/** @brief 验证 STANDBY 只允许预装经过死区归零的中立手动帧。 */
static int TestManualStandbyNeutralStaging(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_STANDBY;
  WriteU16Le(&payload[0], (uint16_t)(int16_t)APP_MANUAL_AXIS_DEADZONE);
  WriteU16Le(&payload[4], 1000U);
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL;
  event.frame.sequence = 46U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 300U));
  CHECK(communication_context.command.twist.linear_mm_per_s == 0);
  CHECK(communication_context.command.twist.angular_mrad_per_s == 0);

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_STANDBY;
  WriteU16Le(&payload[0], (uint16_t)(int16_t)100);
  event.frame.sequence = 47U;
  CHECK(!Communication_HandleCommandFrame(&event, 310U));
  CHECK(!communication_context.last_command_frame_valid);
  return 0;
}

/** @brief 验证相互冲突的方向键不会覆盖当前命令。 */
static int TestManualButtonConflict(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_MANUAL;
  WriteU16Le(&payload[4], 1000U);
  payload[9] = CHASSIS_PROTOCOL_MANUAL_BUTTON_FORWARD |
               CHASSIS_PROTOCOL_MANUAL_BUTTON_REVERSE;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL;
  event.frame.sequence = 44U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(!Communication_HandleCommandFrame(&event, 100U));
  CHECK(!communication_context.last_command_frame_valid);
  return 0;
}

/** @brief 验证超范围轴值、轴/按钮混用和非手动运行模式均被拒绝。 */
static int TestManualInputValidation(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_MANUAL;
  WriteU16Le(&payload[0], (uint16_t)(int16_t)1001);
  WriteU16Le(&payload[4], 1000U);
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL;
  event.frame.sequence = 48U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;
  CHECK(!Communication_HandleCommandFrame(&event, 400U));

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_MANUAL;
  WriteU16Le(&payload[0], (uint16_t)(int16_t)100);
  payload[9] = CHASSIS_PROTOCOL_MANUAL_BUTTON_FORWARD;
  event.frame.sequence = 49U;
  CHECK(!Communication_HandleCommandFrame(&event, 410U));

  memset(&communication_context, 0, sizeof(communication_context));
  communication_context.current_mode = COMMUNICATION_MODE_ACTIVE;
  WriteU16Le(&payload[0], 0U);
  payload[9] = 0U;
  event.frame.sequence = 50U;
  CHECK(!Communication_HandleCommandFrame(&event, 420U));
  CHECK(!communication_context.last_command_frame_valid);
  return 0;
}

/**
 * @brief 验证升降命令使用独立 TTL，且不会刷新底盘运动命令看门狗。
 */
static int TestLiftControlCommand(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_LIFT_CONTROL_PAYLOAD_LENGTH] = {
    LIFT_ACTUATOR_ACTION_UP, 6U, 0U, 0U
  };
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  test_lift_submit_count = 0U;
  test_command_notify_count = 0U;
  test_sent_frame_count = 0U;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_LIFT_CONTROL;
  event.frame.sequence = 60U;
  event.frame.flags = CHASSIS_PROTOCOL_FLAG_ACK_REQ;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 500U));
  CHECK(test_lift_submit_count == 1U);
  CHECK(test_lift_last_action == LIFT_ACTUATOR_ACTION_UP);
  CHECK(test_lift_last_source == 6U);
  CHECK(test_lift_last_hold_ms == APP_LIFT_DEFAULT_HOLD_MS);
  CHECK(test_lift_last_command_ms == 500U);
  CHECK(test_command_notify_count == 0U);
  CHECK(test_sent_frame_count == 1U);
  CHECK(test_last_sent_frame_type == CHASSIS_PROTOCOL_ACK);

  /* 同一序号重传只补 ACK，不能延长升降 TTL。 */
  CHECK(Communication_HandleCommandFrame(&event, 700U));
  CHECK(test_lift_submit_count == 1U);
  return 0;
}

/** @brief 验证非法动作、超长 TTL 和 STOP 非零 TTL 均无业务副作用。 */
static int TestLiftControlValidation(void)
{
  uint8_t payload[CHASSIS_PROTOCOL_LIFT_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  test_lift_submit_count = 0U;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_LIFT_CONTROL;
  event.frame.sequence = 70U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  payload[0] = 3U;
  CHECK(!Communication_HandleCommandFrame(&event, 800U));
  CHECK(test_lift_submit_count == 0U);
  CHECK(!communication_context.last_command_frame_valid);

  payload[0] = LIFT_ACTUATOR_ACTION_UP;
  WriteU16Le(&payload[2], (uint16_t)(APP_LIFT_MAX_HOLD_MS + 1U));
  CHECK(!Communication_HandleCommandFrame(&event, 800U));
  CHECK(test_lift_submit_count == 0U);

  payload[0] = LIFT_ACTUATOR_ACTION_STOP;
  WriteU16Le(&payload[2], 1U);
  CHECK(!Communication_HandleCommandFrame(&event, 800U));
  CHECK(test_lift_submit_count == 0U);
  return 0;
}

/** @brief 验证急停命令会同步覆盖仍在 TTL 内的升降方向。 */
static int TestEstopCancelsLiftCommand(void)
{
  uint8_t payload[4] = {0U, 2U, 6U, 0U};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  test_lift_submit_count = 0U;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_ESTOP;
  event.frame.sequence = 80U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 900U));
  CHECK(test_lift_submit_count == 1U);
  CHECK(test_lift_last_action == LIFT_ACTUATOR_ACTION_STOP);
  CHECK(test_lift_last_source == 2U);
  CHECK(test_lift_last_hold_ms == 0U);
  return 0;
}

/**
 * @brief 验证重复 Twist 只补发 ACK，不重复发布命令或刷新运动 TTL。
 */
static int TestDuplicateTwistDoesNotRefreshTtl(void)
{
  uint8_t payload[12] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  memset(&test_last_published_command, 0, sizeof(test_last_published_command));
  test_command_notify_count = 0U;
  test_command_publish_count = 0U;
  test_sent_frame_count = 0U;
  test_last_notify_ms = 0U;
  test_last_sent_frame_type = 0U;

  WriteU16Le(&payload[0], 100U);
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST;
  event.frame.sequence = 42U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleCommandFrame(&event, 100U));
  CHECK(test_command_notify_count == 1U);
  CHECK(test_command_publish_count == 1U);
  CHECK(test_last_notify_ms == 100U);
  CHECK(communication_context.last_command_frame_ms == 100U);
  CHECK(communication_context.command.twist.linear_mm_per_s == 100);

  /* 同一序号即使携带不同速度，也只能视为上一事务的重传。 */
  WriteU16Le(&payload[0], 500U);
  event.frame.flags = CHASSIS_PROTOCOL_FLAG_ACK_REQ;
  CHECK(Communication_HandleCommandFrame(&event, 500U));
  CHECK(test_command_notify_count == 1U);
  CHECK(test_command_publish_count == 1U);
  CHECK(test_last_notify_ms == 100U);
  CHECK(communication_context.last_command_frame_ms == 100U);
  CHECK(communication_context.command.twist.linear_mm_per_s == 100);
  CHECK(test_last_published_command.twist.linear_mm_per_s == 100);
  CHECK(test_sent_frame_count == 1U);
  CHECK(test_last_sent_frame_type == CHASSIS_PROTOCOL_ACK);
  return 0;
}

/**
 * @brief 验证超时恢复只由新的零速运动命令触发。
 *
 * 非零 Twist 不得隐式清除锁存故障；零速 Twist 在完成全部字段校验后只清除
 * COMMAND_TIMEOUT，使上位机可以按“零速 -> ACTIVE”恢复，而不会清除其他故障。
 */
static int TestZeroTwistClearsOnlyCommandTimeout(void)
{
  uint8_t payload[12] = {0};
  uint8_t manual_payload[CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH] = {0};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  test_clear_faults_count = 0U;
  test_last_cleared_faults = ROBOT_FAULT_NONE;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST;
  event.frame.sequence = 90U;
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  WriteU16Le(&payload[0], 100U);
  CHECK(Communication_HandleCommandFrame(&event, 1000U));
  CHECK(test_clear_faults_count == 0U);

  WriteU16Le(&payload[0], 0U);
  event.frame.sequence = 91U;
  CHECK(Communication_HandleCommandFrame(&event, 1010U));
  CHECK(test_clear_faults_count == 1U);
  CHECK(test_last_cleared_faults == ROBOT_FAULT_COMMAND_TIMEOUT);

  event.frame.type = CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL;
  event.frame.sequence = 92U;
  event.frame.payload[0].data = manual_payload;
  event.frame.payload[0].length = sizeof(manual_payload);
  CHECK(Communication_HandleCommandFrame(&event, 1020U));
  CHECK(test_clear_faults_count == 2U);
  CHECK(test_last_cleared_faults == ROBOT_FAULT_COMMAND_TIMEOUT);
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

/** @brief 验证非法 MODE 携带 CLEAR_FAULTS 时不会先产生清故障副作用。 */
static int TestInvalidModeHasNoClearFaultSideEffect(void)
{
  uint8_t mode_payload[4] = {0xFFU, 1U, 0x01U, 0U};
  ChassisProtocolEvent event = {0};

  memset(&communication_context, 0, sizeof(communication_context));
  test_clear_faults_count = 0U;
  event.type = CHASSIS_PROTOCOL_EVENT_FRAME;
  event.frame.type = CHASSIS_PROTOCOL_CMD_MODE;
  event.frame.sequence = 7U;
  event.frame.flags = CHASSIS_PROTOCOL_FLAG_ACK_REQ;
  event.frame.known_type = true;
  event.frame.payload[0].data = mode_payload;
  event.frame.payload[0].length = sizeof(mode_payload);
  event.frame.payload_span_count = 1U;

  CHECK(!Communication_HandleCommandFrame(&event, 100U));
  CHECK(test_clear_faults_count == 0U);

  mode_payload[0] = COMMUNICATION_MODE_STANDBY;
  mode_payload[2] = 0x80U; /* MODE flags bit3..7 为保留位。 */
  event.frame.sequence = 8U;
  CHECK(!Communication_HandleCommandFrame(&event, 100U));
  CHECK(test_clear_faults_count == 0U);
  return 0;
}

/** @brief 运行命令序列号判定回归测试。 */
int main(void)
{
  CHECK(TestInitialWindow() == 0);
  CHECK(TestHalfRangeAndWrap() == 0);
  CHECK(TestRecordState() == 0);
  CHECK(TestDuplicateTwistDoesNotRefreshTtl() == 0);
  CHECK(TestZeroTwistClearsOnlyCommandTimeout() == 0);
  CHECK(TestManualButtonCommand() == 0);
  CHECK(TestManualNonzeroCommandAutoEnables() == 0);
  CHECK(TestManualNeutralCommandDisablesOnce() == 0);
  CHECK(TestManualModeSelectionStaysDisarmed() == 0);
  CHECK(TestManualJoystickScaling() == 0);
  CHECK(TestManualContinuousScaleAndReserved() == 0);
  CHECK(TestManualStandbyNeutralStaging() == 0);
  CHECK(TestManualButtonConflict() == 0);
  CHECK(TestManualInputValidation() == 0);
  CHECK(TestLiftControlCommand() == 0);
  CHECK(TestLiftControlValidation() == 0);
  CHECK(TestEstopCancelsLiftCommand() == 0);
  CHECK(TestMotionOutputGate() == 0);
  CHECK(TestInvalidModeHasNoClearFaultSideEffect() == 0);
  puts("communication_command_sequence_test: PASS");
  return 0;
}
