#include "communication_internal.h"

#include <stdint.h>

#include "app_config.h"
#include "chassis_command_mailbox.h"
#include "lift_actuator.h"
#include "platform.h"
#include "robot_state.h"

/**
 * @file communication_command.c
 * @brief 底盘串口命令校验、去重和状态分发。
 *
 * 本模块只负责把协议帧转换为底盘命令或状态动作，不参与 DMA 收包和
 * 遥测调度；命令仍通过 latest-value mailbox 发布。
 */

/** @brief 判断请求帧是否要求下位机返回 ACK/NACK。 */
bool Communication_FrameHasAckRequest(const ChassisProtocolFrameView *frame)
{
  return (frame != NULL) &&
         ((frame->flags & CHASSIS_PROTOCOL_FLAG_ACK_REQ) != 0U);
}

/**
 * @brief 将 8 位命令序号分类为新帧、重复帧或旧帧。
 *
 * 使用模 256 的半范围比较：`sequence - latest` 在 1..127 表示更新，在
 * 128..255 表示旧帧，0 表示相同序号。因此 255 -> 0 的正常回绕仍会被接受。
 * 重复帧由调度入口直接幂等应答，不进入业务处理器，也不刷新运动 TTL。
 */
CommunicationCommandSequenceState Communication_ClassifyCommandSequence(
    uint8_t sequence)
{
  /** 当前帧序号相对最近接受序号的模 256 差值。 */
  uint8_t delta;

  if (!communication_context.last_command_frame_valid)
  {
    return COMMUNICATION_COMMAND_SEQUENCE_NEW;
  }

  delta = (uint8_t)(sequence - communication_context.last_command_frame_seq);
  if (delta == 0U)
  {
    return COMMUNICATION_COMMAND_SEQUENCE_DUPLICATE;
  }

  return (delta < UINT8_C(0x80)) ?
      COMMUNICATION_COMMAND_SEQUENCE_NEW :
      COMMUNICATION_COMMAND_SEQUENCE_STALE;
}

/** @brief 记录最后一次被业务层接受的命令时间和序号，供 TTL 与去重使用。 */
void Communication_RecordAcceptedCommand(uint32_t now_ms,
                                                uint8_t sequence)
{
  communication_context.last_command_frame_ms = now_ms;
  communication_context.last_command_frame_seq = sequence;
  communication_context.last_command_frame_valid = true;
}


/**
 * @brief 返回成功响应，包含被响应帧的 TYPE、SEQ、状态和诊断 detail。
 * @return 协议编码和 UART 发送均成功时返回 true。
 */
bool Communication_SendAck(uint8_t ref_type,
                                  uint8_t ref_seq,
                                  uint8_t status,
                                  uint32_t detail)
{
  uint8_t payload[12];

  Communication_WriteU32Le(&payload[0], Platform_TimeMilliseconds());
  payload[4] = ref_type;
  payload[5] = ref_seq;
  payload[6] = status;
  payload[7] = 0U;
  Communication_WriteU32Le(&payload[8], detail);
  return Communication_SendFrame(CHASSIS_PROTOCOL_ACK,
                                 CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                 payload, sizeof(payload));
}

/**
 * @brief 返回拒绝响应，并通过状态码/detail 说明长度、范围或状态错误。
 */
bool Communication_SendNack(uint8_t ref_type,
                                   uint8_t ref_seq,
                                   uint8_t status,
                                   uint32_t detail)
{
  uint8_t payload[12];

  Communication_WriteU32Le(&payload[0], Platform_TimeMilliseconds());
  payload[4] = ref_type;
  payload[5] = ref_seq;
  payload[6] = status;
  payload[7] = 0U;
  Communication_WriteU32Le(&payload[8], detail);
  return Communication_SendFrame(CHASSIS_PROTOCOL_NACK,
                                 CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                 payload, sizeof(payload));
}


/** @brief 判断邮箱中的运动命令是否存在且未超过配置的通信超时。 */
static bool Communication_CommandFresh(uint32_t now_ms)
{
  if (communication_context.command.sample_time_ms == 0U)
  {
    return false;
  }

  return ((uint32_t)(now_ms - communication_context.command.sample_time_ms) <
          communication_context.command_timeout_ms);
}

/** @brief 判断 MODE 命令本身是否需要立即申请电机使能。 */
static bool Communication_ModeAllowsEnable(uint8_t mode)
{
  switch (mode)
  {
    case COMMUNICATION_MODE_ACTIVE:
    case COMMUNICATION_MODE_DOCK_ASSIST:
      return true;

    default:
      return false;
  }
}

/** @brief 判断 MODE 枚举是否属于协议定义的有效范围。 */
static bool Communication_IsValidMode(uint8_t mode)
{
  switch (mode)
  {
    case COMMUNICATION_MODE_STANDBY:
    case COMMUNICATION_MODE_ACTIVE:
    case COMMUNICATION_MODE_MANUAL:
    case COMMUNICATION_MODE_DOCK_ASSIST:
    case COMMUNICATION_MODE_FAULT_RESET:
    case COMMUNICATION_MODE_ESTOP_ASSERT:
    case COMMUNICATION_MODE_ESTOP_RELEASE:
      return true;

    default:
      return false;
  }
}

/**
 * @brief 将当前速度目标和 motion_armed 状态原子发布到 latest-value mailbox。
 * @note 发布只更新控制任务下一周期读取的快照，不直接操作 PWM。
 */
void Communication_PublishCommand(void)
{
#if (APP_MOTION_OUTPUT_ENABLED == 0U)
  /* 所有通信来源统一经过此处发布，门禁关闭时不得发布 enabled=true。 */
  communication_context.motion_armed = false;
#endif
  communication_context.command.enabled = communication_context.motion_armed;
  (void)ChassisCommandMailbox_Publish(&communication_context.command);
}


/**
 * @brief 解析并发布 ROS 底盘速度命令。
 *
 * payload 单位依次为 mm/s、mrad/s、mm/s^2、mrad/s^2、ms。保留字必须为 0；
 * SOFT_STOP、HOLD_YAW 等 flags 原样交给控制层解释。合法命令刷新通信看门狗，
 * 但电机是否允许运动仍由 motion_armed 与 RobotState 的最终闸门决定。
 */
static bool Communication_HandleTwist(const ChassisProtocolEvent *event,
                                      uint32_t now_ms,
                                      uint8_t *response_status)
{
  int16_t linear_mm_per_s = 0;
  int16_t angular_mrad_per_s = 0;
  int16_t linear_accel_mm_per_s2 = 0;
  int16_t angular_accel_mrad_per_s2 = 0;
  uint16_t ttl_ms = 0U;
  uint8_t twist_flags = 0U;
  uint8_t reserved = 0U;

  if ((event == NULL) || (response_status == NULL))
  {
    return false;
  }

  if (!Communication_ReadI16(&event->frame, 0U, &linear_mm_per_s) ||
      !Communication_ReadI16(&event->frame, 2U, &angular_mrad_per_s) ||
      !Communication_ReadI16(&event->frame, 4U, &linear_accel_mm_per_s2) ||
      !Communication_ReadI16(&event->frame, 6U, &angular_accel_mrad_per_s2) ||
      !Communication_ReadU16(&event->frame, 8U, &ttl_ms) ||
      !Communication_ReadU8(&event->frame, 10U, &twist_flags) ||
      !Communication_ReadU8(&event->frame, 11U, &reserved) ||
      (reserved != 0U))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_LENGTH;
    return false;
  }

  /* 先完整校验 payload，再一次性覆盖 latest-value 命令，避免发布半更新状态。 */
  communication_context.command.sample_time_ms = now_ms;
  communication_context.command.twist.linear_mm_per_s = linear_mm_per_s;
  communication_context.command.twist.angular_mrad_per_s = angular_mrad_per_s;
  communication_context.command.twist.linear_accel_mm_per_s2 =
      linear_accel_mm_per_s2;
  communication_context.command.twist.angular_accel_mrad_per_s2 =
      angular_accel_mrad_per_s2;
  communication_context.command.twist.ttl_ms = ttl_ms;
  communication_context.command.twist.flags = twist_flags;
  RobotState_NotifyCommand(now_ms);
  if ((linear_mm_per_s == 0) && (angular_mrad_per_s == 0))
  {
    /*
     * 零速帧是上位机明确的安全恢复握手：只清除命令超时，不清急停、硬件或
     * 传感器故障。这样超时后的“零速 -> ACTIVE”可恢复，同时非零帧不能
     * 越过故障锁存直接启动电机。
     */
    RobotState_ClearFaults(ROBOT_FAULT_COMMAND_TIMEOUT);
  }
  Communication_PublishCommand();
  Communication_RecordAcceptedCommand(now_ms, event->frame.sequence);

  if (Communication_FrameHasAckRequest(&event->frame))
  {
    if (!Communication_SendAck(event->frame.type, event->frame.sequence,
                              CHASSIS_PROTOCOL_STATUS_OK, 0U))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_INTERNAL;
      return false;
    }
  }

  *response_status = CHASSIS_PROTOCOL_STATUS_OK;
  return true;
}

/**
 * @brief 将归一化摇杆轴或方向键转换成统一的底盘速度命令。
 *
 * CMD_MANUAL_CONTROL 的轴值范围为 -1000..1000，线轴正值表示前进，角轴正值
 * 表示左转；speed_scale=0..1000 连续缩放产品速度上限。方向键和轴值不能同时
 * 使用，避免
 * 上位机状态不同步时产生“看似松杆但仍有按钮速度”的歧义。转换结果不直接
 * 解锁电机。STANDBY 只允许预装零速帧，以满足“先有新鲜命令再使能”的安全
 * 时序；非零输入只能在 MANUAL 模式覆盖 latest-value 速度邮箱。
 */
static bool Communication_HandleManualControl(
    const ChassisProtocolEvent *event,
    uint32_t now_ms,
    uint8_t *response_status)
{
  int16_t linear_axis = 0;
  int16_t angular_axis = 0;
  uint16_t speed_scale = 0U;
  uint16_t ttl_ms = 0U;
  uint8_t manual_flags = 0U;
  uint8_t buttons = 0U;
  uint16_t reserved = 0U;
  int32_t linear_mm_per_s;
  int32_t angular_mrad_per_s;
  bool neutral_command;

  if ((event == NULL) || (response_status == NULL))
  {
    return false;
  }

  if (!Communication_ReadI16(&event->frame, 0U, &linear_axis) ||
      !Communication_ReadI16(&event->frame, 2U, &angular_axis) ||
      !Communication_ReadU16(&event->frame, 4U, &speed_scale) ||
      !Communication_ReadU16(&event->frame, 6U, &ttl_ms) ||
      !Communication_ReadU8(&event->frame, 8U, &manual_flags) ||
      !Communication_ReadU8(&event->frame, 9U, &buttons) ||
      !Communication_ReadU16(&event->frame, 10U, &reserved) ||
      (reserved != 0U))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_LENGTH;
    return false;
  }

  if ((communication_context.current_mode != COMMUNICATION_MODE_MANUAL) &&
      (communication_context.current_mode != COMMUNICATION_MODE_STANDBY))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_STATE;
    return false;
  }

  if ((linear_axis < -CHASSIS_PROTOCOL_MANUAL_AXIS_LIMIT) ||
      (linear_axis > CHASSIS_PROTOCOL_MANUAL_AXIS_LIMIT) ||
      (angular_axis < -CHASSIS_PROTOCOL_MANUAL_AXIS_LIMIT) ||
      (angular_axis > CHASSIS_PROTOCOL_MANUAL_AXIS_LIMIT) ||
      (speed_scale > UINT16_C(1000)) ||
      ((manual_flags & UINT8_C(0xF8)) != 0U) ||
      ((buttons & (uint8_t)~CHASSIS_PROTOCOL_MANUAL_BUTTON_MASK) != 0U))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
    return false;
  }

  if (buttons != 0U)
  {
    /* 方向键允许前进/后退与左转/右转组合，但同一轴不能相互冲突。 */
    if (((buttons & CHASSIS_PROTOCOL_MANUAL_BUTTON_FORWARD) != 0U) &&
        ((buttons & CHASSIS_PROTOCOL_MANUAL_BUTTON_REVERSE) != 0U))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
      return false;
    }
    if (((buttons & CHASSIS_PROTOCOL_MANUAL_BUTTON_LEFT) != 0U) &&
        ((buttons & CHASSIS_PROTOCOL_MANUAL_BUTTON_RIGHT) != 0U))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
      return false;
    }
    if ((linear_axis != 0) || (angular_axis != 0))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
      return false;
    }
    linear_axis = ((buttons & CHASSIS_PROTOCOL_MANUAL_BUTTON_FORWARD) != 0U) ?
        CHASSIS_PROTOCOL_MANUAL_AXIS_LIMIT :
        (((buttons & CHASSIS_PROTOCOL_MANUAL_BUTTON_REVERSE) != 0U) ?
             -CHASSIS_PROTOCOL_MANUAL_AXIS_LIMIT : 0);
    angular_axis = ((buttons & CHASSIS_PROTOCOL_MANUAL_BUTTON_LEFT) != 0U) ?
        CHASSIS_PROTOCOL_MANUAL_AXIS_LIMIT :
        (((buttons & CHASSIS_PROTOCOL_MANUAL_BUTTON_RIGHT) != 0U) ?
             -CHASSIS_PROTOCOL_MANUAL_AXIS_LIMIT : 0);
  }
  else
  {
    /* 中位小抖动必须归零，避免手柄回中后持续产生低速爬行。 */
    if ((linear_axis >= -APP_MANUAL_AXIS_DEADZONE) &&
        (linear_axis <= APP_MANUAL_AXIS_DEADZONE))
    {
      linear_axis = 0;
    }
    if ((angular_axis >= -APP_MANUAL_AXIS_DEADZONE) &&
        (angular_axis <= APP_MANUAL_AXIS_DEADZONE))
    {
      angular_axis = 0;
    }
  }

  linear_mm_per_s = (int32_t)(((int64_t)linear_axis *
                               (int64_t)APP_MAX_LINEAR_MM_PER_S *
                               (int64_t)speed_scale) / 1000000LL);
  angular_mrad_per_s = (int32_t)(((int64_t)angular_axis *
                                  (int64_t)APP_MAX_ANGULAR_MRAD_PER_S *
                                  (int64_t)speed_scale) / 1000000LL);
  neutral_command = (linear_mm_per_s == 0) && (angular_mrad_per_s == 0);

  if ((communication_context.current_mode == COMMUNICATION_MODE_STANDBY) &&
      !neutral_command)
  {
    /* 预使能阶段只接受中立帧，禁止切 MANUAL 时立即恢复预装的非零速度。 */
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_STATE;
    return false;
  }

  /*
   * MANUAL 会话空闲时不保持 RobotState ACTIVE。第一帧非零控制负责重新申请
   * 运动使能；因此松手后无需持续发送零速，也不削弱运动期间的超时保护。
   */
  RobotState_NotifyCommand(now_ms);
  if ((communication_context.current_mode == COMMUNICATION_MODE_MANUAL) &&
      !neutral_command && !communication_context.motion_armed)
  {
#if (APP_MOTION_OUTPUT_ENABLED == 0U)
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_STATE;
    return false;
#else
    if (!RobotState_RequestEnable(now_ms))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_BAD_STATE;
      return false;
    }
    communication_context.motion_armed = true;
#endif
  }

  communication_context.command.sample_time_ms = now_ms;
  communication_context.command.twist.linear_mm_per_s = linear_mm_per_s;
  communication_context.command.twist.angular_mrad_per_s = angular_mrad_per_s;
  communication_context.command.twist.linear_accel_mm_per_s2 = 0;
  communication_context.command.twist.angular_accel_mrad_per_s2 = 0;
  communication_context.command.twist.ttl_ms = ttl_ms;
  communication_context.command.twist.flags = manual_flags;
  if (neutral_command)
  {
    /*
     * 中立帧既是超时恢复握手，也是 MANUAL 松手事务。先发布禁用零目标，
     * 再退出 ACTIVE；current_mode 仍保留 MANUAL，下一次按下可自动重新使能。
     */
    RobotState_ClearFaults(ROBOT_FAULT_COMMAND_TIMEOUT);
    if (communication_context.current_mode == COMMUNICATION_MODE_MANUAL)
    {
      communication_context.motion_armed = false;
    }
  }
  Communication_PublishCommand();
  if (neutral_command &&
      (communication_context.current_mode == COMMUNICATION_MODE_MANUAL))
  {
    RobotState_RequestDisable();
  }
  Communication_RecordAcceptedCommand(now_ms, event->frame.sequence);

  if (Communication_FrameHasAckRequest(&event->frame))
  {
    if (!Communication_SendAck(event->frame.type, event->frame.sequence,
                              CHASSIS_PROTOCOL_STATUS_OK, 0U))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_INTERNAL;
      return false;
    }
  }

  *response_status = CHASSIS_PROTOCOL_STATUS_OK;
  return true;
}

/**
 * @brief 校验并发布升降杆 STOP/UP/DOWN latest-value 命令。
 *
 * UP/DOWN 的 hold_ms=0 使用产品默认值，其余必须位于编译期安全范围。该命令
 * 只刷新升降杆自己的 TTL，不调用 RobotState_NotifyCommand，因此不能意外延长
 * 正在运行的底盘速度命令。ACK detail 回显实际 action/source/hold_ms。
 */
static bool Communication_HandleLiftControl(
    const ChassisProtocolEvent *event,
    uint32_t now_ms,
    uint8_t *response_status)
{
  uint8_t action_raw = 0U;
  uint8_t source = 0U;
  uint16_t hold_ms = 0U;
  LiftActuatorAction action;
  uint32_t ack_detail;

  if ((event == NULL) || (response_status == NULL))
  {
    return false;
  }

  if (!Communication_ReadU8(&event->frame, 0U, &action_raw) ||
      !Communication_ReadU8(&event->frame, 1U, &source) ||
      !Communication_ReadU16(&event->frame, 2U, &hold_ms))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_LENGTH;
    return false;
  }

  if (action_raw > (uint8_t)LIFT_ACTUATOR_ACTION_DOWN)
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
    return false;
  }
  action = (LiftActuatorAction)action_raw;

  if (action == LIFT_ACTUATOR_ACTION_STOP)
  {
    if (hold_ms != 0U)
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
      return false;
    }
  }
  else
  {
    if (hold_ms == 0U)
    {
      hold_ms = APP_LIFT_DEFAULT_HOLD_MS;
    }
    if ((hold_ms < APP_LIFT_MIN_HOLD_MS) ||
        (hold_ms > APP_LIFT_MAX_HOLD_MS))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
      return false;
    }
  }

  if (!LiftActuator_SubmitCommand(action, source, hold_ms, now_ms))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_STATE;
    return false;
  }

  Communication_RecordAcceptedCommand(now_ms, event->frame.sequence);
  ack_detail = (uint32_t)action_raw |
               ((uint32_t)source << 8U) |
               ((uint32_t)hold_ms << 16U);
  if (Communication_FrameHasAckRequest(&event->frame) &&
      !Communication_SendAck(event->frame.type, event->frame.sequence,
                             CHASSIS_PROTOCOL_STATUS_OK, ack_detail))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_INTERNAL;
    return false;
  }

  *response_status = CHASSIS_PROTOCOL_STATUS_OK;
  return true;
}

/**
 * @brief 执行底盘运行模式切换和使能申请。
 *
 * ACTIVE/DOCK_ASSIST 立即申请使能；MANUAL 只建立会话，收到第一帧非零手动
 * 指令时才申请使能。三者切换前都必须已有新鲜速度命令，避免恢复历史速度。
 * FAULT_RESET/ESTOP 路径始终撤销 motion_armed；清故障仅作用于
 * ROBOT_FAULT_CLEARABLE_MASK，不会绕过仍然存在的安全条件。
 */
static bool Communication_HandleMode(const ChassisProtocolEvent *event,
                                     uint32_t now_ms,
                                     uint8_t *response_status)
{
  uint8_t mode = 0U;
  uint8_t source = 0U;
  uint8_t flags = 0U;
  uint8_t reserved = 0U;
  bool clear_faults = false;
  bool request_enable = false;
  bool accepted = false;

  if ((event == NULL) || (response_status == NULL))
  {
    return false;
  }

  if (!Communication_ReadU8(&event->frame, 0U, &mode) ||
      !Communication_ReadU8(&event->frame, 1U, &source) ||
      !Communication_ReadU8(&event->frame, 2U, &flags) ||
      !Communication_ReadU8(&event->frame, 3U, &reserved) ||
      (reserved != 0U))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_LENGTH;
    return false;
  }

  /* 在任何状态修改前完成 MODE 枚举和 flags 保留位校验。 */
  if (!Communication_IsValidMode(mode) || ((flags & UINT8_C(0xF8)) != 0U))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
    return false;
  }

  clear_faults = ((flags & UINT8_C(0x01)) != 0U);
  request_enable = Communication_ModeAllowsEnable(mode);

#if (APP_MOTION_OUTPUT_ENABLED == 0U)
  if (request_enable)
  {
    /* 实板运动验收完成前，ACTIVE 必须在命令层被拒绝，不能仅靠末端清 PWM。 */
    communication_context.motion_armed = false;
    RobotState_RequestDisable();
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_STATE;
    return false;
  }
#endif

  if ((mode == COMMUNICATION_MODE_ACTIVE) ||
      (mode == COMMUNICATION_MODE_MANUAL) ||
      (mode == COMMUNICATION_MODE_DOCK_ASSIST))
  {
    /* 使能前先验证速度命令 TTL，防止“先发速度、很久后再使能”。 */
    if (!Communication_CommandFresh(now_ms))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_BAD_STATE;
      return false;
    }
  }

  if (clear_faults || (mode == COMMUNICATION_MODE_FAULT_RESET))
  {
    RobotState_ClearFaults(ROBOT_FAULT_CLEARABLE_MASK);
  }

  switch (mode)
  {
    case COMMUNICATION_MODE_STANDBY:
      communication_context.motion_armed = false;
      communication_context.current_mode = mode;
      communication_context.current_source = source;
      RobotState_RequestDisable();
      accepted = true;
      break;

    case COMMUNICATION_MODE_ACTIVE:
    case COMMUNICATION_MODE_DOCK_ASSIST:
      if (!RobotState_RequestEnable(now_ms))
      {
        *response_status = CHASSIS_PROTOCOL_STATUS_BAD_STATE;
        return false;
      }
      communication_context.motion_armed = request_enable;
      communication_context.current_mode = mode;
      communication_context.current_source = source;
      accepted = true;
      break;

    case COMMUNICATION_MODE_MANUAL:
      /*
       * 选择 MANUAL 只建立人工控制会话，不在零输入时长期占用 ACTIVE。
       * 后续第一帧非零 MANUAL 控制会申请使能，松手零帧会再次撤销使能。
       */
      communication_context.motion_armed = false;
      communication_context.current_mode = mode;
      communication_context.current_source = source;
      RobotState_RequestDisable();
      accepted = true;
      break;

    case COMMUNICATION_MODE_FAULT_RESET:
      communication_context.motion_armed = false;
      communication_context.current_mode = mode;
      communication_context.current_source = source;
      RobotState_RequestDisable();
      accepted = true;
      break;

    case COMMUNICATION_MODE_ESTOP_ASSERT:
      communication_context.motion_armed = false;
      communication_context.current_mode = mode;
      communication_context.current_source = source;
      /* 覆盖仍在 TTL 内的升降动作，急停解除后不得恢复旧方向。 */
      (void)LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_STOP,
                                       source, 0U, now_ms);
      RobotState_AssertEstop();
      RobotState_RequestDisable();
      accepted = true;
      break;

    case COMMUNICATION_MODE_ESTOP_RELEASE:
      communication_context.motion_armed = false;
      communication_context.current_mode = mode;
      communication_context.current_source = source;
      RobotState_ReleaseEstop();
      RobotState_RequestDisable();
      accepted = true;
      break;

    default:
      *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
      return false;
  }

  if (accepted)
  {
    Communication_PublishCommand();
    Communication_RecordAcceptedCommand(now_ms, event->frame.sequence);
    if (Communication_FrameHasAckRequest(&event->frame))
    {
      if (!Communication_SendAck(event->frame.type, event->frame.sequence,
                                CHASSIS_PROTOCOL_STATUS_OK, 0U))
      {
        *response_status = CHASSIS_PROTOCOL_STATUS_INTERNAL;
        return false;
      }
    }
    *response_status = CHASSIS_PROTOCOL_STATUS_OK;
    return true;
  }

  *response_status = CHASSIS_PROTOCOL_STATUS_BAD_STATE;
  return false;
}

/**
 * @brief 执行急停置位或释放，并强制撤销运动使能。
 *
 * 急停释放只解除 estop 锁存，不自动重新使能；上位机必须重新发送新鲜速度命令
 * 和运行模式命令，旧速度不会恢复。
 */
static bool Communication_HandleEstop(const ChassisProtocolEvent *event,
                                      uint32_t now_ms,
                                      uint8_t *response_status)
{
  uint8_t action = 0U;
  uint8_t source = 0U;
  uint8_t reason = 0U;
  uint8_t reserved = 0U;

  (void)now_ms;
  if ((event == NULL) || (response_status == NULL))
  {
    return false;
  }

  if (!Communication_ReadU8(&event->frame, 0U, &action) ||
      !Communication_ReadU8(&event->frame, 1U, &source) ||
      !Communication_ReadU8(&event->frame, 2U, &reason) ||
      !Communication_ReadU8(&event->frame, 3U, &reserved) ||
      (reserved != 0U))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_LENGTH;
    return false;
  }

  communication_context.motion_armed = false;
  communication_context.current_source = source;

  switch (action)
  {
    case 0U:
      communication_context.current_mode = COMMUNICATION_MODE_ESTOP_ASSERT;
      /* 即使急停与释放都发生在一个 App 周期内，也先作废旧升降动作。 */
      (void)LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_STOP,
                                       source, 0U, now_ms);
      RobotState_AssertEstop();
      RobotState_RequestDisable();
      break;

    case 1U:
      communication_context.current_mode = COMMUNICATION_MODE_ESTOP_RELEASE;
      RobotState_ReleaseEstop();
      RobotState_RequestDisable();
      break;

    default:
      *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
      return false;
  }

  Communication_PublishCommand();
  Communication_RecordAcceptedCommand(now_ms, event->frame.sequence);
  if (Communication_FrameHasAckRequest(&event->frame))
  {
    if (!Communication_SendAck(event->frame.type, event->frame.sequence,
                              CHASSIS_PROTOCOL_STATUS_OK, reason))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_INTERNAL;
      return false;
    }
  }

  *response_status = CHASSIS_PROTOCOL_STATUS_OK;
  return true;
}

/**
 * @brief 接收上位机 Unix 毫秒时间并建立有限有效期的时间同步基准。
 * @note 本接口只更新通信遥测时间基准，不调整 RTOS tick 或 MCU 系统时钟。
 */
static bool Communication_HandleTimeSync(const ChassisProtocolEvent *event,
                                         uint32_t now_ms,
                                         uint8_t *response_status)
{
  uint64_t unix_ms = 0U;

  if ((event == NULL) || (response_status == NULL))
  {
    return false;
  }

  if (!Communication_ReadU64(&event->frame, 0U, &unix_ms))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_LENGTH;
    return false;
  }

  communication_context.last_time_sync_unix_ms = unix_ms;
  communication_context.time_sync_valid = true;
  communication_context.time_sync_valid_until_ms =
      now_ms + COMMUNICATION_TIME_SYNC_VALID_MS;
  Communication_RecordAcceptedCommand(now_ms, event->frame.sequence);

  if (Communication_FrameHasAckRequest(&event->frame))
  {
    if (!Communication_SendAck(event->frame.type, event->frame.sequence,
                              CHASSIS_PROTOCOL_STATUS_OK, 0U))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_INTERNAL;
      return false;
    }
  }

  *response_status = CHASSIS_PROTOCOL_STATUS_OK;
  return true;
}

/**
 * @brief 分发一帧已通过协议层 CRC 和固定长度校验的命令。
 *
 * 除 PARAM_GET 外，运动与状态类命令先执行 8 位序号新旧判断。明确的旧帧不会
 * 覆盖当前命令；若请求 ACK，则返回 BAD_STATE 和当前最新序号，便于上位机诊断。
 * 业务处理失败时按具体 status 返回 NACK；各业务处理器在状态真正生效时记录
 * accepted 序号，调度层不重复维护同一份接受状态。
 */
bool Communication_HandleCommandFrame(const ChassisProtocolEvent *event,
                                              uint32_t now_ms)
{
  uint8_t status = CHASSIS_PROTOCOL_STATUS_INTERNAL;
  CommunicationCommandSequenceState sequence_state =
      COMMUNICATION_COMMAND_SEQUENCE_NEW;

  if ((event == NULL) || !event->frame.known_type)
  {
    return false;
  }

  /* PARAM_GET 是幂等查询，不参与会影响运行状态的命令序号窗口。 */
  if (event->frame.type != CHASSIS_PROTOCOL_CMD_PARAM_GET)
  {
    sequence_state =
        Communication_ClassifyCommandSequence(event->frame.sequence);
  }

  if (sequence_state == COMMUNICATION_COMMAND_SEQUENCE_STALE)
  {
    if (Communication_FrameHasAckRequest(&event->frame))
    {
      (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                   CHASSIS_PROTOCOL_STATUS_BAD_STATE,
                                   communication_context.last_command_frame_valid ?
                                       (uint32_t)communication_context.last_command_frame_seq :
                                       0U);
    }
    return false;
  }

  if (sequence_state == COMMUNICATION_COMMAND_SEQUENCE_DUPLICATE)
  {
    /* 重传只补发应答，不重复业务动作，也不刷新 last_command_frame_ms。 */
    if (Communication_FrameHasAckRequest(&event->frame))
    {
      return Communication_SendAck(event->frame.type, event->frame.sequence,
                                   CHASSIS_PROTOCOL_STATUS_OK, 0U);
    }
    return true;
  }

  switch (event->frame.type)
  {
    case CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST:
      if (!Communication_HandleTwist(event, now_ms, &status))
      {
        if (Communication_FrameHasAckRequest(&event->frame))
        {
          (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                       status, 0U);
        }
        return false;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL:
      if (!Communication_HandleManualControl(event, now_ms, &status))
      {
        if (Communication_FrameHasAckRequest(&event->frame))
        {
          (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                       status, 0U);
        }
        return false;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_LIFT_CONTROL:
      if (!Communication_HandleLiftControl(event, now_ms, &status))
      {
        if (Communication_FrameHasAckRequest(&event->frame))
        {
          (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                       status, 0U);
        }
        return false;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_MODE:
      if (!Communication_HandleMode(event, now_ms, &status))
      {
        if (Communication_FrameHasAckRequest(&event->frame))
        {
          (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                       status, 0U);
        }
        return false;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_ESTOP:
      if (!Communication_HandleEstop(event, now_ms, &status))
      {
        if (Communication_FrameHasAckRequest(&event->frame))
        {
          (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                       status, 0U);
        }
        return false;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_TIME_SYNC:
      if (!Communication_HandleTimeSync(event, now_ms, &status))
      {
        if (Communication_FrameHasAckRequest(&event->frame))
        {
          (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                       status, 0U);
        }
        return false;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_PARAM_GET:
      if (!Communication_HandleParamGet(event, now_ms, &status))
      {
        if (Communication_FrameHasAckRequest(&event->frame) &&
            (status != CHASSIS_PROTOCOL_STATUS_OK))
        {
          (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                       status, 0U);
        }
        return false;
      }
      return true;

    case CHASSIS_PROTOCOL_CMD_PARAM_SET:
      if (!Communication_HandleParamSet(event, now_ms, &status))
      {
        if (Communication_FrameHasAckRequest(&event->frame) &&
            (status != CHASSIS_PROTOCOL_STATUS_OK))
        {
          (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                       status, 0U);
        }
        return false;
      }
      Communication_RecordAcceptedCommand(now_ms, event->frame.sequence);
      if (Communication_FrameHasAckRequest(&event->frame) &&
          (status == CHASSIS_PROTOCOL_STATUS_OK))
      {
        (void)Communication_SendAck(event->frame.type, event->frame.sequence,
                                    CHASSIS_PROTOCOL_STATUS_OK, 0U);
      }
      return true;

    default:
      return false;
  }
}
