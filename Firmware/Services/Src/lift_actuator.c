/**
 * @file lift_actuator.c
 * @brief 升降杆 latest-value 命令与非阻塞安全状态机实现。
 */
#include "lift_actuator.h"

#include <stddef.h>
#include <stdatomic.h>

#include "lift_board.h"

/** @brief 无锁命令快照最多重试次数；单写者临界区仅包含三个原子写。 */
#define LIFT_ACTUATOR_SNAPSHOT_RETRIES 8U

/** @brief request_word 中动作、来源和有效期的位布局。 */
#define LIFT_ACTUATOR_ACTION_SHIFT 0U
#define LIFT_ACTUATOR_SOURCE_SHIFT 8U
#define LIFT_ACTUATOR_HOLD_SHIFT   16U

/** @brief state_word 中实际动作和状态标志的位布局。 */
#define LIFT_ACTUATOR_STATE_ACTION_SHIFT 0U
#define LIFT_ACTUATOR_STATE_FLAGS_SHIFT  8U

/** @brief 命令发布版本；奇数表示通信任务正在更新。 */
static _Atomic uint32_t lift_command_version;
/** @brief 打包后的 requested_action/source/hold_ms。 */
static _Atomic uint32_t lift_request_word;
/** @brief 与 request_word 同一版本对应的本地接收时间。 */
static _Atomic uint32_t lift_command_time_ms;
/** @brief App 发布的 actual_action/status_flags 原子快照。 */
static _Atomic uint32_t lift_state_word;
/** @brief 只有 App 周期写入的当前 DRV3 实际动作。 */
static LiftActuatorAction lift_actual_action;
/** @brief 被急停/关键故障作废的命令版本，解除安全条件后不得自动恢复。 */
static uint32_t lift_cancelled_command_version;
/** @brief 初始化后保持不变，通信任务可安全只读。 */
static bool lift_initialized;

/** @brief 将命令字段压入一个 32 位原子字。 */
static uint32_t LiftActuator_PackRequest(LiftActuatorAction action,
                                         uint8_t source,
                                         uint16_t hold_ms)
{
  return ((uint32_t)action << LIFT_ACTUATOR_ACTION_SHIFT) |
         ((uint32_t)source << LIFT_ACTUATOR_SOURCE_SHIFT) |
         ((uint32_t)hold_ms << LIFT_ACTUATOR_HOLD_SHIFT);
}

/** @brief 发布 App 侧实际动作和诊断状态，供通信任务无锁读取。 */
static void LiftActuator_PublishState(LiftActuatorAction action,
                                      uint8_t flags)
{
  uint32_t state_word =
      ((uint32_t)action << LIFT_ACTUATOR_STATE_ACTION_SHIFT) |
      ((uint32_t)flags << LIFT_ACTUATOR_STATE_FLAGS_SHIFT);

  atomic_store_explicit(&lift_state_word, state_word, memory_order_release);
}

/**
 * @brief 读取通信任务发布的命令一致性快照。
 * @return 读取成功时返回 true；连续遇到写入竞争时返回 false，App 本周期安全停止。
 */
static bool LiftActuator_ReadRequest(uint32_t *request_word,
                                     uint32_t *command_time_ms,
                                     bool *command_seen,
                                     uint32_t *command_version)
{
  if ((request_word == NULL) || (command_time_ms == NULL) ||
      (command_seen == NULL) || (command_version == NULL))
  {
    return false;
  }

  for (uint32_t retry = 0U; retry < LIFT_ACTUATOR_SNAPSHOT_RETRIES; ++retry)
  {
    uint32_t version_before = atomic_load_explicit(&lift_command_version,
                                                    memory_order_acquire);
    uint32_t word;
    uint32_t time_ms;
    uint32_t version_after;

    if ((version_before & 1U) != 0U)
    {
      continue;
    }

    word = atomic_load_explicit(&lift_request_word, memory_order_relaxed);
    time_ms = atomic_load_explicit(&lift_command_time_ms, memory_order_relaxed);
    version_after = atomic_load_explicit(&lift_command_version,
                                         memory_order_acquire);
    if (version_before == version_after)
    {
      *request_word = word;
      *command_time_ms = time_ms;
      *command_seen = (version_after != 0U);
      *command_version = version_after;
      return true;
    }
  }

  return false;
}

/** @brief 初始化命令邮箱、状态快照和 DRV3 双低输出。 */
bool LiftActuator_Init(void)
{
  lift_initialized = false;
  lift_actual_action = LIFT_ACTUATOR_ACTION_STOP;
  lift_cancelled_command_version = 0U;
  atomic_store_explicit(&lift_command_version, 0U, memory_order_relaxed);
  atomic_store_explicit(&lift_request_word,
                        LiftActuator_PackRequest(LIFT_ACTUATOR_ACTION_STOP,
                                                0U, 0U),
                        memory_order_relaxed);
  atomic_store_explicit(&lift_command_time_ms, 0U, memory_order_relaxed);
  atomic_store_explicit(&lift_state_word, 0U, memory_order_relaxed);

  if (!LiftBoard_Init())
  {
    LiftBoard_EmergencyStop();
    LiftActuator_PublishState(LIFT_ACTUATOR_ACTION_STOP,
                              LIFT_ACTUATOR_STATUS_DRIVER_ERROR);
    return false;
  }

  lift_initialized = true;
  LiftActuator_PublishState(LIFT_ACTUATOR_ACTION_STOP,
                            LIFT_ACTUATOR_STATUS_INITIALIZED);
  return true;
}

/** @brief 通过奇偶版本发布一条完整命令，避免 App 读到混合字段。 */
bool LiftActuator_SubmitCommand(LiftActuatorAction action,
                                uint8_t source,
                                uint16_t hold_ms,
                                uint32_t now_ms)
{
  uint32_t version;

  if (!lift_initialized || (action > LIFT_ACTUATOR_ACTION_DOWN) ||
      ((action == LIFT_ACTUATOR_ACTION_STOP) && (hold_ms != 0U)) ||
      ((action != LIFT_ACTUATOR_ACTION_STOP) && (hold_ms == 0U)))
  {
    return false;
  }

  version = atomic_load_explicit(&lift_command_version, memory_order_relaxed);
  atomic_store_explicit(&lift_command_version, version + 1U,
                        memory_order_release);
  atomic_store_explicit(&lift_request_word,
                        LiftActuator_PackRequest(action, source, hold_ms),
                        memory_order_relaxed);
  atomic_store_explicit(&lift_command_time_ms, now_ms, memory_order_relaxed);
  atomic_store_explicit(&lift_command_version, version + 2U,
                        memory_order_release);
  return true;
}

/** @brief 应用安全停机、TTL 和跨周期换向死区。 */
void LiftActuator_Update(uint32_t now_ms, bool safety_stop)
{
  uint32_t request_word = 0U;
  uint32_t command_time_ms = 0U;
  uint16_t hold_ms;
  uint8_t flags = LIFT_ACTUATOR_STATUS_INITIALIZED;
  bool command_seen = false;
  uint32_t command_version = 0U;
  LiftActuatorAction requested_action;
  LiftActuatorAction desired_action = LIFT_ACTUATOR_ACTION_STOP;

  if (!lift_initialized)
  {
    LiftBoard_EmergencyStop();
    return;
  }

  if (!LiftActuator_ReadRequest(&request_word, &command_time_ms,
                                &command_seen, &command_version))
  {
    LiftBoard_EmergencyStop();
    lift_actual_action = LIFT_ACTUATOR_ACTION_STOP;
    LiftActuator_PublishState(lift_actual_action,
                              flags | LIFT_ACTUATOR_STATUS_MAILBOX_ERROR);
    return;
  }

  requested_action = (LiftActuatorAction)(
      (request_word >> LIFT_ACTUATOR_ACTION_SHIFT) & UINT32_C(0xFF));
  hold_ms = (uint16_t)(request_word >> LIFT_ACTUATOR_HOLD_SHIFT);
  if (command_seen)
  {
    flags |= LIFT_ACTUATOR_STATUS_COMMAND_SEEN;
  }

  if (safety_stop)
  {
    /* 作废当前版本，安全条件解除后也必须收到新命令才能再次运动。 */
    lift_cancelled_command_version = command_version;
    flags |= LIFT_ACTUATOR_STATUS_SAFETY_STOP;
  }
  else if (command_seen &&
           (command_version == lift_cancelled_command_version))
  {
    flags |= LIFT_ACTUATOR_STATUS_SAFETY_STOP;
  }
  else if ((requested_action == LIFT_ACTUATOR_ACTION_UP) ||
           (requested_action == LIFT_ACTUATOR_ACTION_DOWN))
  {
    if ((uint32_t)(now_ms - command_time_ms) < (uint32_t)hold_ms)
    {
      desired_action = requested_action;
      flags |= LIFT_ACTUATOR_STATUS_COMMAND_FRESH;
    }
    else
    {
      flags |= LIFT_ACTUATOR_STATUS_TIMEOUT_STOP;
    }
  }

  /* UP<->DOWN 必须先完整保持一个 App 周期的双低，再在下一周期反向。 */
  if ((lift_actual_action != LIFT_ACTUATOR_ACTION_STOP) &&
      (desired_action != LIFT_ACTUATOR_ACTION_STOP) &&
      (lift_actual_action != desired_action))
  {
    if (!LiftBoard_SetAction(LIFT_BOARD_ACTION_STOP))
    {
      lift_cancelled_command_version = command_version;
      flags |= LIFT_ACTUATOR_STATUS_DRIVER_ERROR;
    }
    lift_actual_action = LIFT_ACTUATOR_ACTION_STOP;
    LiftActuator_PublishState(lift_actual_action, flags);
    return;
  }

  if (desired_action != lift_actual_action)
  {
    LiftBoardAction board_action = LIFT_BOARD_ACTION_STOP;

    if (desired_action == LIFT_ACTUATOR_ACTION_UP)
    {
      board_action = LIFT_BOARD_ACTION_UP;
    }
    else if (desired_action == LIFT_ACTUATOR_ACTION_DOWN)
    {
      board_action = LIFT_BOARD_ACTION_DOWN;
    }

    if (!LiftBoard_SetAction(board_action))
    {
      LiftBoard_EmergencyStop();
      desired_action = LIFT_ACTUATOR_ACTION_STOP;
      lift_cancelled_command_version = command_version;
      flags |= LIFT_ACTUATOR_STATUS_DRIVER_ERROR;
    }
    lift_actual_action = desired_action;
  }

  LiftActuator_PublishState(lift_actual_action, flags);
}

/** @brief 合并请求邮箱与 App 状态字，生成遥测快照。 */
bool LiftActuator_GetSnapshot(uint32_t now_ms,
                              LiftActuatorSnapshot *snapshot)
{
  uint32_t request_word;
  uint32_t command_time_ms;
  uint32_t state_word;
  uint32_t command_version;
  bool command_seen;

  if ((snapshot == NULL) ||
      !LiftActuator_ReadRequest(&request_word, &command_time_ms,
                                &command_seen, &command_version))
  {
    return false;
  }

  state_word = atomic_load_explicit(&lift_state_word, memory_order_acquire);
  (void)command_version;
  snapshot->actual_action = (LiftActuatorAction)(
      (state_word >> LIFT_ACTUATOR_STATE_ACTION_SHIFT) & UINT32_C(0xFF));
  snapshot->requested_action = (LiftActuatorAction)(
      (request_word >> LIFT_ACTUATOR_ACTION_SHIFT) & UINT32_C(0xFF));
  snapshot->source = (uint8_t)(request_word >> LIFT_ACTUATOR_SOURCE_SHIFT);
  snapshot->status_flags = (uint8_t)(state_word >>
                                      LIFT_ACTUATOR_STATE_FLAGS_SHIFT);
  snapshot->hold_ms = (uint16_t)(request_word >> LIFT_ACTUATOR_HOLD_SHIFT);
  snapshot->command_time_ms = command_time_ms;
  snapshot->command_age_ms = command_seen ?
      (uint32_t)(now_ms - command_time_ms) : UINT32_MAX;
  return true;
}
