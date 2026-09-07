/**
 * @file robot_state.c
 * @brief 底盘安全状态、故障锁存和运动最终闸门实现。
 *
 * 状态机为 BOOT/ STANDBY/ ACTIVE/ FAULT/ ESTOP。active_faults 与
 * motion_inhibits 使用原子位图，通信、IMU、ToF 和控制任务可并发更新；任何
 * 阻断型故障/禁止位、非 ACTIVE 状态或命令超时都会让 IsMotionAllowed 返回
 * false；建图调试可将 IMU/ToF 配置为仅诊断，不影响其他安全条件。
 */
#include "robot_state.h"

#include <stddef.h>
#include <stdatomic.h>

#if defined(__arm__) || defined(__thumb__)
#include "cmsis_gcc.h"
#endif

/** 原子状态机值，允许通信/传感器/控制任务并发读取。 */
static _Atomic uint32_t state_value = ROBOT_STATE_BOOT;
/** 已锁存故障位图；是否阻止运动由 motion_blocking_faults 策略决定。 */
static _Atomic uint32_t active_faults = ROBOT_FAULT_NONE;
/** 传感器或安全策略设置的运动禁止位图。 */
static _Atomic uint32_t motion_inhibits = ROBOT_MOTION_INHIBIT_NONE;
/** 最近一次有效命令的本地时间戳，单位 ms。 */
static _Atomic uint32_t last_command_ms = 0U;
/** 命令新鲜度超时配置，单位 ms。 */
static _Atomic uint32_t command_timeout_ms = 0U;
/** 是否已经收到过有效命令；与 last_command_ms 配合避免初值误判。 */
static _Atomic bool command_seen = false;
/** 当前会阻断运动并推动状态机进入 FAULT 的故障位。 */
static _Atomic uint32_t motion_blocking_faults = UINT32_MAX;
/** 当前参与最终运动闸门判断的运动禁止位。 */
static _Atomic uint32_t motion_blocking_inhibits = UINT32_MAX;

/**
 * @brief 串行化 active_faults 与 state_value 的复合状态转换。
 *
 * 单独对两个原子变量做 load/store 不能保证故障位图和状态机状态同步；例如
 * 清故障与置故障交错时，可能出现 faults 非零但 state 仍为 STANDBY。所有会
 * 同时访问这两个变量的路径都通过该短临界区更新。当前调用者均为任务上下文，
 * 临界区只包含几个原子读写，不执行 HAL 或阻塞操作。
 *
 * Cortex-M7 正式固件必须先屏蔽中断/任务抢占再进入临界区。不能在单核 RTOS 中
 * 使用普通自旋锁：低优先级持锁任务一旦被高优先级任务抢占，高优先级会永久
 * 自旋，而持锁任务再也得不到运行机会。主机单元测试没有中断，保留 atomic_flag
 * 仅用于维持同样的互斥语义。
 */
#if defined(__arm__) || defined(__thumb__)
/** 进入临界区前的 PRIMASK；本模块禁止锁内递归，故只需保存一层。 */
static uint32_t robot_state_saved_primask;
#else
static atomic_flag robot_state_lock = ATOMIC_FLAG_INIT;
#endif

/** @brief 进入状态转换短临界区；锁内禁止调用会再次进入临界区的公开接口。 */
static void RobotState_Lock(void)
{
#if defined(__arm__) || defined(__thumb__)
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  __DMB();
  robot_state_saved_primask = primask;
#else
  while (atomic_flag_test_and_set_explicit(&robot_state_lock,
                                            memory_order_acquire))
  {
  }
#endif
}

/** @brief 退出状态转换短临界区并恢复调用前的中断屏蔽状态。 */
static void RobotState_Unlock(void)
{
#if defined(__arm__) || defined(__thumb__)
  uint32_t primask = robot_state_saved_primask;

  __DMB();
  if ((primask & UINT32_C(0x1)) == 0U)
  {
    __enable_irq();
  }
#else
  atomic_flag_clear_explicit(&robot_state_lock, memory_order_release);
#endif
}

/** @brief 以 release/acquire 语义判断是否收到过且未超时的最新运动命令。 */
static bool RobotState_IsCommandFresh(uint32_t now_ms)
{
  uint32_t last_command;
  uint32_t timeout;

  if (!atomic_load_explicit(&command_seen, memory_order_acquire))
  {
    return false;
  }

  last_command = atomic_load_explicit(&last_command_ms, memory_order_relaxed);
  timeout = atomic_load_explicit(&command_timeout_ms, memory_order_relaxed);
  {
    int32_t elapsed_ms = (int32_t)(now_ms - last_command);

    /*
     * 任务可在调用者采样 now_ms 后发布更新的命令时间。几毫秒的“未来值”是
     * 正常抢占窗口，应视为 0 ms；uint32_t tick 正常回绕仍由有符号差值处理。
     */
    return (elapsed_ms <= 0) || ((uint32_t)elapsed_ms < timeout);
  }
}

/**
 * @brief 清除故障/禁止/命令历史并进入 STANDBY。
 * @param timeout_ms 命令新鲜度超时，单位 ms，必须非零。
 */
bool RobotState_Init(uint32_t timeout_ms)
{
  if (timeout_ms == 0U)
  {
    return false;
  }

  RobotState_Lock();
  atomic_store(&active_faults, ROBOT_FAULT_NONE);
  atomic_store(&motion_inhibits, ROBOT_MOTION_INHIBIT_NONE);
  /* 每次初始化恢复最保守策略，必须由 App 在服务启动前显式放宽。 */
  atomic_store(&motion_blocking_faults, UINT32_MAX);
  atomic_store(&motion_blocking_inhibits, UINT32_MAX);
  atomic_store(&state_value, ROBOT_STATE_STANDBY);
  RobotState_Unlock();
  atomic_store(&last_command_ms, 0U);
  atomic_store(&command_timeout_ms, timeout_ms);
  atomic_store(&command_seen, false);
  return true;
}

/**
 * @brief 配置可选传感器是否参与状态机和最终 PWM 运动闸门。
 *
 * 仅允许在刚完成 RobotState_Init、仍处于 STANDBY 且尚未收到命令时调用，避免
 * 运行中放宽安全边界。未参与阻断的传感器仍正常采样、报故障并出现在遥测中。
 */
bool RobotState_ConfigureMotionSafety(const RobotMotionSafetyPolicy *policy)
{
  /** 默认阻断全部故障，再按显式策略移除可选传感器位。 */
  uint32_t blocking_faults = UINT32_MAX;
  /** 默认阻断全部禁止位，再按显式策略移除 ToF 相关位。 */
  uint32_t blocking_inhibits = UINT32_MAX;
  /** 是否在允许的初始化窗口内成功提交策略。 */
  bool configured = false;

  if (policy == NULL)
  {
    return false;
  }

  if (!policy->imu_health_blocks_motion)
  {
    blocking_faults &= ~ROBOT_FAULT_IMU_SENSOR;
  }
  if (!policy->obstacle_health_blocks_motion)
  {
    blocking_faults &= ~ROBOT_FAULT_OBSTACLE_SENSOR;
    blocking_inhibits &= ~ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR;
  }
  if (!policy->obstacle_front_blocks_motion)
  {
    blocking_inhibits &= ~ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT;
  }

  RobotState_Lock();
  if (((RobotState)atomic_load(&state_value) == ROBOT_STATE_STANDBY) &&
      (atomic_load(&active_faults) == ROBOT_FAULT_NONE) &&
      !atomic_load(&command_seen))
  {
    atomic_store(&motion_blocking_faults, blocking_faults);
    atomic_store(&motion_blocking_inhibits, blocking_inhibits);
    configured = true;
  }
  RobotState_Unlock();
  return configured;
}

/** @brief 原子更新后续命令新鲜度判断使用的超时毫秒数。 */
bool RobotState_SetCommandTimeout(uint32_t timeout_ms)
{
  if (timeout_ms == 0U)
  {
    return false;
  }

  atomic_store(&command_timeout_ms, timeout_ms);
  return true;
}

/** @brief 读取当前命令超时毫秒数。 */
uint32_t RobotState_GetCommandTimeout(void)
{
  return atomic_load(&command_timeout_ms);
}

/**
 * @brief 周期检查 ACTIVE 状态的命令新鲜度，超时则锁存 COMMAND_TIMEOUT 故障。
 * @note 不在这里直接改 PWM；电机输出通过 IsMotionAllowed 看到故障后停车。
 */
void RobotState_Update(uint32_t now_ms)
{
  RobotState current_state;

  RobotState_Lock();
  current_state = (RobotState)atomic_load(&state_value);
  RobotState_Unlock();

  if (current_state != ROBOT_STATE_ACTIVE)
  {
    return;
  }

  if (!RobotState_IsCommandFresh(now_ms))
  {
    RobotState_RaiseFault(ROBOT_FAULT_COMMAND_TIMEOUT);
  }
}

/** @brief 发布一条新鲜命令的时间戳，先写时间再 release 发布 command_seen。 */
void RobotState_NotifyCommand(uint32_t now_ms)
{
  atomic_store_explicit(&last_command_ms, now_ms, memory_order_relaxed);
  atomic_store_explicit(&command_seen, true, memory_order_release);
}

/**
 * @brief 在无阻断型故障/禁止且命令新鲜时将 STANDBY 切换到 ACTIVE。
 * @return 条件满足且没有并发状态抢先改变时返回 true。
 */
bool RobotState_RequestEnable(uint32_t now_ms)
{
  bool enabled = false;

  RobotState_Lock();
  if (!RobotState_IsCommandFresh(now_ms))
  {
    atomic_fetch_or(&active_faults, ROBOT_FAULT_COMMAND_TIMEOUT);
    if (atomic_load(&state_value) != ROBOT_STATE_ESTOP)
    {
      atomic_store(&state_value, ROBOT_STATE_FAULT);
    }
  }
  else if (((atomic_load(&active_faults) &
             atomic_load(&motion_blocking_faults)) == ROBOT_FAULT_NONE) &&
           ((atomic_load(&motion_inhibits) &
             atomic_load(&motion_blocking_inhibits)) ==
            ROBOT_MOTION_INHIBIT_NONE) &&
           ((RobotState)atomic_load(&state_value) == ROBOT_STATE_STANDBY))
  {
    atomic_store(&state_value, ROBOT_STATE_ACTIVE);
    enabled = true;
  }
  RobotState_Unlock();
  return enabled;
}

/** @brief 撤销 ACTIVE；根据 ESTOP/其他故障选择 ESTOP、FAULT 或 STANDBY。 */
void RobotState_RequestDisable(void)
{
  uint32_t faults;
  RobotState next_state;

  RobotState_Lock();
  faults = atomic_load(&active_faults) & atomic_load(&motion_blocking_faults);
  if ((faults & ROBOT_FAULT_ESTOP) != 0U)
  {
    next_state = ROBOT_STATE_ESTOP;
  }
  else
  {
    next_state = (faults == ROBOT_FAULT_NONE)
                   ? ROBOT_STATE_STANDBY
                   : ROBOT_STATE_FAULT;
  }
  atomic_store(&state_value, (uint32_t)next_state);
  RobotState_Unlock();
}

/**
 * @brief 原子置位故障；ESTOP 或其他阻断型故障才推进状态。
 * @note 故障只增不减，清除必须走显式 ClearFaults/故障复位命令。
 */
void RobotState_RaiseFault(RobotFaultMask faults)
{
  /** 置位后仍属于运动阻断范围的故障集合。 */
  uint32_t blocking_faults;

  if (faults == ROBOT_FAULT_NONE)
  {
    return;
  }

  RobotState_Lock();
  atomic_fetch_or(&active_faults, faults);
  blocking_faults =
    atomic_load(&active_faults) & atomic_load(&motion_blocking_faults);
  if ((blocking_faults & ROBOT_FAULT_ESTOP) != 0U)
  {
    atomic_store(&state_value, ROBOT_STATE_ESTOP);
  }
  else if ((blocking_faults != ROBOT_FAULT_NONE) &&
           ((RobotState)atomic_load(&state_value) != ROBOT_STATE_ESTOP))
  {
    atomic_store(&state_value, ROBOT_STATE_FAULT);
  }
  RobotState_Unlock();
}

/**
 * @brief 清除指定故障位并按剩余位重新计算状态。
 * @note 未清除的 ESTOP 或其他阻断型故障保持 ESTOP/FAULT；阻断型故障全部
 *       清除时只有当前已处于 FAULT/ESTOP 才回 STANDBY，ACTIVE/STANDBY
 *       不受健康回调影响。仅诊断故障不参与状态转换。
 */
void RobotState_ClearFaults(RobotFaultMask faults)
{
  uint32_t remaining_faults;

  if (faults == ROBOT_FAULT_NONE)
  {
    return;
  }

  RobotState_Lock();
  atomic_fetch_and(&active_faults, ~faults);
  remaining_faults =
    atomic_load(&active_faults) & atomic_load(&motion_blocking_faults);
  if ((remaining_faults & ROBOT_FAULT_ESTOP) != 0U)
  {
    atomic_store(&state_value, ROBOT_STATE_ESTOP);
    RobotState_Unlock();
    return;
  }
  if (remaining_faults != ROBOT_FAULT_NONE)
  {
    atomic_store(&state_value, ROBOT_STATE_FAULT);
    RobotState_Unlock();
    return;
  }

  /* 清除一个本来就不存在的故障不能打断 ACTIVE；只有故障态才回 STANDBY。 */
  uint32_t current_state = atomic_load(&state_value);
  if ((current_state == ROBOT_STATE_FAULT) ||
      (current_state == ROBOT_STATE_ESTOP))
  {
    atomic_store(&state_value, ROBOT_STATE_STANDBY);
  }
  RobotState_Unlock();
}

/** @brief 锁存 ESTOP 故障并立即使状态进入 ESTOP。 */
void RobotState_AssertEstop(void)
{
  RobotState_RaiseFault(ROBOT_FAULT_ESTOP);
}

/**
 * @brief 清除 ESTOP 位，但不自动进入 ACTIVE 或恢复旧速度命令。
 */
void RobotState_ReleaseEstop(void)
{
  RobotState_ClearFaults(ROBOT_FAULT_ESTOP);
}

/** @brief 原子设置或清除 ToF/IMU/调度等运动禁止位。 */
void RobotState_SetMotionInhibit(RobotMotionInhibitMask inhibits,
                                 bool active)
{
  if (inhibits == ROBOT_MOTION_INHIBIT_NONE)
  {
    return;
  }

  RobotState_Lock();
  if (active)
  {
    atomic_fetch_or(&motion_inhibits, inhibits);
  }
  else
  {
    atomic_fetch_and(&motion_inhibits, ~inhibits);
  }
  RobotState_Unlock();
}

/**
 * @brief 计算电机输出前的最终运动闸门。
 *
 * 必须同时满足 ACTIVE、无阻断型故障、无阻断型禁止位且命令未超时；配置为仅
 * 诊断的可选传感器故障不影响输出，其余条件失败时调用者必须安全停止。
 */
bool RobotState_IsMotionAllowed(uint32_t now_ms)
{
  bool allowed;

  RobotState_Lock();
  allowed = ((RobotState)atomic_load(&state_value) == ROBOT_STATE_ACTIVE) &&
            ((atomic_load(&active_faults) &
              atomic_load(&motion_blocking_faults)) == ROBOT_FAULT_NONE) &&
            ((atomic_load(&motion_inhibits) &
              atomic_load(&motion_blocking_inhibits)) ==
             ROBOT_MOTION_INHIBIT_NONE) &&
            RobotState_IsCommandFresh(now_ms);
  RobotState_Unlock();
  return allowed;
}

/** @brief 原子读取状态、故障、禁止位和 motion_allowed 组成的诊断快照。 */
RobotStateSnapshot RobotState_GetSnapshot(uint32_t now_ms)
{
  RobotStateSnapshot snapshot;

  RobotState_Lock();
  snapshot.state = (RobotState)atomic_load(&state_value);
  snapshot.active_faults = atomic_load(&active_faults);
  snapshot.motion_inhibits = atomic_load(&motion_inhibits);
  snapshot.last_command_ms = atomic_load(&last_command_ms);
  snapshot.command_seen = atomic_load(&command_seen);
  snapshot.motion_allowed =
    (snapshot.state == ROBOT_STATE_ACTIVE) &&
    ((snapshot.active_faults & atomic_load(&motion_blocking_faults)) ==
     ROBOT_FAULT_NONE) &&
    ((snapshot.motion_inhibits & atomic_load(&motion_blocking_inhibits)) ==
     ROBOT_MOTION_INHIBIT_NONE) &&
    RobotState_IsCommandFresh(now_ms);
  snapshot.estop_latched =
    (snapshot.active_faults & ROBOT_FAULT_ESTOP) != 0U;
  RobotState_Unlock();
  return snapshot;
}
