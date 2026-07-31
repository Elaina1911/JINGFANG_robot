/**
 * @file chassis_command_mailbox.c
 * @brief 通信任务到控制任务的 latest-value 命令邮箱。
 *
 * 发布者用奇数/偶数 sequence 实现轻量 seqlock：奇数表示字段正在写入，偶数
 * 表示一份可读快照。读取者发现首尾 sequence 不一致就重试，因此不会拼出半条
 * 速度命令；邮箱只保留最新命令，不积压历史队列。
 */
#include "chassis_command_mailbox.h"

#include <stdatomic.h>
#include <stddef.h>

static _Atomic uint32_t mailbox_sequence = 0U;
static _Atomic uint32_t mailbox_sample_time_ms = 0U;
static _Atomic bool mailbox_enabled = false;
static _Atomic int32_t mailbox_linear_mm_per_s = 0;
static _Atomic int32_t mailbox_angular_mrad_per_s = 0;
static _Atomic int32_t mailbox_linear_accel_mm_per_s2 = 0;
static _Atomic int32_t mailbox_angular_accel_mrad_per_s2 = 0;
static _Atomic uint32_t mailbox_ttl_ms = 0U;
static _Atomic uint32_t mailbox_flags = 0U;

/**
 * @brief 以 seqlock 事务发布一条完整底盘命令。
 * @note sequence 先变奇数、字段写完后再变为下一个偶数，控制任务不会读到半更新结构。
 */
bool ChassisCommandMailbox_Publish(const ChassisCommand *command)
{
  uint32_t sequence;

  if (command == NULL)
  {
    return false;
  }

  sequence = atomic_load_explicit(&mailbox_sequence, memory_order_relaxed);
  atomic_store_explicit(&mailbox_sequence, sequence + 1U, memory_order_release);
  atomic_store_explicit(&mailbox_sample_time_ms, command->sample_time_ms,
                        memory_order_relaxed);
  atomic_store_explicit(&mailbox_enabled, command->enabled, memory_order_relaxed);
  atomic_store_explicit(&mailbox_linear_mm_per_s,
                        command->twist.linear_mm_per_s,
                        memory_order_relaxed);
  atomic_store_explicit(&mailbox_angular_mrad_per_s,
                        command->twist.angular_mrad_per_s,
                        memory_order_relaxed);
  atomic_store_explicit(&mailbox_linear_accel_mm_per_s2,
                        command->twist.linear_accel_mm_per_s2,
                        memory_order_relaxed);
  atomic_store_explicit(&mailbox_angular_accel_mrad_per_s2,
                        command->twist.angular_accel_mrad_per_s2,
                        memory_order_relaxed);
  atomic_store_explicit(&mailbox_ttl_ms, command->twist.ttl_ms,
                        memory_order_relaxed);
  atomic_store_explicit(&mailbox_flags, command->twist.flags,
                        memory_order_relaxed);
  atomic_store_explicit(&mailbox_sequence, sequence + 2U, memory_order_release);
  return true;
}

/**
 * @brief 读取一份内部一致的最新命令快照。
 * @note 若通信任务正在发布则忙等重试；该函数不阻塞等待“新命令”到达。
 */
bool ChassisCommandMailbox_Read(ChassisCommandSnapshot *snapshot)
{
  uint32_t start_sequence;
  uint32_t end_sequence;

  if (snapshot == NULL)
  {
    return false;
  }

  for (;;)
  {
    start_sequence = atomic_load_explicit(&mailbox_sequence,
                                          memory_order_acquire);
    if ((start_sequence & 1U) != 0U)
    {
      continue;
    }

    snapshot->sequence = start_sequence;
    snapshot->command.sample_time_ms = atomic_load_explicit(
        &mailbox_sample_time_ms, memory_order_relaxed);
    snapshot->command.enabled = atomic_load_explicit(&mailbox_enabled,
                                                     memory_order_relaxed);
    snapshot->command.twist.linear_mm_per_s = atomic_load_explicit(
        &mailbox_linear_mm_per_s, memory_order_relaxed);
    snapshot->command.twist.angular_mrad_per_s = atomic_load_explicit(
        &mailbox_angular_mrad_per_s, memory_order_relaxed);
    snapshot->command.twist.linear_accel_mm_per_s2 = atomic_load_explicit(
        &mailbox_linear_accel_mm_per_s2, memory_order_relaxed);
    snapshot->command.twist.angular_accel_mrad_per_s2 = atomic_load_explicit(
        &mailbox_angular_accel_mrad_per_s2, memory_order_relaxed);
    snapshot->command.twist.ttl_ms = (uint16_t)atomic_load_explicit(
        &mailbox_ttl_ms, memory_order_relaxed);
    snapshot->command.twist.flags = (uint8_t)atomic_load_explicit(
        &mailbox_flags, memory_order_relaxed);

    end_sequence = atomic_load_explicit(&mailbox_sequence, memory_order_acquire);
    if (start_sequence == end_sequence)
    {
      return true;
    }
  }
}

/** @brief 清零命令字段和 seqlock，恢复为禁用零速度。 */
void ChassisCommandMailbox_Reset(void)
{
  atomic_store_explicit(&mailbox_sequence, 0U, memory_order_release);
  atomic_store_explicit(&mailbox_sample_time_ms, 0U, memory_order_relaxed);
  atomic_store_explicit(&mailbox_enabled, false, memory_order_relaxed);
  atomic_store_explicit(&mailbox_linear_mm_per_s, 0, memory_order_relaxed);
  atomic_store_explicit(&mailbox_angular_mrad_per_s, 0, memory_order_relaxed);
  atomic_store_explicit(&mailbox_linear_accel_mm_per_s2, 0, memory_order_relaxed);
  atomic_store_explicit(&mailbox_angular_accel_mrad_per_s2, 0, memory_order_relaxed);
  atomic_store_explicit(&mailbox_ttl_ms, 0U, memory_order_relaxed);
  atomic_store_explicit(&mailbox_flags, 0U, memory_order_relaxed);
}
