#include "chassis_command_mailbox.h"

#include <stdatomic.h>
#include <stddef.h>

static _Atomic uint32_t mailbox_sequence = 0U;
static _Atomic uint32_t mailbox_sample_time_ms = 0U;
static _Atomic bool mailbox_enabled = false;
static _Atomic int32_t mailbox_linear_mm_per_s = 0;
static _Atomic int32_t mailbox_angular_mrad_per_s = 0;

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
  atomic_store_explicit(&mailbox_sequence, sequence + 2U, memory_order_release);
  return true;
}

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

    end_sequence = atomic_load_explicit(&mailbox_sequence, memory_order_acquire);
    if (start_sequence == end_sequence)
    {
      return true;
    }
  }
}

void ChassisCommandMailbox_Reset(void)
{
  atomic_store_explicit(&mailbox_sequence, 0U, memory_order_release);
  atomic_store_explicit(&mailbox_sample_time_ms, 0U, memory_order_relaxed);
  atomic_store_explicit(&mailbox_enabled, false, memory_order_relaxed);
  atomic_store_explicit(&mailbox_linear_mm_per_s, 0, memory_order_relaxed);
  atomic_store_explicit(&mailbox_angular_mrad_per_s, 0, memory_order_relaxed);
}
