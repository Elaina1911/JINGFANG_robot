/**
 * @file motor_diagnostic.c
 * @brief 电机诊断 latest-value 原子快照实现。
 */
#include "motor_diagnostic.h"

#include <stdatomic.h>
#include <stddef.h>

/** @brief 快照字段全部使用原子对象，避免 seqlock 下普通字段并发访问的数据竞争。 */
static _Atomic uint32_t diagnostic_version;
static _Atomic uint32_t diagnostic_sample_time_ms;
static _Atomic int32_t diagnostic_target_mrpm[2];
static _Atomic int32_t diagnostic_measured_mrpm[2];
static _Atomic int16_t diagnostic_controller_duty[2];
static _Atomic int16_t diagnostic_accepted_duty[2];
static _Atomic uint16_t diagnostic_status_flags;

void MotorDiagnostic_Reset(void)
{
  atomic_store_explicit(&diagnostic_version, 0U, memory_order_seq_cst);
  atomic_store_explicit(&diagnostic_sample_time_ms, 0U, memory_order_seq_cst);
  atomic_store_explicit(&diagnostic_status_flags, 0U, memory_order_seq_cst);
  for (size_t index = 0U; index < 2U; ++index)
  {
    atomic_store_explicit(&diagnostic_target_mrpm[index], 0, memory_order_seq_cst);
    atomic_store_explicit(&diagnostic_measured_mrpm[index], 0, memory_order_seq_cst);
    atomic_store_explicit(&diagnostic_controller_duty[index], 0, memory_order_seq_cst);
    atomic_store_explicit(&diagnostic_accepted_duty[index], 0, memory_order_seq_cst);
  }
}

void MotorDiagnostic_Publish(const MotorDiagnosticSnapshot *snapshot)
{
  uint32_t version;

  if (snapshot == NULL)
  {
    return;
  }

  version = atomic_load_explicit(&diagnostic_version, memory_order_seq_cst);
  if ((version & 1U) != 0U)
  {
    ++version;
  }
  atomic_store_explicit(&diagnostic_version, version + 1U, memory_order_seq_cst);
  atomic_store_explicit(&diagnostic_sample_time_ms, snapshot->sample_time_ms,
                        memory_order_seq_cst);
  for (size_t index = 0U; index < 2U; ++index)
  {
    atomic_store_explicit(&diagnostic_target_mrpm[index], snapshot->target_mrpm[index],
                          memory_order_seq_cst);
    atomic_store_explicit(&diagnostic_measured_mrpm[index], snapshot->measured_mrpm[index],
                          memory_order_seq_cst);
    atomic_store_explicit(&diagnostic_controller_duty[index], snapshot->controller_duty[index],
                          memory_order_seq_cst);
    atomic_store_explicit(&diagnostic_accepted_duty[index], snapshot->accepted_duty[index],
                          memory_order_seq_cst);
  }
  atomic_store_explicit(&diagnostic_status_flags, snapshot->status_flags,
                        memory_order_seq_cst);
  atomic_store_explicit(&diagnostic_version, version + 2U, memory_order_seq_cst);
}

bool MotorDiagnostic_GetSnapshot(MotorDiagnosticSnapshot *snapshot)
{
  if (snapshot == NULL)
  {
    return false;
  }

  for (uint32_t attempt = 0U; attempt < 3U; ++attempt)
  {
    uint32_t before = atomic_load_explicit(&diagnostic_version,
                                           memory_order_seq_cst);
    if ((before == 0U) || ((before & 1U) != 0U))
    {
      continue;
    }

    snapshot->sample_time_ms = atomic_load_explicit(&diagnostic_sample_time_ms,
                                                     memory_order_seq_cst);
    for (size_t index = 0U; index < 2U; ++index)
    {
      snapshot->target_mrpm[index] = atomic_load_explicit(
          &diagnostic_target_mrpm[index], memory_order_seq_cst);
      snapshot->measured_mrpm[index] = atomic_load_explicit(
          &diagnostic_measured_mrpm[index], memory_order_seq_cst);
      snapshot->controller_duty[index] = atomic_load_explicit(
          &diagnostic_controller_duty[index], memory_order_seq_cst);
      snapshot->accepted_duty[index] = atomic_load_explicit(
          &diagnostic_accepted_duty[index], memory_order_seq_cst);
    }
    snapshot->status_flags = atomic_load_explicit(&diagnostic_status_flags,
                                                   memory_order_seq_cst);
    if (before == atomic_load_explicit(&diagnostic_version, memory_order_seq_cst))
    {
      return true;
    }
  }

  return false;
}

