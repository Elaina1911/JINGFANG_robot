/**
 * @file dma_ring_cursor.c
 * @brief DMA 环形缓冲区单生产者/单消费者累计游标实现。
 *
 * HAL 回调提供的是一圈内的 DMA 写位置，本模块将其换算为单调递增的
 * produced_total；任务只推进 consumed_total。累计量允许准确识别整圈覆盖，
 * 避免仅比较物理下标时无法区分“空”和“刚好写满一圈”的歧义。
 */
#include "dma_ring_cursor.h"

/** @brief 初始化容量为 2 的幂的环形游标并清零生产、消费累计量。 */
bool DmaRingCursor_Init(DmaRingCursor *cursor, uint16_t capacity)
{
  if ((cursor == NULL) || (capacity == 0U) ||
      ((capacity & (uint16_t)(capacity - 1U)) != 0U))
  {
    return false;
  }

  cursor->capacity = capacity;
  DmaRingCursor_Reset(cursor);
  return true;
}

/** @brief 同时复位生产与消费侧；仅应在 DMA 停止或恢复期间调用。 */
void DmaRingCursor_Reset(DmaRingCursor *cursor)
{
  if (cursor == NULL)
  {
    return;
  }

  atomic_store_explicit(&cursor->produced_total, 0U, memory_order_relaxed);
  cursor->consumed_total = 0U;
  cursor->last_position = 0U;
}

/**
 * @brief 将 HAL 的环内 DMA 位置换算为本次新增字节数并累计 producer。
 * @param position HAL 回调位置，允许等于 capacity，等价于回绕到 0。
 * @param[out] produced_bytes 自上次事件以来 DMA 新写入的字节数。
 */
bool DmaRingCursor_RecordPosition(DmaRingCursor *cursor, uint16_t position,
                                  uint16_t *produced_bytes)
{
  uint16_t normalized_position;
  uint16_t delta;

  if ((cursor == NULL) || (produced_bytes == NULL) ||
      (cursor->capacity == 0U) || (position > cursor->capacity))
  {
    return false;
  }

  normalized_position = (position == cursor->capacity) ? 0U : position;
  /* 写位置变小表示 DMA 已跨过缓冲区末尾。 */
  delta = (normalized_position >= cursor->last_position)
              ? (uint16_t)(normalized_position - cursor->last_position)
              : (uint16_t)(cursor->capacity - cursor->last_position +
                           normalized_position);
  cursor->last_position = normalized_position;
  atomic_fetch_add_explicit(&cursor->produced_total, delta,
                            memory_order_release);
  *produced_bytes = delta;
  return true;
}

/** @brief 返回仍可读取的字节数；发生覆盖时暂钳位到一圈容量。 */
size_t DmaRingCursor_Available(const DmaRingCursor *cursor)
{
  uint32_t available;

  if ((cursor == NULL) || (cursor->capacity == 0U))
  {
    return 0U;
  }

  available = atomic_load_explicit(&cursor->produced_total,
                                   memory_order_acquire) -
              cursor->consumed_total;
  if (available > cursor->capacity)
  {
    available = cursor->capacity;
  }

  return (size_t)available;
}

/**
 * @brief 发生覆盖时推进 consumer，丢弃已经不可能可靠读取的最旧字节。
 * @return 确实发生 overrun 并完成修剪时返回 true。
 */
bool DmaRingCursor_TrimOverrun(DmaRingCursor *cursor,
                               size_t *dropped_bytes)
{
  uint32_t available;
  uint32_t dropped;

  if ((cursor == NULL) || (dropped_bytes == NULL) ||
      (cursor->capacity == 0U))
  {
    return false;
  }

  available = atomic_load_explicit(&cursor->produced_total,
                                   memory_order_acquire) -
              cursor->consumed_total;
  if (available <= cursor->capacity)
  {
    *dropped_bytes = 0U;
    return false;
  }

  dropped = available - cursor->capacity;
  cursor->consumed_total += dropped;
  *dropped_bytes = (size_t)dropped;
  return true;
}

/** @brief 推进消费者累计量；禁止越过当前可读范围。 */
bool DmaRingCursor_Consume(DmaRingCursor *cursor, size_t length)
{
  if ((cursor == NULL) || (length > DmaRingCursor_Available(cursor)))
  {
    return false;
  }

  cursor->consumed_total += (uint32_t)length;
  return true;
}

/** @brief 将消费者相对偏移映射为 DMA 缓冲区物理下标。 */
size_t DmaRingCursor_PhysicalIndex(const DmaRingCursor *cursor,
                                   size_t offset)
{
  if ((cursor == NULL) || (cursor->capacity == 0U))
  {
    return 0U;
  }

  return ((size_t)cursor->consumed_total + offset) &
         ((size_t)cursor->capacity - 1U);
}
