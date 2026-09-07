/**
 * @file dma_ring_cursor.h
 * @brief DMA circular 缓冲区的累计生产/消费游标接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef DMA_RING_CURSOR_H
#define DMA_RING_CURSOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdatomic.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /** ISR 累计写入字节数；通过内存屏障发布给消费任务。 */
  _Atomic uint32_t produced_total;
  /** 任务累计消费字节数。 */
  uint32_t consumed_total;
  /** 上一次 HAL 回调提供的环内 DMA 写位置。 */
  uint16_t last_position;
  /** DMA 缓冲区容量，必须是 2 的幂。 */
  uint16_t capacity;
} DmaRingCursor;

/** @brief 初始化并清零环形游标。 */
bool DmaRingCursor_Init(DmaRingCursor *cursor, uint16_t capacity);
/** @brief 在 DMA 停止状态下复位全部累计量。 */
void DmaRingCursor_Reset(DmaRingCursor *cursor);
/** @brief 记录新的 DMA 环内位置并返回本次新增字节数。 */
bool DmaRingCursor_RecordPosition(DmaRingCursor *cursor, uint16_t position,
                                  uint16_t *produced_bytes);
/** @brief 获取当前可读字节数。 */
size_t DmaRingCursor_Available(const DmaRingCursor *cursor);
/** @brief 丢弃已被覆盖的最旧字节，使积压量恢复为一圈容量。 */
bool DmaRingCursor_TrimOverrun(DmaRingCursor *cursor,
                               size_t *dropped_bytes);
/** @brief 消费指定数量的可读字节。 */
bool DmaRingCursor_Consume(DmaRingCursor *cursor, size_t length);
/** @brief 计算消费者游标后 offset 对应的物理缓冲区下标。 */
size_t DmaRingCursor_PhysicalIndex(const DmaRingCursor *cursor,
                                   size_t offset);

#ifdef __cplusplus
}
#endif

#endif /* DMA_RING_CURSOR_H */
