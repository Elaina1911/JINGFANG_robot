/**
 * @file chassis_command_mailbox_test.c
 * @brief JINGFANG 巡检机器人 chassis_command_mailbox_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "chassis_command_mailbox.h"

#include <assert.h>
#include <stdio.h>

/** @brief 构造邮箱测试使用的带时间戳速度命令。 */
static ChassisCommand NewCommand(uint32_t sample_time_ms,
                                 bool enabled,
                                 int32_t linear_mm_per_s,
                                 int32_t angular_mrad_per_s)
{
  ChassisCommand command = {
    .sample_time_ms = sample_time_ms,
    .enabled = enabled,
    .twist = {
      .linear_mm_per_s = linear_mm_per_s,
      .angular_mrad_per_s = angular_mrad_per_s
    }
  };

  return command;
}

/** @brief 验证命令邮箱只保留最新完整快照且读者不会读到半发布数据。 */
static void Test_PublishAndReadLatest(void)
{
  ChassisCommandSnapshot snapshot;
  ChassisCommand first = NewCommand(10U, true, 100, 200);
  ChassisCommand second = NewCommand(20U, false, -300, 400);

  ChassisCommandMailbox_Reset();
  assert(ChassisCommandMailbox_Read(&snapshot));
  assert(snapshot.sequence == 0U);
  assert(!snapshot.command.enabled);
  assert(snapshot.command.twist.linear_mm_per_s == 0);

  assert(ChassisCommandMailbox_Publish(&first));
  assert(ChassisCommandMailbox_Read(&snapshot));
  assert(snapshot.sequence == 2U);
  assert(snapshot.command.sample_time_ms == 10U);
  assert(snapshot.command.enabled);
  assert(snapshot.command.twist.linear_mm_per_s == 100);
  assert(snapshot.command.twist.angular_mrad_per_s == 200);

  assert(ChassisCommandMailbox_Publish(&second));
  assert(ChassisCommandMailbox_Read(&snapshot));
  assert(snapshot.sequence == 4U);
  assert(snapshot.command.sample_time_ms == 20U);
  assert(!snapshot.command.enabled);
  assert(snapshot.command.twist.linear_mm_per_s == -300);
  assert(snapshot.command.twist.angular_mrad_per_s == 400);
}

/** @brief 验证复位操作清除对应模块的历史状态。 */
static void Test_Reset(void)
{
  ChassisCommandSnapshot snapshot;
  ChassisCommand command = NewCommand(30U, true, 1, 2);

  assert(ChassisCommandMailbox_Publish(&command));
  ChassisCommandMailbox_Reset();
  assert(ChassisCommandMailbox_Read(&snapshot));
  assert(snapshot.sequence == 0U);
  assert(!snapshot.command.enabled);
  assert(snapshot.command.sample_time_ms == 0U);
  assert(snapshot.command.twist.linear_mm_per_s == 0);
  assert(snapshot.command.twist.angular_mrad_per_s == 0);
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_PublishAndReadLatest();
  Test_Reset();
  puts("chassis_command_mailbox_test: ok");
  return 0;
}
