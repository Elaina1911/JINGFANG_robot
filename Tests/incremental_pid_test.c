/**
 * @file incremental_pid_test.c
 * @brief JINGFANG 巡检机器人 incremental_pid_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "incremental_pid.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

/** @brief 验证增量 PID 比例项按当前误差增量产生输出。 */
static void Test_ProportionalStep(void)
{
  IncrementalPid pid;
  IncrementalPidConfig config = {
    .kp = 1000,
    .ki = 0,
    .kd = 0,
    .output_min = -10000,
    .output_max = 10000
  };
  int32_t output;

  assert(IncrementalPid_Init(&pid, &config));
  assert(IncrementalPid_Update(&pid, 1000, 0, &output));
  assert(output == 100);
  assert(IncrementalPid_Update(&pid, 1000, 0, &output));
  assert(output == 100);
}

/** @brief 验证积分累积和输出上下限同时生效。 */
static void Test_IntegralAndClamp(void)
{
  IncrementalPid pid;
  IncrementalPidConfig config = {
    .kp = 0,
    .ki = 5000,
    .kd = 0,
    .output_min = -150,
    .output_max = 150
  };
  int32_t output;

  assert(IncrementalPid_Init(&pid, &config));
  assert(IncrementalPid_Update(&pid, 1000, 0, &output));
  assert(output == 150);
  assert(IncrementalPid_Update(&pid, 1000, 0, &output));
  assert(output == 150);
}

/** @brief 验证复位操作清除对应模块的历史状态。 */
static void Test_Reset(void)
{
  IncrementalPid pid;
  IncrementalPidConfig config = {
    .kp = 1000,
    .ki = 0,
    .kd = 0,
    .output_min = -10000,
    .output_max = 10000
  };
  int32_t output;

  assert(IncrementalPid_Init(&pid, &config));
  IncrementalPid_Reset(&pid, 321);
  assert(IncrementalPid_Update(&pid, 1000, 0, &output));
  assert(output == 421);
}

/** @brief 验证非法运动学、PID 或测速配置被拒绝。 */
static void Test_InvalidConfig(void)
{
  IncrementalPid pid;
  IncrementalPidConfig config = {
    .kp = 0,
    .ki = 0,
    .kd = 0,
    .output_min = 10,
    .output_max = -10
  };

  assert(!IncrementalPid_Init(&pid, &config));
  assert(!IncrementalPid_Update(&pid, 0, 0, NULL));
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_ProportionalStep();
  Test_IntegralAndClamp();
  Test_Reset();
  Test_InvalidConfig();
  puts("incremental_pid_test: ok");
  return 0;
}
