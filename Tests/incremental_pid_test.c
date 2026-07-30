#include "incremental_pid.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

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

int main(void)
{
  Test_ProportionalStep();
  Test_IntegralAndClamp();
  Test_Reset();
  Test_InvalidConfig();
  puts("incremental_pid_test: ok");
  return 0;
}
