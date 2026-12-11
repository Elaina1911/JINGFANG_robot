#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include "battery.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "platform_battery.h"

static void (*task)(void *);
static jmp_buf task_exit;
static BatterySnapshot checkpoint;
static unsigned cycles;
static unsigned stop_at;
static unsigned reads[2];
static unsigned calibrations[2];
static uint32_t clock_ms;
static int token;
static bool mutex_ok = true;
static bool create_ok;
static bool fail_first_read = true;
static uint32_t gate_token=2U;
static unsigned flip_at_read;
uint32_t ChargeControl_GetSamplingToken(uint32_t now_ms) { (void)now_ms; return gate_token; }

osMutexId_t osMutexNew(const osMutexAttr_t *a) { (void)a; return &token; }
osStatus_t osMutexDelete(osMutexId_t id) { (void)id; return osOK; }
osStatus_t osMutexAcquire(osMutexId_t id, uint32_t t)
{ (void)id; (void)t; return mutex_ok ? osOK : osError; }
osStatus_t osMutexRelease(osMutexId_t id) { (void)id; return osOK; }
osThreadId_t osThreadNew(void (*f)(void *), void *arg, const osThreadAttr_t *a)
{
  (void)arg;
  assert(a->priority == osPriorityLow);
  task = f;
  return create_ok ? &token : NULL;
}
uint32_t Platform_TimeMilliseconds(void) { return clock_ms; }
uint32_t Platform_MillisecondsToKernelTicks(uint32_t t) { return t; }
osStatus_t osDelay(uint32_t t)
{
  clock_ms += t;
  if (cycles == 34U)
  {
    assert(calibrations[0] == 1U && calibrations[1] == 1U);
    assert(reads[0] == 1U && reads[1] == 0U);
    assert(Battery_GetSnapshot(clock_ms, &checkpoint) && checkpoint.valid_mask == 0U);
  }
  if (++cycles >= stop_at) { longjmp(task_exit, 1); }
  return osOK;
}
bool PlatformBattery_Calibrate(uint32_t channel)
{
  ++calibrations[channel];
  return channel == 0U || calibrations[channel] >= 2U;
}
bool PlatformBattery_Read(uint32_t channel, uint32_t *raw)
{
  ++reads[channel];
  if (channel==0U && reads[channel]==flip_at_read)
  { gate_token+=4U; } /* OFF->ON->OFF while converting the last sample of a batch. */
  if (channel == 0U && fail_first_read)
  { fail_first_read = false; return false; }
  *raw = channel ? 0U : 59130U;
  return true;
}

int main(void)
{
  BatteryConfig c = {3300, 10800, 10200, 300, 11500, 11000, 3};
  BatterySnapshot s;
  assert(!Battery_GetSnapshot(0, &s));
  assert(!Battery_Start(NULL));
  assert(!Battery_Start(&c)); /* 线程创建失败清理资源，可重试 */
  create_ok = true;
  assert(Battery_Start(&c));
  assert(Battery_GetSnapshot(0, &s) && s.valid_mask == 0U);
  stop_at = 120U;
  if (setjmp(task_exit) == 0) { task(NULL); }
  assert(calibrations[0] == 2U && calibrations[1] == 2U);
  assert(Battery_GetSnapshot(clock_ms, &s) && s.valid_mask == 3U);
  assert(s.flags & BATTERY_FLAG_ONLINE);
  assert(s.voltage_mv[0] > 11900U);
  const uint32_t rest_stamp=s.rest_time_ms;
  flip_at_read=reads[0]+26U; /* 70 good samples so far: 6 buffered + 26 completes the batch. */
  stop_at=cycles+26U;
  if (setjmp(task_exit)==0) { task(NULL); }
  assert(Battery_GetSnapshot(clock_ms,&s));
  assert(s.sample_time_ms[0]>rest_stamp && s.rest_time_ms==rest_stamp);
  assert(s.rest_token==2U && gate_token==6U); /* Cross-switch conversion did not become a fresh rest voltage. */
  stop_at=cycles+32U;
  if (setjmp(task_exit)==0) { task(NULL); }
  assert(Battery_GetSnapshot(clock_ms,&s) && s.rest_token==6U && s.rest_time_ms!=rest_stamp);
  assert(Battery_GetSnapshot(clock_ms + 3000U, &s) && s.valid_mask == 0U);
  mutex_ok = false;
  assert(!Battery_GetSnapshot(clock_ms, &s));
  assert(!Battery_GetSnapshot(clock_ms, NULL));
  puts("battery_service_test: PASS");
  return 0;
}
