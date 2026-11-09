/* Real ST decoder + wrapper, fake register transport: distance equality is legal. */
#include <stdio.h>
#include <string.h>
#include "tof_vl53l1x.h"
#include "VL53L1X_api.h"
#include "vl53l1_error_codes.h"
#include "vl53l1_platform.h"
#include "cmsis_os2.h"

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); return 1; } } while (0)
static uint8_t regs[0x200];
static bool fail_result, fail_ack;
static bool ack_deasserts_ready, fail_polarity;
static uint32_t result_reads, ack_writes;

uint32_t HAL_GetTick(void) { return 0U; }
uint32_t osKernelGetTickFreq(void) { return 1000U; }
osStatus_t osDelay(uint32_t ticks) { (void)ticks; return osOK; }
bool PlatformI2c_IsDeviceReady(I2C_HandleTypeDef *bus, uint16_t address, uint32_t timeout)
{ (void)bus; (void)address; (void)timeout; return true; }
int8_t VL53L1X_PlatformBindI2C(I2C_HandleTypeDef *bus)
{ (void)bus; return 0; }

int8_t VL53L1_ReadMulti(uint16_t dev, uint16_t reg, uint8_t *data, uint32_t count)
{
  (void)dev;
  if (reg == GPIO_HV_MUX__CTRL && fail_polarity)
  { return VL53L1_ERROR_CONTROL_INTERFACE; }
  if (reg == VL53L1_RESULT__RANGE_STATUS)
  {
    result_reads++;
    if (fail_result) { return VL53L1_ERROR_CONTROL_INTERFACE; }
  }
  if ((uint32_t)reg + count > sizeof(regs)) { return VL53L1_ERROR_CONTROL_INTERFACE; }
  memcpy(data, &regs[reg], count);
  return 0;
}
int8_t VL53L1_RdByte(uint16_t dev, uint16_t reg, uint8_t *data)
{ return VL53L1_ReadMulti(dev, reg, data, 1U); }
int8_t VL53L1_RdWord(uint16_t dev, uint16_t reg, uint16_t *data)
{
  uint8_t bytes[2];
  int8_t err = VL53L1_ReadMulti(dev, reg, bytes, 2U);
  if (!err) { *data = ((uint16_t)bytes[0] << 8) | bytes[1]; }
  return err;
}
int8_t VL53L1_RdDWord(uint16_t dev, uint16_t reg, uint32_t *data)
{
  uint8_t bytes[4];
  int8_t err = VL53L1_ReadMulti(dev, reg, bytes, 4U);
  if (!err) { *data = ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) |
                     ((uint32_t)bytes[2] << 8) | bytes[3]; }
  return err;
}
int8_t VL53L1_WrByte(uint16_t dev, uint16_t reg, uint8_t data)
{
  (void)dev;
  if (reg == SYSTEM__INTERRUPT_CLEAR)
  {
    ack_writes++;
    if (fail_ack) { return VL53L1_ERROR_CONTROL_INTERFACE; }
    if (ack_deasserts_ready)
    { regs[GPIO__TIO_HV_STATUS] = (regs[GPIO_HV_MUX__CTRL] & 0x10U) ? 1U : 0U; }
  }
  if (reg >= sizeof(regs)) { return VL53L1_ERROR_CONTROL_INTERFACE; }
  regs[reg] = data;
  if (reg == SYSTEM__MODE_START && data == 0x40U)
  {
    /* Model the startup calibration measurement becoming ready in configured polarity. */
    regs[GPIO__TIO_HV_STATUS] = (regs[GPIO_HV_MUX__CTRL] & 0x10U) ? 0U : 1U;
  }
  return 0;
}
int8_t VL53L1_WrWord(uint16_t dev, uint16_t reg, uint16_t data)
{
  int8_t err = VL53L1_WrByte(dev, reg, (uint8_t)(data >> 8));
  return err ? err : VL53L1_WrByte(dev, reg + 1U, (uint8_t)data);
}
int8_t VL53L1_WrDWord(uint16_t dev, uint16_t reg, uint32_t data)
{
  int8_t err = VL53L1_WrWord(dev, reg, (uint16_t)(data >> 16));
  return err ? err : VL53L1_WrWord(dev, reg + 2U, (uint16_t)data);
}

static void SetResult(uint8_t sequence, uint16_t distance, uint8_t raw_status)
{
  regs[0x0089] = raw_status;
  regs[0x008B] = sequence;
  regs[0x0096] = (uint8_t)(distance >> 8);
  regs[0x0097] = (uint8_t)distance;
}

int main(void)
{
  TofVl53l1x sensor = {.address_8bit = 0x52U, .initialized = true, .ranging = true};
  TofSample sample;
  /* Active-low interrupt. Keep ready asserted even after ACK to model a stuck source. */
  regs[GPIO_HV_MUX__CTRL] = 0x10U;
  regs[GPIO__TIO_HV_STATUS] = 0U;
  SetResult(0U, 367U, 9U); /* ST raw 9 -> range status 0 */
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_OK);
  CHECK(sample.valid && sample.distance_mm == 367U && sensor.last_stream_count == 0U);
  for (unsigned int i = 0; i < 30U; ++i)
  {
    CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_NOT_READY);
    CHECK(!sample.valid);
  }
  CHECK(ack_writes == 31U); /* Still ACK; never publish the duplicate. */
  CHECK(sensor.trace.result_count == 31U && sensor.trace.duplicate_count == 30U);
  CHECK(sensor.trace.ready && sensor.trace.observed_stream_count == 0U);
  SetResult(1U, 367U, 9U);
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_OK);
  CHECK(sample.valid && sample.distance_mm == 367U); /* Identical distance, new measurement. */
  SetResult(255U, 367U, 9U);
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_OK);
  SetResult(0U, 367U, 9U); /* Hardware counter wraps; not necessarily +1 when polling skips. */
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_OK);
  SetResult(1U, 516U, 5U); /* ST raw 5 -> optical status 4, still a new result. */
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_OK);
  CHECK(!sample.valid && sample.range_status == 4U && sample.distance_mm == 516U);
  SetResult(2U, 100U, 9U);
  fail_result = true;
  uint32_t ack_before = ack_writes;
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_BUS_ERROR);
  CHECK(!sample.valid && sensor.last_stream_count == 1U && ack_writes == ack_before);
  CHECK(sensor.trace.api_error == VL53L1_ERROR_CONTROL_INTERFACE);
  fail_result = false;
  fail_ack = true;
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_BUS_ERROR);
  CHECK(!sample.valid && sensor.last_stream_count == 1U);
  fail_ack = false;
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_OK);
  CHECK(sensor.last_stream_count == 2U && sample.valid);
  regs[GPIO__TIO_HV_STATUS] = 1U;
  uint32_t reads_before = result_reads;
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_NOT_READY);
  CHECK(result_reads == reads_before);
  CHECK(TofVl53l1x_Stop(&sensor) == TOF_STATUS_OK);
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_NOT_INITIALIZED);
  regs[VL53L1_FIRMWARE__SYSTEM_STATUS] = 1U;
  I2C_HandleTypeDef bus = {0};
  CHECK(TofVl53l1x_Init(&sensor, &bus, 0x29U, TOF_VL53L1X_DISTANCE_LONG,
                        33U, 40U) == TOF_STATUS_OK);
  CHECK(!sensor.has_stream_count);
  CHECK(sensor.trace.result_count == 0U && sensor.trace.duplicate_count == 0U);
  SetResult(2U, 100U, 9U); /* Same count before reset must be accepted after reinit. */
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_OK);
  CHECK(sample.valid && sensor.last_stream_count == 2U);
  /* A real ready low/high cycle is independent proof of conversion progress. */
  regs[GPIO__TIO_HV_STATUS] = 0U; /* Not ready in active-high polarity after reinit. */
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_NOT_READY);
  CHECK(sensor.ready_rearmed);
  ack_deasserts_ready = true;
  for (unsigned i = 0; i < 30U; ++i)
  {
    regs[GPIO__TIO_HV_STATUS] = 1U;
    SetResult(2U, 100U, 9U);
    CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_OK);
    CHECK(sample.valid && sample.distance_mm == 100U && sensor.ready_rearmed);
  }
  CHECK(sensor.trace.duplicate_count == 30U);
  fail_polarity = true;
  CHECK(TofVl53l1x_Read(&sensor, &sample) == TOF_STATUS_BUS_ERROR);
  CHECK(!sample.valid && sensor.trace.api_error == VL53L1_ERROR_CONTROL_INTERFACE);
  puts("tof_l1x_freshness_test: PASS");
  return 0;
}
