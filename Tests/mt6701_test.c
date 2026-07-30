#include "mt6701.h"

#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef struct
{
  const uint32_t *frames;
  size_t count;
  size_t index;
  bool fail_next;
} FakeTransport;

static uint8_t ReferenceCrc6(uint32_t payload)
{
  const uint32_t polynomial = 0x43U;
  uint32_t remainder = (payload & MT6701_PAYLOAD_MASK) <<
                       MT6701_CRC_BITS;

  for (int32_t bit = (int32_t)MT6701_SSI_FRAME_BITS - 1;
       bit >= (int32_t)MT6701_CRC_BITS;
       --bit)
  {
    if ((remainder & (1UL << (uint32_t)bit)) != 0U)
    {
      remainder ^= polynomial << ((uint32_t)bit - MT6701_CRC_BITS);
    }
  }

  return (uint8_t)(remainder & ((1U << MT6701_CRC_BITS) - 1U));
}

static uint32_t Payload(uint16_t raw_angle, uint8_t status)
{
  return (((uint32_t)raw_angle & MT6701_ANGLE_MASK) <<
          MT6701_STATUS_BITS) |
         ((uint32_t)status & ((1U << MT6701_STATUS_BITS) - 1U));
}

static uint32_t Frame(uint16_t raw_angle, uint8_t status)
{
  uint32_t payload = Payload(raw_angle, status);

  return (payload << MT6701_CRC_BITS) |
         Mt6701_CalculateCrc6(payload);
}

static int32_t ExpectedRpmMilli(int32_t delta, uint32_t elapsed_ms)
{
  return (int32_t)(((int64_t)delta * 60000000LL) /
                   ((int64_t)MT6701_ANGLE_COUNTS_PER_REVOLUTION *
                    (int64_t)elapsed_ms));
}

static bool FakeReadFrame(void *context, uint32_t *frame)
{
  FakeTransport *transport = (FakeTransport *)context;

  if ((transport == NULL) || (frame == NULL) || transport->fail_next ||
      (transport->index >= transport->count))
  {
    return false;
  }

  *frame = transport->frames[transport->index++];
  return true;
}

static Mt6701 NewEncoder(FakeTransport *transport, bool direction_inverted)
{
  Mt6701 encoder;
  Mt6701Config config = {
    .read_frame = FakeReadFrame,
    .context = transport,
    .direction_inverted = direction_inverted
  };

  assert(Mt6701_Init(&encoder, &config));
  return encoder;
}

static void Test_CrcMatchesReference(void)
{
  static const uint32_t payloads[] = {
    0x00000U,
    0x00001U,
    0x12345U,
    0x2AAAAU,
    0x3FFFFU
  };

  for (size_t index = 0U; index < sizeof(payloads) / sizeof(payloads[0]);
       ++index)
  {
    assert(Mt6701_CalculateCrc6(payloads[index]) ==
           ReferenceCrc6(payloads[index]));
  }
}

static void Test_ParseFrame(void)
{
  uint32_t frame = Frame(0x1234U, 0x04U);
  Mt6701Sample sample;

  assert(Mt6701_ParseFrame(frame, &sample));
  assert(sample.raw_angle == 0x1234U);
  assert(sample.angle_milli_degree ==
         (uint32_t)(((uint64_t)0x1234U * 360000ULL) /
                    MT6701_ANGLE_COUNTS_PER_REVOLUTION));
  assert(sample.magnetic_field == MT6701_MAGNETIC_FIELD_NORMAL);
  assert(sample.push_active);
  assert(!sample.overspeed);
  assert(sample.crc_ok);
  assert(sample.received_crc == sample.expected_crc);
}

static void Test_CrcErrorIsReported(void)
{
  uint32_t frame = Frame(0x1234U, 0x00U) ^ 0x01U;
  Mt6701Sample sample;

  assert(Mt6701_ParseFrame(frame, &sample));
  assert(!sample.crc_ok);
  assert(sample.received_crc != sample.expected_crc);
}

static void Test_UpdateUnwrapsForwardAcrossZero(void)
{
  const uint32_t frames[] = {
    Frame(16000U, 0x00U),
    Frame(50U, 0x00U)
  };
  FakeTransport transport = {
    .frames = frames,
    .count = sizeof(frames) / sizeof(frames[0])
  };
  Mt6701 encoder = NewEncoder(&transport, false);
  Mt6701Snapshot snapshot;

  assert(Mt6701_Update(&encoder, 0U, &snapshot));
  assert(snapshot.valid);
  assert(snapshot.position_count == 16000);
  assert(snapshot.rpm_milli == 0);

  assert(Mt6701_Update(&encoder, 10U, &snapshot));
  assert(snapshot.valid);
  assert(snapshot.position_count == 16434);
  assert(snapshot.rpm_milli == ExpectedRpmMilli(434, 10U));
}

static void Test_DirectionInversion(void)
{
  const uint32_t frames[] = {
    Frame(100U, 0x00U),
    Frame(120U, 0x00U)
  };
  FakeTransport transport = {
    .frames = frames,
    .count = sizeof(frames) / sizeof(frames[0])
  };
  Mt6701 encoder = NewEncoder(&transport, true);
  Mt6701Snapshot snapshot;

  assert(Mt6701_Update(&encoder, 0U, &snapshot));
  assert(snapshot.valid);
  assert(snapshot.position_count == -100);

  assert(Mt6701_Update(&encoder, 10U, &snapshot));
  assert(snapshot.valid);
  assert(snapshot.position_count == -120);
  assert(snapshot.rpm_milli == ExpectedRpmMilli(-20, 10U));
}

static void Test_StatusErrorDoesNotAdvancePosition(void)
{
  const uint32_t frames[] = {
    Frame(100U, 0x00U),
    Frame(200U, 0x08U)
  };
  FakeTransport transport = {
    .frames = frames,
    .count = sizeof(frames) / sizeof(frames[0])
  };
  Mt6701 encoder = NewEncoder(&transport, false);
  Mt6701Snapshot snapshot;

  assert(Mt6701_Update(&encoder, 0U, &snapshot));
  assert(snapshot.valid);
  assert(snapshot.position_count == 100);

  assert(Mt6701_Update(&encoder, 10U, &snapshot));
  assert(!snapshot.valid);
  assert(snapshot.sample.overspeed);
  assert(snapshot.position_count == 100);
  assert(snapshot.rpm_milli == 0);
  assert(snapshot.status_error_count == 1U);
}

static void Test_TransferFailureIsCounted(void)
{
  const uint32_t frames[] = {
    Frame(100U, 0x00U)
  };
  FakeTransport transport = {
    .frames = frames,
    .count = sizeof(frames) / sizeof(frames[0]),
    .fail_next = true
  };
  Mt6701 encoder = NewEncoder(&transport, false);
  Mt6701Snapshot snapshot;

  assert(!Mt6701_Update(&encoder, 0U, &snapshot));
  assert(!snapshot.valid);
  assert(snapshot.transfer_error_count == 1U);
}

int main(void)
{
  Test_CrcMatchesReference();
  Test_ParseFrame();
  Test_CrcErrorIsReported();
  Test_UpdateUnwrapsForwardAcrossZero();
  Test_DirectionInversion();
  Test_StatusErrorDoesNotAdvancePosition();
  Test_TransferFailureIsCounted();
  puts("mt6701_test: ok");
  return 0;
}
