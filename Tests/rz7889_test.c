#include "rz7889.h"

#include <assert.h>
#include <stdint.h>

int main(void)
{
  Rz7889Drive drive;

  drive = Rz7889_FromSignedCommand(0);
  assert(drive.fi_duty == 0U);
  assert(drive.bi_duty == 0U);

  drive = Rz7889_FromSignedCommand(375);
  assert(drive.fi_duty == 375U);
  assert(drive.bi_duty == 0U);

  drive = Rz7889_FromSignedCommand(-420);
  assert(drive.fi_duty == 0U);
  assert(drive.bi_duty == 420U);

  drive = Rz7889_FromSignedCommand(INT16_MAX);
  assert(drive.fi_duty == 1000U);
  assert(drive.bi_duty == 0U);

  drive = Rz7889_FromSignedCommand(INT16_MIN);
  assert(drive.fi_duty == 0U);
  assert(drive.bi_duty == 1000U);

  return 0;
}
