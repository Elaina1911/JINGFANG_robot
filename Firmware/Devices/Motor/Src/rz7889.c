#include "rz7889.h"

Rz7889Drive Rz7889_FromSignedCommand(int16_t command)
{
  Rz7889Drive drive = {0U, 0U};
  int32_t limited = command;

  if (limited > RZ7889_COMMAND_MAX)
  {
    limited = RZ7889_COMMAND_MAX;
  }
  else if (limited < -RZ7889_COMMAND_MAX)
  {
    limited = -RZ7889_COMMAND_MAX;
  }

  if (limited > 0)
  {
    drive.fi_duty = (uint16_t)limited;
  }
  else if (limited < 0)
  {
    drive.bi_duty = (uint16_t)(-limited);
  }

  return drive;
}
