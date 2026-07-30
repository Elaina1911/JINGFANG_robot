#ifndef RZ7889_H
#define RZ7889_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RZ7889_COMMAND_MAX INT16_C(1000)

typedef struct
{
  uint16_t fi_duty;
  uint16_t bi_duty;
} Rz7889Drive;

Rz7889Drive Rz7889_FromSignedCommand(int16_t command);

#ifdef __cplusplus
}
#endif

#endif /* RZ7889_H */
