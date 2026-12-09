/* The four arm joints both programs drive, and positions in servo ticks. */
#ifndef ARM_H
#define ARM_H

#include <stdint.h>

enum
{
    PAN,
    LIFT,
    ELBOW,
    WRIST,
    ARM_JOINTS
}; /* servo IDs 1..4, in order */

typedef struct
{
    int16_t t[ARM_JOINTS];
} ticks_t; /* 4096 ticks per turn */
typedef struct
{
    int16_t min[ARM_JOINTS], max[ARM_JOINTS];
} limits_t; /* read from the servos */

#endif
