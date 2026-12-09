/* Move the commanded pose toward a target that may keep changing, in a straight
 * line through joint space, speeding up and slowing down smoothly.
 *
 * Portable C, no hardware access; also compiled on the Mac for tests.
 */
#ifndef SLEW_H
#define SLEW_H

#include <stdbool.h>

#include "arm.h"

typedef struct
{
    float at[ARM_JOINTS]; /* commanded position, ticks */
    float speed;          /* of the fastest joint, ticks/s */
} slew_t;

void slew_start(slew_t *slew, const ticks_t *at);
/* Advance one time step. Fills `goal` with the pose to command; true once it has arrived. */
bool slew_step(slew_t *slew, const ticks_t *target, float max_speed, float acceleration, float dt,
               ticks_t *goal);

#endif
