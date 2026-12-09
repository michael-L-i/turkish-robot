#include "slew.h"

#include <math.h>

void slew_start(slew_t *slew, const ticks_t *at)
{
    for (int j = 0; j < ARM_JOINTS; j++)
        slew->at[j] = at->t[j];
    slew->speed = 0;
}

bool slew_step(slew_t *slew, const ticks_t *target, float max_speed, float acceleration, float dt,
               ticks_t *goal)
{
    /* Distance is measured on the joint with furthest to go; the others scale to match. */
    float distance = 0;
    for (int j = 0; j < ARM_JOINTS; j++)
        distance = fmaxf(distance, fabsf(target->t[j] - slew->at[j]));

    /* Speed up, but never faster than we can still stop from. */
    float speed = fminf(slew->speed + acceleration * dt, max_speed);
    speed = fminf(speed, sqrtf(2.0f * acceleration * distance));
    float step = speed * dt;
    bool arrived = distance <= step || distance < 0.5f;
    for (int j = 0; j < ARM_JOINTS; j++)
    {
        slew->at[j] =
            arrived ? target->t[j] : slew->at[j] + (target->t[j] - slew->at[j]) * step / distance;
        goal->t[j] = (int16_t)lroundf(slew->at[j]);
    }
    slew->speed = arrived ? 0 : speed;
    return arrived;
}
