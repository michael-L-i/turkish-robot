#include "evade.h"

#include <math.h>

#include "config.h"

static float clampf(float value, float lo, float hi)
{
    if (value < lo)
        return lo;
    if (value > hi)
        return hi;

    return value;
}

// Move `value` toward zero by `step`.
static float relax(float value, float step)
{
    if (value > step)
        return value - step;
    if (value < -step)
        return value + step;

    return 0.0f;
}

uint8_t quad_center_spad(int quad)
{
    // Optical centre is column 8, row 7 of the 16x16 array; each quadrant is centred
    // 4 SPADs off it. ST numbers the top half 128.. by column, the bottom half 127.. down.
    int column = quad % 2 ? 12 : 4;
    int row = quad / 2 ? 11 : 3;
    return (uint8_t)(row < 8 ? 128 + 8 * column + row : 127 - 8 * column - (row - 8));
}

threat_t threat_from(const reading_t quads[QUADS], const uint16_t empty_mm[QUADS])
{
    threat_t threat = {0, 0, 0};
    float total = 0;
    for (int k = 0; k < QUADS; k++)
    {
        int limit = empty_mm[k] - CONE_MARGIN_MM < FAR_MM ? empty_mm[k] - CONE_MARGIN_MM : FAR_MM;
        if (!quads[k].valid || quads[k].mm < MIN_MM || quads[k].mm >= limit)
            continue;
        // The higher the hand, the nearer the cone.
        float weight = clampf((float)(quads[k].mm - MIN_MM) / (limit - MIN_MM), MIN_THREAT, 1.0f);
        threat.x += weight * (k % 2 ? 1 : -1) * SIDE_SIGN;
        threat.y += weight * (k / 2 ? 1 : -1) * BACK_SIGN;
        total += weight;
        if (weight > threat.level)
            threat.level = weight;
    }
    if (total > 0)
    {
        threat.x /= total;
        threat.y /= total;
    }
    return threat;
}

void evade_reset(evade_t *evade)
{
    *evade = (evade_t){.heading = 1.0f};
}

void evade_step(evade_t *evade, threat_t threat, float dt)
{
    dodge_t *dodge = &evade->dodge;
    if (evade->escape_s > 0)
    {  // mid-escape: the hand will flash past, ignore it
        evade->escape_s -= dt;
        return;
    }
    if (threat.level < 0.05f)
    {  // nobody reaching: wait, then drift back to tease
        evade->cornered_s = 0;
        evade->calm_s += dt;
        if (evade->calm_s > HOLD_S)
        {
            float step = RETURN_PER_S * dt;
            dodge->side = relax(dodge->side, step);
            dodge->up = relax(dodge->up, step);
            dodge->back = relax(dodge->back, step);
        }
        return;
    }
    evade->calm_s = 0;

    // Run away from the hand: up, because the hand is below; to the far side
    // (straight underneath gives no side, so keep going the way we were heading);
    // and back, unless the hand is already on the arm's side.
    float push = threat.level * EVADE_GAIN * dt;
    if (fabsf(threat.x) >= DEADBAND)
        evade->heading = threat.x > 0 ? -1.0f : 1.0f;
    dodge->side = clampf(dodge->side + evade->heading * push, -1.0f, 1.0f);
    dodge->up = clampf(dodge->up + push, 0.0f, 1.0f);
    if (threat.y > -DEADBAND)
        dodge->back = clampf(dodge->back + push, 0.0f, 1.0f);

    // Pinned at the sideways limit with the hand still closing: swing over the top.
    bool pinned = fabsf(dodge->side) >= 1.0f && threat.level > 0.5f;
    evade->cornered_s = pinned ? evade->cornered_s + dt : 0;
    if (evade->cornered_s > CORNERED_S)
    {
        evade->heading = -evade->heading;
        dodge->side = evade->heading;
        dodge->up = 1.0f;
        evade->cornered_s = 0;
        evade->escape_s = ESCAPE_S;
    }
}

ticks_t dodge_pose(const dodge_t *dodge, const ticks_t *offer, const limits_t *limits)
{
    static const int16_t side[ARM_JOINTS] = SIDE_TICKS;
    static const int16_t up[ARM_JOINTS] = UP_TICKS;
    static const int16_t back[ARM_JOINTS] = BACK_TICKS;
    ticks_t pose;
    for (int j = 0; j < ARM_JOINTS; j++)
    {
        float ticks =
            offer->t[j] + dodge->side * side[j] + dodge->up * up[j] + dodge->back * back[j];
        pose.t[j] = (int16_t)lroundf(clampf(ticks, limits->min[j] + LIMIT_MARGIN_TICKS,
                                            limits->max[j] - LIMIT_MARGIN_TICKS));
    }
    return pose;
}
