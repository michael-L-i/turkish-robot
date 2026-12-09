/* Where the cone should be, given where the hand is.
 *
 * The sensor lies under the offered cone, looking up, and is read as four
 * quadrants (2x2). A hand reaching in is below the cone, so the cone rises; it
 * also swings away from the side the hand is on, and pulls back unless the hand
 * is already behind it. Pushes accumulate while the hand is in view, so the
 * cone keeps running; when the hand goes away it waits, then drifts back.
 *
 * Portable C, no hardware access; also compiled on the Mac for tests.
 */
#ifndef EVADE_H
#define EVADE_H

#include <stdbool.h>
#include <stdint.h>

#include "arm.h"
#include "scan.h"

enum
{
    QUADS = 4
}; /* quadrant k: column k % 2, row k / 2 */

typedef struct
{
    float level, x, y;
} threat_t; /* level 0..1; x: side, y: +1 customer side, -1 arm side */
typedef struct
{
    float side, up, back;
} dodge_t; /* cone offset from the offer pose: side -1..1, up and back 0..1 */

typedef struct
{
    dodge_t dodge;
    float calm_s, cornered_s, escape_s;
    float heading; /* which way it last ran sideways, +1 or -1 */
} evade_t;

/* SPAD number to program as the centre of quadrant k (8x8 SPADs each). */
uint8_t quad_center_spad(int quad);

/* `empty_mm` is what each quadrant saw with no hand present (the cone, if it is in view). */
threat_t threat_from(const reading_t quads[QUADS], const uint16_t empty_mm[QUADS]);

void evade_reset(evade_t *evade);
void evade_step(evade_t *evade, threat_t threat, float dt);

/* The arm pose for a dodge, kept inside the servos' limits. */
ticks_t dodge_pose(const dodge_t *dodge, const ticks_t *offer, const limits_t *limits);

#endif
