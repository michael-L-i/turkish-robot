/* Turn one 3x3 scan of the time-of-flight sensor into a hand position.
 * Portable C, no hardware access; also compiled on the Mac for tests. */
#ifndef HAND_H
#define HAND_H

#include <stdbool.h>
#include <stdint.h>

#include "kinematics.h"
#include "scan.h"

enum
{
    ZONE_COLS = 3,
    ZONE_ROWS = 3,
    ZONES = ZONE_COLS * ZONE_ROWS
};

typedef reading_t zone_t; /* zone k: column k % 3, row k / 3 */

/* SPAD number to program as the centre of zone k (ST's 16x16 numbering). */
uint8_t zone_center_spad(int zone);

/* Middle of the hand in the base frame, from the zones the hand covers.
 * False if no zone sees anything in the hand range. */
bool hand_locate(const zone_t zones[ZONES], vec3_t *hand, int *zones_covered);

/* Unit vector the sensor looks along, in the base frame. */
vec3_t sensor_boresight(void);

#endif
