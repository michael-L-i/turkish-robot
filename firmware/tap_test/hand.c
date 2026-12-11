#include "hand.h"

#include <math.h>

#include "config.h"

uint8_t zone_center_spad(int zone)
{
    // Optical centre is column 8, row 7 (SPAD 199). Rows count down the array;
    // ST numbers the top half 128.. upward by column and the bottom half 127.. downward.
    int column = 8 + (zone % ZONE_COLS - 1) * ZONE_STEP_SPADS;
    int row = 7 + (zone / ZONE_COLS - 1) * ZONE_STEP_SPADS;
    return (uint8_t)(row < 8 ? 128 + 8 * column + row : 127 - 8 * column - (row - 8));
}

vec3_t sensor_boresight(void)
{
    return (vec3_t)SENSOR_BORE;
}

bool hand_locate(const zone_t zones[ZONES], vec3_t *hand, int *zones_covered)
{
    int nearest = HAND_MAX_MM + 1;
    for (int k = 0; k < ZONES; k++)
        if (zones[k].valid && zones[k].mm >= HAND_MIN_MM && zones[k].mm < nearest)
            nearest = zones[k].mm;
    if (zones_covered)
        *zones_covered = 0;
    if (nearest > HAND_MAX_MM)
        return false;

    // Average the zones at about the same depth as the nearest one.
    float column = 0;
    float row = 0;
    float depth = 0;
    int count = 0;
    for (int k = 0; k < ZONES; k++)
    {
        if (!zones[k].valid || zones[k].mm < HAND_MIN_MM || zones[k].mm > nearest + HAND_DEPTH_MM)
            continue;
        column += k % ZONE_COLS - 1;
        row += k / ZONE_COLS - 1;
        depth += zones[k].mm;
        count++;
    }
    depth = depth / count / 1000.0f;
    float step = ZONE_STEP_SPADS * SPAD_PITCH_RAD;
    float across = depth * tanf(column / count * step);
    float along = depth * tanf(row / count * step);

    const vec3_t origin = SENSOR_POS, bore = SENSOR_BORE, col = SENSOR_COL, rw = SENSOR_ROW;
    hand->x = origin.x + depth * bore.x + across * col.x + along * rw.x;
    hand->y = origin.y + depth * bore.y + across * col.y + along * rw.y;
    hand->z = origin.z + depth * bore.z + across * col.z + along * rw.z;
    if (zones_covered)
        *zones_covered = count;
    return true;
}
