/* Everything you might tune for the retract test.
 *
 * Poses are the ice-cream game's (ice_cream/config.h): the arm unfolds to the
 * offer pose, and pulls back toward the folded pose when something comes close
 * to the wireless distance sensor.
 */
#ifndef CONFIG_H
#define CONFIG_H

#define OFFER_FROM_REST   {0, 900, -1400, 1250} /* folded rest -> holding out, gripper level */
#define BACK_TICKS        {0, -300, 450, -150}  /* full retract, from the offer pose */

/* ---- The wireless sensor ---- */
#define FAR_MM            600   /* at or beyond this the arm stays out */
#define NEAR_MM           200   /* at or inside this it is fully retracted */
#define DATA_TIMEOUT_MS   250   /* no reading this long: treat the link as lost and fold */

/* ---- Retracting ---- */
#define HOLD_S            0.6f  /* stay retracted this long after the thing moves away */
#define RETURN_PER_S      0.8f  /* then come back out, full range per second */

/* ---- Motion and safety ---- */
#define CONTROL_PERIOD_MS  20
#define MOVE_SPEED         900.0f    /* ticks/s for unfolding and folding */
#define RETRACT_SPEED      1500.0f   /* ticks/s while following the sensor */
#define ACCELERATION       10000.0f  /* ticks/s^2 */
#define LIMIT_MARGIN_TICKS 30
#define MAX_LAG_TICKS      500       /* fault if a joint falls this far behind */
#define MAX_TEMPERATURE_C  65
#define REST_TOLERANCE     200       /* arm must be folded this close to its stops to start */

#endif
