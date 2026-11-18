/* Everything you might tune for the ice-cream game.
 *
 * Poses are in servo ticks (4096 per turn) for pan, lift, elbow, wrist flex,
 * given as offsets so no arm model is needed. The offer pose is the same
 * raised pose the wave demo used.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---- Poses ----
 * The gripper's tilt follows lift + elbow + wrist: raising that sum by 100
 * ticks tips the gripper about 9 degrees further down. Each dodge below adds
 * up to zero across those three joints, so the cone stays level while it moves. */
#define OFFER_FROM_REST   {0, 900, -1400, 1250} /* folded rest -> holding the cone out, gripper level */
/* How far the cone travels for a full dodge along each axis, from the offer pose. */
#define SIDE_TICKS        {450, 0, 0, 0}        /* swing sideways with the shoulder pan */
#define UP_TICKS          {0, 0, -350, 350}     /* raise the forearm, wrist keeps the cone level */
#define BACK_TICKS        {0, -300, 450, -150}  /* pull back toward the folded pose */

/* ---- Which way round the sensor sits ----
 * The sensor lies on the breadboard looking up at the offered cone. If the cone
 * swings toward a hand at its side, flip SIDE_SIGN. If it pulls back for a hand
 * on the arm's side of the sensor but not the customer's side, flip BACK_SIGN. */
#define SIDE_SIGN         1    /* sensor's column direction vs the SIDE_TICKS direction */
#define BACK_SIGN         1    /* +1 if the sensor's higher row faces the customer */

/* ---- Seeing the hand ----
 * A hand counts once it is above the sensor and below the cone; the higher it
 * is, the closer it is to the cone and the harder the cone runs. */
#define FAR_MM            500  /* nothing above this height is looked at */
#define MIN_MM            40   /* closer readings are noise */
#define MIN_THREAT        0.2f /* how much a hand low over the sensor matters, 0..1 */
#define CONE_MARGIN_MM    40   /* a hand must be this far below what was there at start (the cone) */
#define CALIBRATE_MS      1000 /* time spent learning what the empty view looks like */
#define TOF_BUDGET_MS     15   /* measuring time per quadrant */
#define TOF_PERIOD_MS     22   /* per quadrant; 4 quadrants = 88 ms for a full look */

/* ---- Dodging ---- */
#define EVADE_GAIN        6.0f  /* full threat moves the dodge target this many full ranges per second */
#define DEADBAND          0.3f  /* below this the hand counts as coming straight on */
#define HOLD_S            0.6f  /* stay away this long after the hand leaves */
#define RETURN_PER_S      0.8f  /* then drift back to the offer pose (teasing) */
#define CORNERED_S        0.25f /* pinned at the sideways limit this long: escape */
#define ESCAPE_S          0.5f  /* swing over the top to the other side, ignoring the sensor */

/* ---- Motion and safety ---- */
#define CONTROL_PERIOD_MS  20
#define MOVE_SPEED         900.0f    /* ticks/s for unfolding and folding */
#define DODGE_SPEED        1500.0f   /* ticks/s while playing, about 130 deg/s */
#define ACCELERATION       10000.0f  /* ticks/s^2 */
#define LIMIT_MARGIN_TICKS 30
#define MAX_LAG_TICKS      500       /* fault if a joint falls this far behind */
#define MAX_TEMPERATURE_C  65
#define REST_TOLERANCE     200       /* arm must be folded this close to its stops to start */

#endif
