/* Everything you might tune for the wireless ice-cream game.
 *
 * Poses are in servo ticks (4096 per turn) for pan, lift, elbow, wrist flex,
 * given as offsets so no arm model is needed to play.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---- Where the cone can go ----
 * REACH is the lowest, furthest place: the arm stretched out toward the
 * customer, forearm and hand dipping a little. Four moves lead away from it,
 * and a place is how much of each: {side, lean, rise, tilt}, side -1..1, the
 * others 0..1. Lean, rise and tilt each turn one link and leave the angle of
 * the others alone, so every mix is a pose the arm can hold, and a straight
 * move between two places passes only through other places. `make test` checks
 * every place against the arm model: nothing comes within 14 cm of the table. */
#define REACH_FROM_REST   {0, 1164, -965, 1002}  /* folded rest -> REACH */
#define SIDE_TICKS        {700, 0, 0, 0}         /* swing 61 degrees to either side */
#define LEAN_TICKS        {0, -455, 455, 0}      /* upper arm leans back 40 degrees */
#define RISE_TICKS        {0, 0, -842, 842}      /* forearm swings up 74 degrees */
#define TILT_TICKS        {0, 0, 0, -945}        /* hand tips up 83 degrees */
#define TRAVEL_CM         {27, 8, 17, 23}        /* roughly how far each full move carries the cone */

#define HOME_PLACE        {0.0f, 0.25f, 0.16f, 0.16f}  /* where it unfolds to and folds from */
#define AWAY_PLACE        {0.0f, 1.0f, 1.0f, 1.0f}     /* high and tucked back: out of reach */
/* The part of all that where it holds the cone out: low and toward the customer. */
#define OFFER_MIN         {-0.35f, 0.0f, 0.0f, 0.0f}
#define OFFER_MAX         { 0.35f, 0.5f, 0.35f, 0.3f}  /* no wider: the sensor has to stay on the customer */

/* ---- Seeing the hand ----
 * The sensor rides on the hand and looks where the hand points, so wherever the
 * cone stops it sees something different: the room, the table, the customer.
 * Each time it stops it takes what it sees as the view from there. A hand is
 * anything that then comes nearer than that view, or anything very near. */
#define NEAR_MM           220    /* anything this close is a hand, whatever else is in view */
#define FAR_MM            900    /* beyond this the readings wander; a view further than this counts as this far */
#define MARGIN_MM         40     /* a hand is at least this much nearer than the view, */
#define MARGIN_PART       0.10f  /*   or this fraction of it, whichever is more */
#define SETTLE_S          0.12f  /* once the arm has stopped, wait this long for a reading taken since */
#define DATA_TIMEOUT_MS   300    /* no reading this long: the radio is quiet, keep the cone out of reach */
#define LINK_LOST_MS      3000   /* still quiet after this: fold and release */

/* ---- The tricks ---- */
#define OFFER_MIN_S       0.5f   /* it holds the cone out for a random time between these, */
#define OFFER_MAX_S       1.8f   /*   then moves it somewhere else whether or not anyone reached */
#define PSYCH_CHANCE      0.25f  /* how often that somewhere else is right out of reach */
#define HIDE_MIN_S        0.4f   /* after a dodge it waits out of reach for a random time */
#define HIDE_MAX_S        1.3f   /*   between these, then glides back out */
#define TAUNT_CHANCE      0.35f  /* how often it wags the cone after a dodge */
#define TAUNT_WAGS        3
#define TAUNT_TILT        0.18f  /* size of a wag, as part of a full tilt */
#define TAUNT_SIDE        0.07f  /*   and of a full swing to the side */
#define CHASE_LIMIT       5      /* chased through this many dodges in a row, it gives up and */
#define SULK_S            2.5f   /*   holds the cone high out of reach this long, to rest the motors */
#define CAUGHT_S          1.2f   /* grabbed: it stops pulling this long before it tries to get away */
#define CATCH_LIMIT       8      /* still held after this many tries: fold and release */

/* ---- Motion and safety ---- */
#define CONTROL_PERIOD_MS  20
#define MOVE_SPEED         900.0f    /* ticks/s for unfolding and folding */
/* How hard it may go is set by the arm's power supply as much as by the motors:
 * at 2400 ticks/s and 40000 ticks/s^2 the motors kept up (29 dodges), and then
 * all four servos lost power in the middle of a flee. The values below are the
 * ones the first version ran 71 dodges on. Raise them only while watching the
 * supply voltage the game prints. */
#define FLEE_SPEED         2000.0f   /* ticks/s when whipping the cone away, about 175 deg/s */
#define GLIDE_MIN_SPEED    600.0f    /* it comes back out, and moves about, at a random speed */
#define GLIDE_MAX_SPEED    1500.0f   /*   between these */
#define TAUNT_SPEED        1200.0f
#define TIRED_SPEED        1000.0f   /* nothing goes faster than this while the motors are warm or the supply is sagging */
#define ACCELERATION       10000.0f  /* ticks/s^2 */
#define FLEE_ACCELERATION  20000.0f  /* ticks/s^2 when fleeing */
#define SAG_TENTHS         15        /* supply this far under its resting voltage, in 0.1 V: ease off */
#define EASE_S             5.0f      /*   for this long */
#define LIMIT_MARGIN_TICKS 30
/* A joint this far behind its target is being held: by a hand that caught the
 * cone, or by something in the way. The arm stops pulling. A moving joint
 * trails its target anyway: measured up to 642 ticks on a long flee at 2400
 * ticks/s, so allow this many seconds of travel on top. */
#define HELD_LAG_TICKS     260
#define HELD_LAG_S         0.23f
/* The arm has stopped when no joint moved more than this between two readings
 * (0.08 s apart). A hand holding it may keep it moving, so do not wait for ever. */
#define STILL_TICKS        8
#define STILL_TIMEOUT_MS   600
#define MAX_LAG_TICKS      1100      /* fault if a joint falls this far behind regardless */
#define TIRED_C            55        /* motors this warm: slow down until they cool */
#define MAX_TEMPERATURE_C  65
#define REST_TOLERANCE     200       /* arm must be folded this close to its stops to start */

#endif
