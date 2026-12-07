/* The vendor's tricks: where the cone should be, given one distance reading at
 * a time from the sensor on the hand.
 *
 * The cone is held out low, somewhere different every time, and never for
 * long: if nobody reaches for it, it moves anyway, now and then right out of
 * reach. A hand coming near makes it whip away to a far place picked at
 * random. There it may wag the cone, waits a moment, and glides back out. A
 * hand that follows it makes it run again; chased too long, it gives up for a
 * while and holds the cone high. Caught, it stops pulling, then tries to get
 * away.
 *
 * Portable C, no hardware access; also compiled on the Mac for tests.
 */
#ifndef TEASE_H
#define TEASE_H

#include <stdbool.h>
#include <stdint.h>

#include "arm.h"

/* Where the cone is: how much of each of config.h's four moves away from REACH.
 * side -1..1; lean, rise and tilt 0..1. */
typedef struct { float side, lean, rise, tilt; } place_t;

/* The newest reading from the sensor on the hand. */
typedef struct {
    bool live;        /* false when the radio has gone quiet */
    uint16_t mm;
    float age_s;      /* how long ago it arrived */
    uint32_t count;   /* readings received so far: tells a new one from a repeat */
} sight_t;

typedef enum {
    TEASE_OFFER,    /* holding the cone still, watching */
    TEASE_GLIDE,    /* moving it somewhere new with nobody reaching, watching for anything very near */
    TEASE_FLEE,     /* whipping it away from a hand; the sensor is ignored */
    TEASE_TAUNT,    /* wagging it, out of reach */
    TEASE_HIDE,     /* waiting out of reach, watching */
    TEASE_SULK,     /* held high, ignoring everyone: chased too long, or the radio is quiet */
    TEASE_CAUGHT,   /* someone has hold of it: not pulling */
} tease_phase_t;

typedef struct {
    tease_phase_t phase;
    place_t place;         /* where the cone is, or is heading */
    place_t anchor;        /* the place a taunt wags around */
    float speed;           /* how fast to go there, ticks/s */
    float phase_s;         /* time spent in this phase */
    float wait_s;          /* how long this hold lasts */
    int wags;              /* wags still to do */
    uint16_t view_mm;      /* what the sensor saw from here on arriving; UINT16_MAX until it has looked */
    uint16_t seen_mm;      /* the reading that set off the latest dodge */
    uint32_t seen_count;   /* the newest reading already looked at */
    uint32_t dodges;       /* times it fled from a hand */
    uint32_t catches;      /* times it was caught */
    int chased;            /* dodges in a row, without a quiet moment in between */
    int held;              /* catches in a row, without getting away in between */
    uint32_t random;
    bool poked;
} tease_t;

/* Call with the arm at the home place: opens the shop there. */
void tease_reset(tease_t *tease, uint32_t seed);
/* Advance one time step. `arrived` says the arm has reached the pose for
 * `tease->place` and stopped there. */
void tease_step(tease_t *tease, sight_t sight, bool arrived, float dt);
/* Pretend a hand just reached in, to test the dodging with nobody there. */
void tease_poke(tease_t *tease);
/* The arm could not follow: something has hold of the cone. */
void tease_caught(tease_t *tease);
/* A reading under this counts as a hand right now. 0 = it is not looking. */
uint16_t tease_limit(const tease_t *tease);
const char *tease_phase_name(const tease_t *tease);

/* Roughly how far apart two places are for the cone, in cm. */
float tease_apart(const place_t *a, const place_t *b);
place_t tease_home(void);
place_t tease_away(void);
/* The arm pose for a place, kept inside the servos' limits. `reach` is the pose of place {0, 0, 0, 0}. */
ticks_t tease_pose(const place_t *place, const ticks_t *reach, const limits_t *limits);

#endif
