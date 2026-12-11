#include "tease.h"

#include <math.h>

#include "config.h"

enum
{
    NONE_MM = UINT16_MAX
};

typedef struct
{
    place_t min, max;
} zone_t;
static const zone_t EVERYWHERE = {{-1.0f, 0.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 1.0f, 1.0f}};
static const zone_t OFFERING = {OFFER_MIN, OFFER_MAX};
static const place_t HOME = HOME_PLACE;
static const place_t AWAY = AWAY_PLACE;

static float clampf(float value, float lo, float hi)
{
    if (value < lo)
        return lo;
    if (value > hi)
        return hi;

    return value;
}

// A number from 0 up to (not including) 1.
static float random_unit(tease_t *tease)
{
    uint32_t x = tease->random;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    tease->random = x;
    return (float)(x >> 8) / 16777216.0f;
}

static float random_between(tease_t *tease, float lo, float hi)
{
    return lo + random_unit(tease) * (hi - lo);
}

static place_t random_place(tease_t *tease, const zone_t *zone)
{
    return (place_t){random_between(tease, zone->min.side, zone->max.side),
                     random_between(tease, zone->min.lean, zone->max.lean),
                     random_between(tease, zone->min.rise, zone->max.rise),
                     random_between(tease, zone->min.tilt, zone->max.tilt)};
}

float tease_apart(const place_t *a, const place_t *b)
{
    static const float travel[4] = TRAVEL_CM;
    float side = (a->side - b->side) * travel[0];
    float lean = (a->lean - b->lean) * travel[1];
    float rise = (a->rise - b->rise) * travel[2];
    float tilt = (a->tilt - b->tilt) * travel[3];
    return sqrtf(side * side + lean * lean + rise * rise + tilt * tilt);
}

// The furthest from here of a few places picked at random in the zone: a long
// way off, and never predictable.
static place_t far_place(tease_t *tease, const zone_t *zone, int picks)
{
    place_t best = random_place(tease, zone);
    for (int i = 1; i < picks; i++)
    {
        place_t other = random_place(tease, zone);
        if (tease_apart(&other, &tease->place) > tease_apart(&best, &tease->place))
            best = other;
    }
    return best;
}

static void enter(tease_t *tease, tease_phase_t phase)
{
    tease->phase = phase;
    tease->phase_s = 0;
    tease->view_mm = NONE_MM;
}

static void go_to(tease_t *tease, place_t place, tease_phase_t phase, float speed)
{
    tease->place = place;
    tease->speed = speed;
    enter(tease, phase);
}

// Readings under this are nearer than the view from here by the margin.
static uint16_t limit_under(uint16_t view_mm)
{
    float view = view_mm < FAR_MM ? view_mm : FAR_MM;
    float limit = view - fmaxf(MARGIN_MM, view * MARGIN_PART);
    return (uint16_t)(limit > NEAR_MM ? limit : NEAR_MM);
}

// Is this reading, taken with the cone standing still, a hand? The first look
// from a new place is taken as the view from there.
static bool hand_seen(tease_t *tease, uint16_t mm)
{
    if (mm < NEAR_MM)
        return true;
    if (tease->view_mm == NONE_MM || mm > tease->view_mm)
    {
        tease->view_mm = mm;  // a view that opens up is whatever was in the way leaving
        return false;
    }
    return mm < limit_under(tease->view_mm);
}

static bool watching(const tease_t *tease)
{
    return tease->phase == TEASE_OFFER || tease->phase == TEASE_GLIDE ||
           tease->phase == TEASE_TAUNT || tease->phase == TEASE_HIDE;
}

// Hold the cone high and ignore everyone for a while.
static void sulk(tease_t *tease, float seconds)
{
    tease->chased = 0;
    tease->poked = false;
    tease->wait_s = seconds;
    go_to(tease, AWAY, TEASE_SULK, FLEE_SPEED);
}

static void flee(tease_t *tease, uint16_t seen_mm)
{
    tease->seen_mm = seen_mm;
    tease->dodges++;
    tease->poked = false;
    if (++tease->chased > CHASE_LIMIT)
        sulk(tease, SULK_S);
    else
        go_to(tease, far_place(tease, &EVERYWHERE, 4), TEASE_FLEE, FLEE_SPEED);
}

// Move with nobody reaching, at whatever speed takes its fancy.
static void glide(tease_t *tease, const zone_t *zone)
{
    go_to(tease, far_place(tease, zone, 2), TEASE_GLIDE,
          random_between(tease, GLIDE_MIN_SPEED, GLIDE_MAX_SPEED));
}

static void hide(tease_t *tease)
{
    tease->wait_s = random_between(tease, HIDE_MIN_S, HIDE_MAX_S);
    enter(tease, TEASE_HIDE);
}

// The next wag: tilt one way, then the other, and finish where it started.
static void wag(tease_t *tease)
{
    float way = tease->wags % 2 ? 1.0f : -1.0f;
    tease->place = tease->anchor;
    if (tease->wags > 0)
    {
        tease->place.tilt = clampf(tease->anchor.tilt + way * TAUNT_TILT, 0.0f, 1.0f);
        tease->place.side = clampf(tease->anchor.side - way * TAUNT_SIDE, -1.0f, 1.0f);
    }
    tease->wags--;
}

void tease_reset(tease_t *tease, uint32_t seed)
{
    *tease = (tease_t){
        .place = HOME, .anchor = HOME, .speed = GLIDE_MIN_SPEED, .random = seed ? seed : 1};
    tease->wait_s = random_between(tease, OFFER_MIN_S, OFFER_MAX_S);
    enter(tease, TEASE_OFFER);
}

void tease_poke(tease_t *tease)
{
    if (watching(tease))
        tease->poked = true;
}

void tease_caught(tease_t *tease)
{
    tease->catches++;
    tease->held++;
    tease->poked = false;
    enter(tease, TEASE_CAUGHT);
}

uint16_t tease_limit(const tease_t *tease)
{
    if (!watching(tease))
        return 0;
    bool still = tease->phase == TEASE_OFFER || tease->phase == TEASE_HIDE;
    return still && tease->view_mm != NONE_MM ? limit_under(tease->view_mm) : NEAR_MM;
}

const char *tease_phase_name(const tease_t *tease)
{
    static const char *const names[] = {"offer", "glide", "flee",  "taunt",
                                        "hide",  "sulk",  "caught"};
    return names[tease->phase];
}

place_t tease_home(void)
{
    return HOME;
}

place_t tease_away(void)
{
    return AWAY;
}

void tease_step(tease_t *tease, sight_t sight, bool arrived, float dt)
{
    tease->phase_s += dt;
    // Each reading counts once. To be compared with the view from here it must
    // also have been taken since the arm stopped, or it shows the room sweeping
    // past. Something very near is a hand either way.
    bool fresh = sight.live && sight.count != tease->seen_count;
    bool settled = fresh && sight.age_s < tease->phase_s - SETTLE_S;
    if (sight.live)
        tease->seen_count = sight.count;

    if (watching(tease) && !sight.live)
    {  // cannot see: keep the cone out of reach until it can
        sulk(tease, 0);
        return;
    }

    switch (tease->phase)
    {
    case TEASE_OFFER:
    case TEASE_HIDE:
        if (tease->poked || (fresh && sight.mm < NEAR_MM) ||
            (settled && hand_seen(tease, sight.mm)))
        {
            flee(tease, sight.mm);
        }
        else if (tease->phase_s >= tease->wait_s)
        {
            // Nobody came. Out of hiding it goes back to offering; from an offer
            // it moves along, sometimes right away from the customer.
            bool psych = tease->phase == TEASE_OFFER && random_unit(tease) < PSYCH_CHANCE;
            tease->chased = 0;
            glide(tease, psych ? &EVERYWHERE : &OFFERING);
        }
        break;
    case TEASE_GLIDE:
        if (tease->poked || (fresh && sight.mm < NEAR_MM))
        {
            flee(tease, sight.mm);  // snatch it away
        }
        else if (arrived)
        {
            tease->wait_s = random_between(tease, OFFER_MIN_S, OFFER_MAX_S);
            enter(tease, TEASE_OFFER);
        }
        break;
    case TEASE_FLEE:
        if (!arrived)
            break;
        tease->held = 0;  // got away
        if (random_unit(tease) < TAUNT_CHANCE)
        {
            tease->anchor = tease->place;
            tease->wags = TAUNT_WAGS;
            tease->speed = TAUNT_SPEED;
            enter(tease, TEASE_TAUNT);
            wag(tease);
        }
        else
        {
            hide(tease);
        }
        break;
    case TEASE_TAUNT:
        if (tease->poked || (fresh && sight.mm < NEAR_MM))
            flee(tease, sight.mm);
        else if (arrived && tease->wags < 0)
            hide(tease);
        else if (arrived)
            wag(tease);
        break;
    case TEASE_SULK:
        if (!arrived || !sight.live)
            tease->phase_s = 0;  // the wait starts once it is up there and can see
        else if (tease->phase_s >= tease->wait_s)
            glide(tease, &OFFERING);
        break;
    case TEASE_CAUGHT:
        if (tease->phase_s >= CAUGHT_S)
            go_to(tease, far_place(tease, &EVERYWHERE, 4), TEASE_FLEE, FLEE_SPEED);
        break;
    }
}

ticks_t tease_pose(const place_t *place, const ticks_t *reach, const limits_t *limits)
{
    static const int16_t side[ARM_JOINTS] = SIDE_TICKS;
    static const int16_t lean[ARM_JOINTS] = LEAN_TICKS;
    static const int16_t rise[ARM_JOINTS] = RISE_TICKS;
    static const int16_t tilt[ARM_JOINTS] = TILT_TICKS;
    ticks_t pose;
    for (int j = 0; j < ARM_JOINTS; j++)
    {
        float ticks = reach->t[j] + place->side * side[j] + place->lean * lean[j] +
                      place->rise * rise[j] + place->tilt * tilt[j];
        pose.t[j] = (int16_t)lroundf(clampf(ticks, limits->min[j] + LIMIT_MARGIN_TICKS,
                                            limits->max[j] - LIMIT_MARGIN_TICKS));
    }
    return pose;
}
