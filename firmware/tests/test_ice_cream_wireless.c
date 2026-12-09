/* Mac-side checks of the wireless ice-cream game's hardware-independent logic: `make test`.
 *
 * A small simulation stands in for the arm and the sensor: the arm follows the
 * game's target the way the firmware does, and the sensor reports the room, or
 * a hand when one is put in front of it.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "config.h"
#include "kinematics.h"
#include "slew.h"
#include "tease.h"

static int failures;
#define CHECK(condition)                                                                           \
    do                                                                                             \
    {                                                                                              \
        if (!(condition))                                                                          \
        {                                                                                          \
            failures++;                                                                            \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #condition);                            \
        }                                                                                          \
    } while (0)

static const float DT = CONTROL_PERIOD_MS / 1000.0f;
static const float READING_PERIOD_S = 0.09f; /* the hand unit sends about 11 readings a second */
/* This arm's servo limits, its folded rest pose, and the reach pose that makes. */
static const limits_t LIMITS = {{853, 729, 617, 86}, {3484, 2985, 2799, 2088}};
static const ticks_t REST = {{2168, 739, 2789, 96}};
static const ticks_t REACH = {{2168, 1903, 1824, 1098}};
static const place_t OFFER_LO = OFFER_MIN, OFFER_HI = OFFER_MAX;

typedef struct
{
    tease_t tease;
    slew_t slew;
    bool arrived, radio;
    float now_s, reading_s; /* the time, and when the newest reading arrived */
    uint32_t count;
    uint16_t mm;
    uint16_t room_mm; /* what the sensor sees with nobody reaching */
    uint16_t hand_mm; /* a hand in front of the sensor, 0 = none */
    int arrivals;     /* moves completed */
    float still_s, longest_still_s;
    float fastest; /* the highest speed it asked for */
} sim_t;

/* What a reading must be under to count as a hand, for a view this far. */
static uint16_t under(float view_mm)
{
    if (view_mm > FAR_MM)
        view_mm = FAR_MM;
    return (uint16_t)(view_mm - fmaxf(MARGIN_MM, view_mm * MARGIN_PART));
}

static bool same(const place_t *a, const place_t *b)
{
    return a->side == b->side && a->lean == b->lean && a->rise == b->rise && a->tilt == b->tilt;
}

static bool inside(const place_t *p, const place_t *lo, const place_t *hi)
{
    return p->side >= lo->side && p->side <= hi->side && p->lean >= lo->lean &&
           p->lean <= hi->lean && p->rise >= lo->rise && p->rise <= hi->rise &&
           p->tilt >= lo->tilt && p->tilt <= hi->tilt;
}

static bool anywhere(const place_t *p)
{
    return inside(p, &(place_t){-1, 0, 0, 0}, &(place_t){1, 1, 1, 1});
}

static void sim_start(sim_t *sim, uint32_t seed)
{
    place_t home = tease_home();
    ticks_t pose = tease_pose(&home, &REACH, &LIMITS);
    *sim = (sim_t){.arrived = true,
                   .radio = true,
                   .room_mm = 2000,
                   .reading_s = -1.0f}; /* readings are already coming in */
    slew_start(&sim->slew, &pose);
    tease_reset(&sim->tease, seed);
}

static void sim_step(sim_t *sim)
{
    tease_t *tease = &sim->tease;
    if (sim->radio && sim->now_s - sim->reading_s >= READING_PERIOD_S)
    {
        sim->mm = sim->hand_mm ? sim->hand_mm : sim->room_mm;
        sim->reading_s = sim->now_s;
        sim->count++;
    }
    sight_t sight = {.count = sim->count};
    if (sim->count && sim->now_s - sim->reading_s <= DATA_TIMEOUT_MS / 1000.0f)
    {
        sight.live = true;
        sight.mm = sim->mm;
        sight.age_s = sim->now_s - sim->reading_s;
    }
    tease_step(tease, sight, sim->arrived, DT);
    CHECK(anywhere(&tease->place));
    if (tease->speed > sim->fastest)
        sim->fastest = tease->speed;

    ticks_t goal, target = tease_pose(&tease->place, &REACH, &LIMITS);
    bool arrived = slew_step(&sim->slew, &target, tease->speed, FLEE_ACCELERATION, DT, &goal);
    if (tease->phase == TEASE_CAUGHT)
        arrived = sim->arrived; /* the firmware holds the arm where it was caught */
    if (arrived && !sim->arrived)
        sim->arrivals++;
    sim->still_s = arrived && sim->arrived ? sim->still_s + DT : 0;
    if (sim->still_s > sim->longest_still_s)
        sim->longest_still_s = sim->still_s;
    sim->arrived = arrived;
    sim->now_s += DT;
}

static void run(sim_t *sim, float seconds)
{
    for (float end = sim->now_s + seconds; sim->now_s < end;)
        sim_step(sim);
}

/* Run until the game reaches `phase`; false if it has not within `seconds`. */
static bool run_until(sim_t *sim, tease_phase_t phase, float seconds)
{
    for (float end = sim->now_s + seconds; sim->now_s < end;)
    {
        sim_step(sim);
        if (sim->tease.phase == phase)
            return true;
    }
    return false;
}

/* A game holding the cone out, long enough to have taken in the view. */
static void offering(sim_t *sim, uint32_t seed)
{
    sim_start(sim, seed);
    for (;;)
    {
        CHECK(run_until(sim, TEASE_OFFER, 30.0f));
        float left = sim->tease.wait_s - sim->tease.phase_s;
        if (left > SETTLE_S + 4 * READING_PERIOD_S)
            break;
        run(sim, left + DT);
    }
    run(sim, SETTLE_S + 2 * READING_PERIOD_S);
    CHECK(sim->tease.phase == TEASE_OFFER);
}

/* Every place the cone can be told to go is a pose the arm can hold, clear of
 * the table, by the arm model the tap test uses. A straight move between two
 * places passes only through other places, so the moves are clear too. */
static void test_places(void)
{
    const float floor_m = 0.14f;
    for (int s = -2; s <= 2; s++)
        for (int l = 0; l <= 4; l++)
            for (int r = 0; r <= 4; r++)
                for (int t = 0; t <= 4; t++)
                {
                    place_t place = {s / 2.0f, l / 4.0f, r / 4.0f, t / 4.0f};
                    ticks_t pose = tease_pose(&place, &REACH, &LIMITS);
                    vec3_t elbow, wrist, tip;
                    joints_t joints = ticks_to_joints(&LIMITS, &pose);
                    arm_fk(&joints, &elbow, &wrist, &tip);
                    CHECK(within_limits(&LIMITS, &pose,
                                        LIMIT_MARGIN_TICKS +
                                            20)); /* nowhere near a stop, so nothing was clipped */
                    CHECK(elbow.z >= floor_m && wrist.z >= floor_m && tip.z >= floor_m);
                    CHECK(hypotf(tip.x, tip.y) >= 0.10f); /* and never back over its own base */
                }

    /* The reach pose itself, and the moves away from it. */
    place_t place = {0, 0, 0, 0};
    ticks_t pose = tease_pose(&place, &REACH, &LIMITS);
    CHECK(pose.t[PAN] == 2168 && pose.t[LIFT] == 1903 && pose.t[ELBOW] == 1824 &&
          pose.t[WRIST] == 1098);
    place = (place_t){-1, 1, 1, 1};
    pose = tease_pose(&place, &REACH, &LIMITS);
    CHECK(pose.t[PAN] == 2168 - 700 && pose.t[LIFT] == 1903 - 455 &&
          pose.t[ELBOW] == 1824 + 455 - 842 && pose.t[WRIST] == 1098 + 842 - 945);
    /* A pose is clipped to the servos' limits whatever is asked. */
    ticks_t edge = {{3400, 1903, 1824, 1098}};
    place = (place_t){1, 0, 0, 0};
    CHECK(tease_pose(&place, &edge, &LIMITS).t[PAN] == 3484 - LIMIT_MARGIN_TICKS);

    /* Low, and toward the customer: where it offers is under 30 cm and over 30 cm out. */
    for (int corner = 0; corner < 8; corner++)
    {
        place = (place_t){0, corner & 1 ? OFFER_HI.lean : 0, corner & 2 ? OFFER_HI.rise : 0,
                          corner & 4 ? OFFER_HI.tilt : 0};
        pose = tease_pose(&place, &REACH, &LIMITS);
        vec3_t tip;
        joints_t joints = ticks_to_joints(&LIMITS, &pose);
        arm_fk(&joints, NULL, NULL, &tip);
        CHECK(tip.z < 0.30f && tip.x > 0.30f);
    }
    /* Unfolding and folding stay clear as well. */
    place_t home = tease_home(), away = tease_away();
    ticks_t home_pose = tease_pose(&home, &REACH, &LIMITS);
    CHECK(inside(&home, &OFFER_LO, &OFFER_HI) && anywhere(&away));
    CHECK(path_clear(&LIMITS, &REST, &home_pose, 0.12f));
    CHECK(tease_apart(&home, &away) > 20.0f && tease_apart(&home, &home) == 0.0f);
}

/* Nobody there: it keeps moving the cone about by itself, mostly low and held
 * out, now and then right away, and never dodges. */
static void test_restless(void)
{
    for (uint32_t seed = 1; seed <= 5; seed++)
    {
        sim_t sim;
        sim_start(&sim, seed);
        int offers = 0, low = 0, high = 0;
        place_t last = sim.tease.place;
        float slowest = 1e9f;
        for (float end = 120.0f; sim.now_s < end;)
        {
            tease_phase_t before = sim.tease.phase;
            sim_step(&sim);
            CHECK(sim.tease.phase == TEASE_OFFER || sim.tease.phase == TEASE_GLIDE);
            if (sim.tease.phase == TEASE_GLIDE && sim.tease.speed < slowest)
                slowest = sim.tease.speed;
            if (before != TEASE_GLIDE || sim.tease.phase != TEASE_OFFER)
                continue;
            offers++;
            CHECK(!same(&sim.tease.place, &last));
            last = sim.tease.place;
            if (inside(&sim.tease.place, &OFFER_LO, &OFFER_HI))
                low++;
            else
                high++;
        }
        CHECK(sim.tease.dodges == 0 && sim.tease.catches == 0);
        CHECK(offers >= 50);                /* a new place every couple of seconds */
        CHECK(low > 2 * high && high >= 3); /* mostly offering, sometimes pulling right away */
        CHECK(sim.longest_still_s <= OFFER_MAX_S + 0.1f); /* never a sitting target for long */
        CHECK(slowest >= GLIDE_MIN_SPEED && sim.fastest <= GLIDE_MAX_SPEED &&
              sim.fastest - slowest > 600.0f);
    }
}

/* A customer sitting in the sensor's view is part of the view, not a hand:
 * only something nearer than that sets it off. */
static void test_view(void)
{
    sim_t sim;
    sim_start(&sim, 3);
    sim.room_mm = 420;
    run(&sim, 60.0f);
    CHECK(sim.tease.dodges == 0);

    sim_start(&sim, 3);
    sim.room_mm = 420;
    for (;;)
    {
        CHECK(run_until(&sim, TEASE_OFFER, 30.0f));
        if (sim.tease.wait_s > 1.5f)
            break;
        run(&sim, sim.tease.wait_s);
    }
    run(&sim, SETTLE_S + 2 * READING_PERIOD_S);
    CHECK(tease_limit(&sim.tease) == under(420) &&
          under(420) == 420 - 42); /* a tenth nearer than the view */
    sim.hand_mm = 385;             /* shifting in the chair: not enough */
    run(&sim, 2 * READING_PERIOD_S);
    CHECK(sim.tease.phase == TEASE_OFFER && sim.tease.dodges == 0);
    sim.hand_mm = 340; /* reaching */
    run(&sim, READING_PERIOD_S + 2 * DT);
    CHECK(sim.tease.phase == TEASE_FLEE && sim.tease.dodges == 1 && sim.tease.seen_mm == 340);

    /* A far view is no clearer than FAR_MM, and a near one still leaves the margin. */
    offering(&sim, 4);
    CHECK(tease_limit(&sim.tease) == under(FAR_MM));
    sim_start(&sim, 4);
    sim.room_mm = 300;
    CHECK(run_until(&sim, TEASE_GLIDE, 10.0f) && run_until(&sim, TEASE_OFFER, 10.0f));
    run(&sim, SETTLE_S + 2 * READING_PERIOD_S);
    CHECK(tease_limit(&sim.tease) == under(300) && under(300) == 300 - MARGIN_MM);

    /* Something in the way when it arrives, which then leaves: the view opens up. */
    sim_start(&sim, 5);
    sim.hand_mm = 500;
    for (;;)
    {
        CHECK(run_until(&sim, TEASE_GLIDE, 10.0f) && run_until(&sim, TEASE_OFFER, 10.0f));
        if (sim.tease.wait_s > 1.5f)
            break;
    }
    run(&sim, SETTLE_S + 2 * READING_PERIOD_S);
    CHECK(tease_limit(&sim.tease) == under(500));
    sim.hand_mm = 0;
    run(&sim, 2 * READING_PERIOD_S);
    CHECK(tease_limit(&sim.tease) == under(FAR_MM) && sim.tease.dodges == 0);
}

/* A hand reaching for the cone: it is whipped a long way away at once, waits,
 * and comes back out low. */
static void test_dodge(void)
{
    int taunts = 0, left = 0, right = 0;
    float total_cm = 0;
    for (uint32_t seed = 1; seed <= 40; seed++)
    {
        sim_t sim;
        offering(&sim, seed);
        place_t was = sim.tease.place;
        sim.hand_mm = 300;
        run(&sim, READING_PERIOD_S + 2 * DT); /* one reading is enough */
        CHECK(sim.tease.phase == TEASE_FLEE && sim.tease.dodges == 1 && sim.tease.seen_mm == 300);
        CHECK(sim.tease.speed == FLEE_SPEED && tease_limit(&sim.tease) == 0);
        place_t to = sim.tease.place;
        CHECK(tease_apart(&was, &to) > 12.0f); /* never a short hop */
        total_cm += tease_apart(&was, &to);
        if (to.side < was.side)
            left++;
        else
            right++;
        sim.hand_mm = 0;

        /* It may wag the cone where it stopped, staying close to that place. */
        for (float end = sim.now_s + 3.0f; sim.now_s < end && sim.tease.phase != TEASE_HIDE;)
        {
            sim_step(&sim);
            if (sim.tease.phase != TEASE_TAUNT)
                continue;
            if (sim.tease.wags == TAUNT_WAGS - 1 && sim.tease.phase_s == 0)
                taunts++;
            CHECK(same(&sim.tease.anchor, &to) && tease_apart(&sim.tease.place, &to) < 6.0f);
        }
        CHECK(sim.tease.phase == TEASE_HIDE && same(&sim.tease.place, &to));
        CHECK(sim.tease.wait_s >= HIDE_MIN_S && sim.tease.wait_s <= HIDE_MAX_S);
        CHECK(run_until(&sim, TEASE_GLIDE, HIDE_MAX_S + 0.1f));
        CHECK(inside(&sim.tease.place, &OFFER_LO, &OFFER_HI));
        CHECK(run_until(&sim, TEASE_OFFER, 3.0f) && sim.tease.dodges == 1 && sim.tease.chased == 0);
    }
    CHECK(total_cm / 40 > 22.0f);       /* on average a good long way */
    CHECK(left >= 8 && right >= 8);     /* and not always the same way */
    CHECK(taunts >= 6 && taunts <= 24); /* sometimes, not every time */
}

/* While the cone is on the move only something very near counts, since the view is sweeping past. */
static void test_snatch(void)
{
    sim_t sim;
    sim_start(&sim, 2);
    CHECK(run_until(&sim, TEASE_GLIDE, 10.0f));
    CHECK(tease_limit(&sim.tease) == NEAR_MM);
    sim.hand_mm = NEAR_MM + 80;
    run(&sim, 2 * READING_PERIOD_S);
    CHECK(sim.tease.dodges == 0);
    CHECK(run_until(&sim, TEASE_OFFER, 3.0f) && run_until(&sim, TEASE_GLIDE, 10.0f));
    sim.hand_mm = NEAR_MM - 20;
    run(&sim, READING_PERIOD_S + 2 * DT);
    CHECK(sim.tease.phase == TEASE_FLEE && sim.tease.dodges == 1);
}

/* A reading from before the arm stopped shows the room sweeping past: it is
 * neither a hand nor the view from here. */
static void test_settle(void)
{
    sim_t sim;
    sim_start(&sim, 6);
    CHECK(run_until(&sim, TEASE_GLIDE, 10.0f) && run_until(&sim, TEASE_OFFER, 10.0f));
    sim.reading_s = sim.now_s - 2 * READING_PERIOD_S; /* a reading arrives just as it stops */
    sim.hand_mm = 400;
    uint32_t readings = sim.count;
    sim_step(&sim);
    CHECK(sim.count == readings + 1);
    sim.hand_mm = 0;
    run(&sim, SETTLE_S + 2 * READING_PERIOD_S);
    CHECK(sim.tease.dodges == 0 && tease_limit(&sim.tease) == under(2000));

    /* Something very near is a hand all the same: it followed the cone here. */
    sim_start(&sim, 6);
    CHECK(run_until(&sim, TEASE_GLIDE, 10.0f) && run_until(&sim, TEASE_OFFER, 10.0f));
    sim.reading_s = sim.now_s - 2 * READING_PERIOD_S;
    sim.hand_mm = 100;
    sim_step(&sim);
    CHECK(sim.tease.phase == TEASE_FLEE && sim.tease.dodges == 1);
}

/* A hand that follows the cone everywhere: it keeps running, then gives up and
 * holds the cone high for a rest, whatever the hand does. */
static void test_chase(void)
{
    sim_t sim;
    offering(&sim, 7);
    sim.hand_mm = 60;
    CHECK(run_until(&sim, TEASE_SULK, 30.0f));
    CHECK(sim.tease.dodges == CHASE_LIMIT + 1);
    place_t away = tease_away();
    CHECK(same(&sim.tease.place, &away) && tease_limit(&sim.tease) == 0);
    float started = sim.now_s;
    while (sim.tease.phase == TEASE_SULK && sim.now_s < started + 20.0f)
    {
        if (sim.now_s > started + 1.0f)
            tease_poke(&sim.tease); /* nothing rouses it */
        sim_step(&sim);
    }
    CHECK(sim.now_s - started >= SULK_S && sim.now_s - started < SULK_S + 1.5f);
    CHECK(sim.tease.phase == TEASE_GLIDE && sim.tease.dodges == CHASE_LIMIT + 1);

    /* A quiet moment in between and the count starts again. */
    offering(&sim, 8);
    for (int reach = 0; reach < 3 * CHASE_LIMIT; reach++)
    {
        sim.hand_mm = 60;
        CHECK(run_until(&sim, TEASE_FLEE, 20.0f));
        sim.hand_mm = 0;
        CHECK(run_until(&sim, TEASE_OFFER, 20.0f));
        run(&sim, SETTLE_S + 2 * READING_PERIOD_S);
    }
    CHECK(sim.tease.dodges >= 3 * CHASE_LIMIT);
}

/* The radio goes quiet: the cone is held high until readings come back. */
static void test_blind(void)
{
    sim_t sim;
    offering(&sim, 9);
    sim.radio = false;
    run(&sim, DATA_TIMEOUT_MS / 1000.0f + 0.1f);
    place_t away = tease_away();
    CHECK(sim.tease.phase == TEASE_SULK && same(&sim.tease.place, &away));
    run(&sim, 2.0f);
    CHECK(sim.tease.phase == TEASE_SULK && sim.arrived && sim.tease.dodges == 0);
    sim.radio = true;
    run(&sim, READING_PERIOD_S + 2 * DT);
    CHECK(sim.tease.phase == TEASE_GLIDE && inside(&sim.tease.place, &OFFER_LO, &OFFER_HI));
}

/* The console's fake hand. */
static void test_poke(void)
{
    sim_t sim;
    offering(&sim, 10);
    tease_poke(&sim.tease);
    sim_step(&sim);
    CHECK(sim.tease.phase == TEASE_FLEE && sim.tease.dodges == 1);
    tease_poke(&sim.tease); /* already running: nothing more to do */
    CHECK(!sim.tease.poked);
    CHECK(run_until(&sim, TEASE_HIDE, 3.0f));
    tease_poke(&sim.tease);
    sim_step(&sim);
    CHECK(sim.tease.phase == TEASE_FLEE && sim.tease.dodges == 2);
}

/* Caught: it stops pulling for a moment, then tries to get away. */
static void test_caught(void)
{
    sim_t sim;
    offering(&sim, 11);
    sim.hand_mm = 50;
    CHECK(run_until(&sim, TEASE_FLEE, 1.0f));
    place_t heading = sim.tease.place;
    tease_caught(&sim.tease);
    CHECK(sim.tease.phase == TEASE_CAUGHT && sim.tease.catches == 1 && sim.tease.held == 1);
    CHECK(tease_limit(&sim.tease) == 0);
    run(&sim, CAUGHT_S - 2 * DT);
    CHECK(sim.tease.phase == TEASE_CAUGHT && sim.tease.dodges == 1);
    run(&sim, 3 * DT);
    CHECK(sim.tease.phase == TEASE_FLEE &&
          sim.tease.dodges == 1); /* an escape, not another dodge */
    CHECK(tease_apart(&heading, &sim.tease.place) > 12.0f);
    tease_caught(&sim.tease); /* still held */
    CHECK(sim.tease.held == 2 && sim.tease.catches == 2);
    sim.hand_mm = 0;
    CHECK(run_until(&sim, TEASE_FLEE, CAUGHT_S + 0.1f));
    for (float end = sim.now_s + 3.0f; sim.now_s < end && sim.tease.phase == TEASE_FLEE;)
        sim_step(&sim);
    CHECK(sim.tease.held == 0 && sim.tease.catches == 2); /* got away */
}

int main(void)
{
    test_places();
    test_restless();
    test_view();
    test_dodge();
    test_snatch();
    test_settle();
    test_chase();
    test_blind();
    test_poke();
    test_caught();
    printf(failures ? "wireless ice cream: %d check(s) FAILED\n"
                    : "wireless ice cream: all checks passed\n",
           failures);
    return failures != 0;
}
