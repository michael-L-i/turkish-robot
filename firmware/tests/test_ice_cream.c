// Mac-side checks of the ice-cream game's hardware-independent logic: `make test`.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "config.h"
#include "evade.h"
#include "slew.h"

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
#define NEAR(a, b, tolerance) (fabsf((a) - (b)) <= (tolerance))

static const float DT = CONTROL_PERIOD_MS / 1000.0f;
static const uint16_t NOTHING[QUADS] = {UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX};
// This arm's servo limits and folded rest pose.
static const limits_t LIMITS = {{853, 729, 617, 86}, {3484, 2985, 2799, 2088}};
static const ticks_t REST = {{2168, 739, 2789, 96}};
static const ticks_t OFFER = {{2168, 1639, 1389, 996}};

// Quadrant readings: left column is k = 0, 2; top row is k = 0, 1.
static threat_t see(uint16_t q0, uint16_t q1, uint16_t q2, uint16_t q3)
{
    reading_t quads[QUADS] = {{q0, q0 != 0}, {q1, q1 != 0}, {q2, q2 != 0}, {q3, q3 != 0}};
    return threat_from(quads, NOTHING);
}

static void run(evade_t *evade, threat_t threat, float seconds)
{
    for (float t = 0; t < seconds; t += DT)
        evade_step(evade, threat, DT);
}

static void test_threat(void)
{
    CHECK(quad_center_spad(0) == 128 + 8 * 4 + 3 && quad_center_spad(3) == 127 - 8 * 12 - 3);
    CHECK(see(0, 0, 0, 0).level == 0);          // nothing valid
    CHECK(see(900, 900, 900, 900).level == 0);  // only the ceiling
    CHECK(see(20, 20, 20, 20).level == 0);      // too close to be real
    threat_t left = see(300, 0, 300, 0);
    CHECK(left.level > 0.5f && left.x == -SIDE_SIGN && left.y == 0);
    threat_t top = see(300, 300, 0, 0);
    CHECK(top.x == 0 && top.y == -BACK_SIGN);
    threat_t centre = see(300, 300, 300, 300);
    CHECK(centre.x == 0 && centre.y == 0);
    // A higher hand is nearer the cone, so it matters more; a low one still counts a little.
    CHECK(see(450, 0, 0, 0).level > see(200, 0, 0, 0).level);
    CHECK(see(MIN_MM + 5, 0, 0, 0).level == MIN_THREAT);

    // The cone hangs over quadrant 1 at 300 mm: readings near it are not a hand, lower ones are.
    const uint16_t with_cone[QUADS] = {UINT16_MAX, 300, UINT16_MAX, UINT16_MAX};
    reading_t quads[QUADS] = {{0, false}, {280, true}, {0, false}, {0, false}};
    CHECK(threat_from(quads, with_cone).level == 0);
    quads[1].mm = 250;
    CHECK(threat_from(quads, with_cone).level > 0.9f);
}

static void test_evade(void)
{
    evade_t evade;
    threat_t left = {1, -1, 0}, right = {1, 1, 0}, customer = {1, 0, 1}, behind = {1, 0, -1},
             under = {1, 0, 0}, none = {0, 0, 0};

    evade_reset(&evade);
    run(&evade, left, 0.1f);  // hand on the left: up, right and back
    CHECK(evade.dodge.side > 0.4f && evade.dodge.up > 0.4f && evade.dodge.back > 0.4f);
    evade_reset(&evade);
    run(&evade, right, 0.1f);
    CHECK(evade.dodge.side < -0.4f && evade.dodge.up > 0.4f);
    evade_reset(&evade);
    run(&evade, customer, 0.1f);  // reaching in from the front: back, up, swerve
    CHECK(evade.dodge.back > 0.4f && evade.dodge.up > 0.4f && fabsf(evade.dodge.side) > 0.4f);
    evade_reset(&evade);
    run(&evade, behind, 0.1f);  // hand on the arm's side: do not back into it
    CHECK(evade.dodge.back == 0 && evade.dodge.up > 0.4f);
    evade_reset(&evade);
    run(&evade, under, 1.0f);  // never past the end of its travel
    CHECK(evade.dodge.up == 1.0f && evade.dodge.back == 1.0f && fabsf(evade.dodge.side) == 1.0f);
    evade_reset(&evade);
    run(&evade, (threat_t){0.2f, -1, 0}, 0.1f);  // a low hand moves it less
    CHECK(evade.dodge.side > 0.05f && evade.dodge.side < 0.2f);

    // Hand gone: hold, then drift back to the offer pose.
    evade_reset(&evade);
    run(&evade, left, 0.1f);
    float dodged = evade.dodge.side;
    run(&evade, none, HOLD_S - 0.1f);
    CHECK(evade.dodge.side == dodged);
    run(&evade, none, 0.2f + 1.0f / RETURN_PER_S);
    CHECK(evade.dodge.side == 0 && evade.dodge.up == 0 && evade.dodge.back == 0);

    // Pinned at the sideways limit: escape over the top to the other side, ignoring the hand on the way.
    evade_reset(&evade);
    run(&evade, left, 0.3f);
    CHECK(evade.dodge.side == 1.0f);
    run(&evade, left, CORNERED_S + 0.05f);
    CHECK(evade.dodge.side == -1.0f && evade.dodge.up == 1.0f);
    run(&evade, left, ESCAPE_S * 0.4f);
    CHECK(evade.dodge.side == -1.0f);
    run(&evade, left, ESCAPE_S);  // then it reacts again
    CHECK(evade.dodge.side > -1.0f);
}

static void test_pose(void)
{
    static const int16_t side[] = SIDE_TICKS;
    static const int16_t up[] = UP_TICKS;
    static const int16_t back[] = BACK_TICKS;
    dodge_t none = {0, 0, 0}, all = {1, 1, 1};
    ticks_t pose = dodge_pose(&none, &OFFER, &LIMITS);
    for (int j = 0; j < ARM_JOINTS; j++)
        CHECK(pose.t[j] == OFFER.t[j]);
    pose = dodge_pose(&all, &OFFER, &LIMITS);
    for (int j = 0; j < ARM_JOINTS; j++)
        CHECK(pose.t[j] == OFFER.t[j] + side[j] + up[j] + back[j]);
    // Never commanded past a servo's limit.
    ticks_t edge = OFFER;
    edge.t[PAN] = LIMITS.max[PAN] - 100;
    pose = dodge_pose(&(dodge_t){1, 0, 0}, &edge, &LIMITS);
    CHECK(pose.t[PAN] == LIMITS.max[PAN] - LIMIT_MARGIN_TICKS);
}

static void test_slew(void)
{
    slew_t slew;
    ticks_t goal = REST;
    ticks_t previous = REST;
    slew_start(&slew, &REST);
    int ticks = 0;
    bool arrived = false;
    while (!arrived && ticks < 1000)
    {
        arrived = slew_step(&slew, &OFFER, MOVE_SPEED, ACCELERATION, DT, &goal);
        for (int j = 0; j < ARM_JOINTS; j++)  // speed limit, on every joint
            CHECK(abs(goal.t[j] - previous.t[j]) <= MOVE_SPEED * DT + 1.0f);
        // Straight line: lift has covered the same fraction of its journey as elbow.
        float lift = (float)(goal.t[LIFT] - REST.t[LIFT]) / (OFFER.t[LIFT] - REST.t[LIFT]);
        float elbow = (float)(goal.t[ELBOW] - REST.t[ELBOW]) / (OFFER.t[ELBOW] - REST.t[ELBOW]);
        CHECK(NEAR(lift, elbow, 0.01f));
        previous = goal;
        ticks++;
    }
    CHECK(arrived && slew.speed == 0);
    for (int j = 0; j < ARM_JOINTS; j++)
        CHECK(goal.t[j] == OFFER.t[j]);
    float seconds = ticks * DT;  // 1400 ticks at 900/s, plus speeding up and slowing down
    CHECK(seconds > 1400 / MOVE_SPEED && seconds < 1400 / MOVE_SPEED + 0.3f);

    // Starts gently, and a target that jumps away mid-move is still reached.
    slew_start(&slew, &REST);
    slew_step(&slew, &OFFER, MOVE_SPEED, ACCELERATION, DT, &goal);
    CHECK(abs(goal.t[ELBOW] - REST.t[ELBOW]) <= ACCELERATION * DT * DT + 1.0f);
    for (int i = 0; i < 20; i++)
        slew_step(&slew, &OFFER, DODGE_SPEED, ACCELERATION, DT, &goal);
    for (ticks = 0, arrived = false; !arrived && ticks < 1000; ticks++)
        arrived = slew_step(&slew, &REST, DODGE_SPEED, ACCELERATION, DT, &goal);
    CHECK(arrived && goal.t[LIFT] == REST.t[LIFT] && goal.t[ELBOW] == REST.t[ELBOW]);
}

int main(void)
{
    test_threat();
    test_evade();
    test_pose();
    test_slew();
    printf(failures ? "ice cream: %d check(s) FAILED\n" : "ice cream: all checks passed\n",
           failures);
    return failures != 0;
}
