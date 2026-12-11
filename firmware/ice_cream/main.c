// Turkish ice cream: hold the cone out over the sensor, and keep it away from
// any hand that reaches for it: up, sideways and backward.
//
// IDLE       arm limp; prints what the sensor sees. Blue button starts.
// UNFOLD     rest pose -> offer pose.
// CALIBRATE  one second with no hand, learning what the empty view looks like.
// PLAY       dodging. Blue button folds.
// FAULT      something went wrong; the arm folded itself and went limp.
//
// The arm always returns to its rest pose before its motors are released.
#include <stdio.h>
#include <stdlib.h>

#include "board.h"
#include "config.h"
#include "evade.h"
#include "feetech.h"
#include "scan.h"
#include "servo.h"
#include "slew.h"
#include "stm32l4xx_hal.h"

typedef enum
{
    IDLE,
    UNFOLD,
    CALIBRATE,
    PLAY,
    TO_OFFER,
    TO_REST,
    FAULT
} state_t;

static state_t state = IDLE;
static limits_t limits;
static ticks_t rest;
static ticks_t offer;
static ticks_t target;
static ticks_t goal;
static slew_t slew;
static evade_t evade;
static reading_t quads[QUADS];
static uint16_t empty_mm[QUADS];
static uint32_t state_since;
static bool guarded;
static bool faulted;

static int clamp(int value, int lo, int hi)
{
    if (value < lo)
        return lo;
    if (value > hi)
        return hi;

    return value;
}

static void enter(state_t next)
{
    state = next;
    state_since = millis();
}

// Rest and offer poses for the arm as it stands. Rest sits on the stops that
// the offer pose moves away from; a joint the offer leaves alone stays put.
static void set_poses(const ticks_t *now)
{
    static const int16_t from_rest[ARM_JOINTS] = OFFER_FROM_REST;
    for (int j = 0; j < ARM_JOINTS; j++)
    {
        int lo = limits.min[j] + 10;
        int hi = limits.max[j] - 10;
        if (from_rest[j] > 0)
            rest.t[j] = (int16_t)lo;
        else if (from_rest[j] < 0)
            rest.t[j] = (int16_t)hi;
        else
            rest.t[j] = (int16_t)clamp(now->t[j], lo, hi);
        offer.t[j] = (int16_t)clamp(rest.t[j] + from_rest[j], limits.min[j] + LIMIT_MARGIN_TICKS,
                                    limits.max[j] - LIMIT_MARGIN_TICKS);
    }
}

static bool folded(const ticks_t *now)
{
    return abs(now->t[LIFT] - rest.t[LIFT]) < REST_TOLERANCE &&
           abs(now->t[ELBOW] - rest.t[ELBOW]) < REST_TOLERANCE;
}

static void release(void)
{
    HAL_Delay(600);  // let the arm settle on its rest stop
    for (int i = 0; i < 3; i++)
    {
        servo_torque(false);
        HAL_Delay(5);
    }
    led(LED_BLUE, false);
    printf(faulted ? "arm released after a fault; press the button to clear\n"
                   : "arm folded and released\n");
    enter(faulted ? FAULT : IDLE);
}

// Fold from wherever the arm is. Below the offer pose it goes straight to rest.
static void fold(void)
{
    bool below_offer = state == UNFOLD || state == TO_REST;
    target = below_offer ? rest : offer;
    enter(below_offer ? TO_REST : TO_OFFER);
}

static void fault(const char *reason, int joint)
{
    printf("FAULT: %s (servo %d). Folding and releasing the arm.\n", reason, joint + 1);
    led(LED_RED, true);
    guarded = false;
    faulted = true;
    fold();
}

static void power_on(const ticks_t *now)
{
    slew_start(&slew, now);
    goal = *now;
    servo_goal(&goal);  // goal = where it already is, before power comes on
    HAL_Delay(20);
    servo_torque(true);
    led(LED_BLUE, true);
    led(LED_RED, false);
    guarded = true;
    faulted = false;
}

static void try_start(void)
{
    ticks_t now;
    int joint;
    if (!scan_ok())
    {
        printf("not starting: the sensor is not answering\n");
        return;
    }
    if (!servo_read_arm(&limits, &now, &joint))
    {
        printf("not starting: servo %d is not answering\n", joint + 1);
        return;
    }
    for (joint = 0; joint < ARM_JOINTS; joint++)
    {
        uint16_t temperature;
        if (!servo_read(joint, FT_PRESENT_TEMPERATURE, 1, &temperature) ||
            temperature >= MAX_TEMPERATURE_C - 10)
        {
            printf("not starting: servo %d is too warm or silent\n", joint + 1);
            return;
        }
    }
    set_poses(&now);
    if (!folded(&now))
    {
        printf("not starting: fold the arm into its rest pose first\n");
        return;
    }
    printf("starting: unfolding. Keep clear of the arm.\n");
    power_on(&now);
    target = offer;
    enter(UNFOLD);
}

// If the Nucleo was reset while the arm was powered, the arm is still holding
// a pose. Take over and fold it rather than leaving it stuck in the air.
static void recover_after_reset(void)
{
    ticks_t now;
    int joint;
    uint16_t torque = 0;
    if (!servo_read_arm(&limits, &now, &joint))
        return;
    for (joint = 0; joint < ARM_JOINTS && !torque; joint++)
        servo_read(joint, FT_TORQUE_ENABLE, 1, &torque);
    if (!torque)
        return;
    printf("arm was left powered: folding it\n");
    set_poses(&now);
    power_on(&now);
    target = folded(&now) ? rest : offer;
    enter(folded(&now) ? TO_REST : TO_OFFER);
}

// Runs every CONTROL_PERIOD_MS while the arm is powered.
static void control_tick(void)
{
    const float dt = CONTROL_PERIOD_MS / 1000.0f;
    if (state == PLAY)
    {
        threat_t threat = threat_from(quads, empty_mm);
        led(LED_GREEN, threat.level > 0.05f);
        evade_step(&evade, threat, dt);
        target = dodge_pose(&evade.dodge, &offer, &limits);
    }
    bool arrived = slew_step(&slew, &target, state == PLAY ? DODGE_SPEED : MOVE_SPEED, ACCELERATION,
                             dt, &goal);
    servo_goal(&goal);

    switch (state)
    {
    case UNFOLD:
        if (!arrived)
            break;
        for (int k = 0; k < QUADS; k++)
            empty_mm[k] = UINT16_MAX;
        printf("learning the empty view: keep hands away\n");
        enter(CALIBRATE);
        break;
    case CALIBRATE:
        if (millis() - state_since < CALIBRATE_MS)
            break;
        evade_reset(&evade);
        printf("playing: empty view %u %u %u %u mm\n", empty_mm[0], empty_mm[1], empty_mm[2],
               empty_mm[3]);
        enter(PLAY);
        break;
    case TO_OFFER:
        if (arrived)
        {
            target = rest;
            enter(TO_REST);
        }
        break;
    case TO_REST:
        if (arrived)
        {
            release();
            return;
        }
        break;
    default:
        break;
    }

    int joint;
    const char *problem =
        guarded ? servo_health(&goal, MAX_LAG_TICKS, MAX_TEMPERATURE_C, &joint) : NULL;
    if (problem)
        fault(problem, joint);
}

static void sensor_poll(void)
{
    reading_t reading;
    int quad = scan_poll(&reading, state == IDLE);
    if (quad < 0)
        return;
    quads[quad] = reading;
    if (state == CALIBRATE && reading.valid && reading.mm < empty_mm[quad])
        empty_mm[quad] = reading.mm;
}

static void print_idle(void)
{
    static const uint16_t nothing[QUADS] = {UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX};
    threat_t threat = threat_from(quads, nothing);
    led(LED_GREEN, threat.level > 0.05f);
    printf("quads");
    for (int k = 0; k < QUADS; k++)
    {
        if (k == 2)
            printf(" |");
        if (quads[k].valid)
            printf(" %4u", quads[k].mm);
        else
            printf("  ---");
    }
    if (threat.level > 0.05f)
    {
        int side = 0;
        if (threat.x > DEADBAND)
            side = -1;
        else if (threat.x < -DEADBAND)
            side = 1;
        printf("   hand %d%%: cone would run up, side %+d%s\n", (int)(threat.level * 100), side,
               threat.y > -DEADBAND ? ", back" : "");
    }
    else
    {
        printf("   no hand\n");
    }
}

int main(void)
{
    board_init();
    uint8_t centers[QUADS];
    for (int k = 0; k < QUADS; k++)
        centers[k] = quad_center_spad(k);
    scan_setup(centers, QUADS, 8, TOF_BUDGET_MS, TOF_PERIOD_MS);
    printf("\nturkish-robot ice cream. Blue button: start / fold. Arm stays limp until then.\n");
    HAL_Delay(50);
    recover_after_reset();
    uint32_t last_tick = 0;
    uint32_t last_print = 0;
    uint32_t last_link = 0;

    for (;;)
    {
        sensor_poll();
        bool pressed = button_pressed();
        switch (state)
        {
        case IDLE:
            if (pressed)
            {
                try_start();
                break;
            }
            if (millis() - last_print >= 250)
            {
                last_print = millis();
                print_idle();
            }
            if (millis() - last_link >= 1000)
            {
                last_link = millis();
                if (!servo_ping(PAN))
                    servo_diagnose();
            }
            break;
        case FAULT:
            if (pressed)
            {
                led(LED_RED, false);
                printf("fault cleared\n");
                enter(IDLE);
            }
            break;
        case UNFOLD:
        case CALIBRATE:
        case PLAY:
            if (!scan_ok())
            {
                printf("sensor lost; folding\n");
                fold();
            }
            else if (pressed)
            {
                printf("folding\n");
                fold();
            }
            break;
        default:
            break;
        }

        if (state != IDLE && state != FAULT && millis() - last_tick >= CONTROL_PERIOD_MS)
        {
            last_tick = millis();
            control_tick();
        }
    }
}
