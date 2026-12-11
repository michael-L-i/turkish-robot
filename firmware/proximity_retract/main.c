// Retract test: hold the arm out, and pull it back when something comes close to
// the wireless distance sensor (hand unit, received over ESP-NOW -> UART4).
//
// IDLE     arm limp; prints the distance and kill switch. Blue button starts.
// UNFOLD   rest pose -> offer pose.
// PLAY     the closer the reading, the further the arm pulls back; it returns
//          after HOLD_S once the reading is far again. Blue button folds.
// FAULT    kill switch, lost radio data, or a servo problem: the arm folded
//          itself and went limp. Blue button clears (kill must be released).
//
// The arm always returns to its rest pose before its motors are released.
#include <stdio.h>
#include <stdlib.h>

#include "board.h"
#include "config.h"
#include "feetech.h"
#include "servo.h"
#include "slew.h"
#include "stm32l4xx_hal.h"
#include "wireless.h"

typedef enum
{
    IDLE,
    UNFOLD,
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
static float retract;  // 0 = out at the offer pose, 1 = fully pulled back
static uint32_t state_since;
static uint32_t last_close;
static bool guarded;
static bool faulted;
static bool arm_link;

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
    printf(faulted ? "arm released after a fault; press the blue button to clear\n"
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

static void fault(const char *reason)
{
    printf("FAULT: %s. Folding and releasing the arm.\n", reason);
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

// 0 at or beyond FAR_MM, 1 at or inside NEAR_MM, linear between.
static float closeness(uint16_t mm)
{
    if (mm >= FAR_MM)
        return 0.0f;
    if (mm <= NEAR_MM)
        return 1.0f;
    return (float)(FAR_MM - mm) / (float)(FAR_MM - NEAR_MM);
}

static void retract_pose(float amount, ticks_t *out)
{
    static const int16_t back[ARM_JOINTS] = BACK_TICKS;
    for (int j = 0; j < ARM_JOINTS; j++)
        out->t[j] =
            (int16_t)clamp((int)(offer.t[j] + amount * back[j]), limits.min[j] + LIMIT_MARGIN_TICKS,
                           limits.max[j] - LIMIT_MARGIN_TICKS);
}

static void try_start(void)
{
    ticks_t now;
    int joint;
    uint16_t mm;
    uint32_t age;
    if (kill_active())
    {
        printf("not starting: the kill switch is active\n");
        return;
    }
    if (wireless_stale(DATA_TIMEOUT_MS) || !wireless_distance(&mm, &age))
    {
        printf("not starting: no recent reading from the wireless sensor\n");
        return;
    }
    if (mm < FAR_MM)
    {
        printf("not starting: something is already within %d mm of the sensor\n", FAR_MM);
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
    kill_clear();
    printf("starting: unfolding. Keep clear of the arm.\n");
    power_on(&now);
    retract = 0.0f;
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
        uint16_t mm = UINT16_MAX;
        uint32_t age;
        float want = wireless_distance(&mm, &age) ? closeness(mm) : 0.0f;
        if (want > 0.05f)
            last_close = millis();
        if (want >= retract)
            retract = want;  // pull back at once
        else if (millis() - last_close > (uint32_t)(HOLD_S * 1000))
            retract = retract - RETURN_PER_S * dt < want ? want : retract - RETURN_PER_S * dt;
        led(LED_GREEN, retract > 0.05f);
        retract_pose(retract, &target);
    }
    bool arrived = slew_step(&slew, &target, state == PLAY ? RETRACT_SPEED : MOVE_SPEED,
                             ACCELERATION, dt, &goal);
    servo_goal(&goal);

    switch (state)
    {
    case UNFOLD:
        if (!arrived)
            break;
        last_close = 0;
        printf("playing: move close to the sensor (inside %d mm) to make the arm retract\n",
               FAR_MM);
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
    {
        printf("servo %d: ", joint + 1);
        fault(problem);
    }
}

static void print_idle(void)
{
    uint16_t mm;
    uint32_t age;
    if (wireless_distance(&mm, &age))
        printf("dist %4u mm  age %3lu ms  would retract %3d%%  %s", mm, (unsigned long)age,
               (int)(closeness(mm) * 100), wireless_stale(DATA_TIMEOUT_MS) ? "DATA STALE" : "ok");
    else
        printf("dist  --- mm  waiting for the wireless sensor");
    printf("  kill %s  arm %s\n", kill_active() ? "ACTIVE" : "clear",
           arm_link ? "answering" : "NOT answering");
}

int main(void)
{
    board_init();
    wireless_init();
    printf("\nturkish-robot retract test. Blue button: start / fold. Arm stays limp until then.\n");
    printf("kill switch mode: %s\n",
           KILL_BENCH_NO ? "BENCH (normally-open button, hold = stop; not fail-safe)"
                         : "normally closed (open or broken wire = stop)");
    HAL_Delay(50);
    recover_after_reset();
    uint32_t last_tick = 0;
    uint32_t last_print = 0;
    uint32_t last_link = 0;

    for (;;)
    {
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
                arm_link = servo_ping(PAN);
                if (!arm_link)
                    servo_diagnose();
            }
            break;
        case FAULT:
            if (pressed)
            {
                if (kill_active())
                {
                    printf("kill switch still active\n");
                    break;
                }
                led(LED_RED, false);
                printf("fault cleared\n");
                enter(IDLE);
            }
            break;
        case UNFOLD:
        case PLAY:
            if (kill_active() || kill_latched())
                fault("kill switch");
            else if (wireless_stale(DATA_TIMEOUT_MS))
                fault("wireless data lost");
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
