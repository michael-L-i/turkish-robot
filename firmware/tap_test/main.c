// Tap test: find the middle of a hand held over the sensor and touch it.
//
// IDLE   arm limp. Prints what the sensor and the arm report, so both can be
//        checked before anything moves. Press the blue button to start.
// READY  arm unfolded and tucked back, watching the sensor. When a hand holds
//        still it reaches out, taps it, and comes back. Button folds the arm.
// FAULT  something went wrong; the arm folded itself and went limp. Button clears.
//
// The arm always folds back to its rest pose before its motors are released.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "board.h"
#include "config.h"
#include "feetech.h"
#include "hand.h"
#include "kinematics.h"
#include "scan.h"
#include "servo.h"
#include "stm32l4xx_hal.h"

typedef enum
{
    IDLE,
    MOVING,
    READY,
    HOLD,
    FAULT
} state_t;
enum
{
    AT_REST,
    AT_RAISED,
    AT_READY,
    AT_TAP,
    POSES
};  // how far unfolded, in order

static state_t state = IDLE, after_plan;
static limits_t limits;
static ticks_t poses[POSES];
static ticks_t goal;
static ticks_t move_from;
// level = furthest pose of the current move
static int plan[POSES];
static int plan_length;
static int plan_at;
static int level;
static uint32_t move_start;
static uint32_t move_ms;
static uint32_t hold_start;
static uint32_t cooldown_until;
static bool guarded;
static bool fold_requested;

// ---------------------------------------------------------------- sensor

static zone_t zones[ZONES];
static bool frame_ready;

static void sensor_poll(void)
{
    reading_t reading;
    int measured = scan_poll(&reading, state == IDLE);
    if (measured < 0)
        return;
    zones[measured] = reading;
    if (measured == ZONES - 1)
        frame_ready = true;
}

static int mm(float metres)
{
    return (int)lroundf(metres * 1000.0f);
}

static void print_frame(bool found, vec3_t hand, int covered)
{
    printf("zones");
    for (int k = 0; k < ZONES; k++)
    {
        if (k % ZONE_COLS == 0 && k)
            printf(" |");
        if (zones[k].valid)
            printf(" %4u", zones[k].mm);
        else
            printf("  ---");
    }
    if (found)
        printf("   hand x=%d y=%d z=%d mm (%d zones)\n", mm(hand.x), mm(hand.y), mm(hand.z),
               covered);
    else
        printf("   no hand\n");
}

// ------------------------------------------------------------------- arm

static bool read_arm(ticks_t *now)
{
    int silent;
    if (servo_read_arm(&limits, now, &silent))
        return true;
    printf("arm: no reply from servo %d\n", silent + 1);
    return false;
}

static void print_arm(void)
{
    ticks_t now;
    if (!read_arm(&now))
    {
        if (!servo_ping(PAN))
            servo_diagnose();
        return;
    }
    joints_t joints = ticks_to_joints(&limits, &now);
    vec3_t tip;
    arm_fk(&joints, NULL, NULL, &tip);
    printf("arm: ticks %d %d %d %d   fingertip should be at x=%d y=%d z=%d mm\n", now.t[PAN],
           now.t[LIFT], now.t[ELBOW], now.t[WRIST], mm(tip.x), mm(tip.y), mm(tip.z));
}

static void begin_move(void)
{
    const ticks_t *to = &poses[plan[plan_at]];
    int furthest = 0;
    for (int j = 0; j < ARM_JOINTS; j++)
    {
        int delta = abs(to->t[j] - goal.t[j]);
        if (delta > furthest)
            furthest = delta;
    }
    // Cosine ease peaks at pi/2 times the average speed.
    move_ms = (uint32_t)furthest * 1571u / SPEED_TICKS_PER_S;
    if (move_ms < MIN_MOVE_MS)
        move_ms = MIN_MOVE_MS;
    move_from = goal;
    move_start = millis();
    if (plan[plan_at] > level)
        level = plan[plan_at];
    state = MOVING;
}

static void finish_plan(void);

static void start_plan(const int *steps, int count, state_t then)
{
    for (int i = 0; i < count; i++)
        plan[i] = steps[i];
    plan_length = count;
    plan_at = 0;
    after_plan = then;
    if (count)
        begin_move();
    else
        finish_plan();
}

// Fold back through each pose in turn, from wherever the arm is now.
static void fold(state_t then)
{
    int steps[POSES];
    int count = 0;
    for (int pose = level - 1; pose >= AT_REST; pose--)
        steps[count++] = pose;
    start_plan(steps, count, then);
}

static void fault(const char *reason, int joint)
{
    printf("FAULT: %s (servo %d). Folding and releasing the arm.\n", reason, joint + 1);
    led(LED_RED, true);
    guarded = false;
    fold(FAULT);
}

static void finish_plan(void)
{
    state = after_plan;
    if (state == READY)
    {
        cooldown_until = millis() + TAP_COOLDOWN_MS;
        scan_restart();
        frame_ready = false;
    }
    else if (state == HOLD)
    {
        hold_start = millis();
    }
    else
    {  // IDLE or FAULT: let the arm settle on its rest stop, then go limp
        HAL_Delay(600);
        for (int i = 0; i < 3; i++)
        {
            servo_torque(false);
            HAL_Delay(5);
        }
        led(LED_BLUE, false);
        printf(state == FAULT ? "arm released after a fault; press the button to clear\n"
                              : "arm folded and released\n");
    }
}

// Runs every CONTROL_PERIOD_MS while the arm is powered.
static void control_tick(void)
{
    if (state == MOVING)
    {
        float s = (float)(millis() - move_start) / (float)move_ms;
        if (s > 1.0f)
            s = 1.0f;
        float ease = 0.5f * (1.0f - cosf(3.14159265f * s));
        const ticks_t *to = &poses[plan[plan_at]];
        for (int j = 0; j < ARM_JOINTS; j++)
            goal.t[j] = (int16_t)lroundf(move_from.t[j] + (to->t[j] - move_from.t[j]) * ease);
        servo_goal(&goal);
        if (s >= 1.0f)
        {
            level = plan[plan_at];
            if (++plan_at < plan_length)
                begin_move();
            else
                finish_plan();
            if (state == IDLE || state == FAULT)
                return;
        }
    }
    else
    {
        servo_goal(&goal);
    }
    if (!guarded)
        return;

    int joint;
    const char *problem = servo_health(&goal, MAX_LAG_TICKS, MAX_TEMPERATURE_C, &joint);
    if (problem)
        fault(problem, joint);
}

static int clamp(int value, int lo, int hi)
{
    if (value < lo)
        return lo;
    if (value > hi)
        return hi;

    return value;
}

static void try_arm(void)
{
    static const int16_t raise[ARM_JOINTS] = RAISE_OFFSETS;
    ticks_t now;
    if (!scan_ok())
    {
        printf("not starting: the sensor is not answering\n");
        return;
    }
    if (!read_arm(&now))
        return;
    for (int j = 0; j < ARM_JOINTS; j++)
    {
        uint16_t temperature;
        if (!servo_read(j, FT_PRESENT_TEMPERATURE, 1, &temperature) ||
            temperature >= MAX_TEMPERATURE_C - 10)
        {
            printf("not starting: servo %d is too warm or silent\n", j + 1);
            return;
        }
    }
    if (abs(now.t[LIFT] - limits.min[LIFT]) > REST_TOLERANCE ||
        abs(now.t[ELBOW] - limits.max[ELBOW]) > REST_TOLERANCE)
    {
        printf("not starting: fold the arm into its rest pose first\n");
        return;
    }
    for (int j = 0; j < ARM_JOINTS; j++)
    {
        poses[AT_REST].t[j] = (int16_t)clamp(now.t[j], limits.min[j] + 5, limits.max[j] - 5);
        poses[AT_RAISED].t[j] =
            (int16_t)clamp(poses[AT_REST].t[j] + raise[j], limits.min[j] + LIMIT_MARGIN_TICKS,
                           limits.max[j] - LIMIT_MARGIN_TICKS);
    }
    if (!arm_solve(&limits, (vec3_t)READY_TIP, READY_PITCH_RAD, &poses[AT_READY]) ||
        !path_clear(&limits, &poses[AT_RAISED], &poses[AT_READY], FLOOR_Z_M))
    {
        printf("not starting: the ready pose in config.h is not reachable\n");
        return;
    }
    printf("starting: unfolding. Keep clear of the arm.\n");
    goal = poses[AT_REST];
    servo_goal(&goal);  // goal = where it already is, before power comes on
    HAL_Delay(20);
    servo_torque(true);
    led(LED_BLUE, true);
    led(LED_RED, false);
    level = AT_REST;
    guarded = true;
    fold_requested = false;
    start_plan((int[]){AT_RAISED, AT_READY}, 2, READY);
}

// A hand must hold still for a few frames before the arm goes for it.
static void consider(bool found, vec3_t hand)
{
    static vec3_t anchor;
    static int stable;
    if (!found)
    {
        stable = 0;
        return;
    }
    float moved = sqrtf((hand.x - anchor.x) * (hand.x - anchor.x) +
                        (hand.y - anchor.y) * (hand.y - anchor.y) +
                        (hand.z - anchor.z) * (hand.z - anchor.z));
    if (stable == 0 || moved > STABLE_RADIUS_M)
    {
        anchor = hand;
        stable = 1;
        return;
    }
    if (++stable < STABLE_FRAMES)
        return;
    stable = 0;

    vec3_t bore = sensor_boresight();
    vec3_t target = {hand.x - TAP_STANDOFF_M * bore.x, hand.y - TAP_STANDOFF_M * bore.y,
                     hand.z - TAP_STANDOFF_M * bore.z};
    float reach = hypotf(target.x, target.y);
    if (reach < REACH_MIN_M || reach > REACH_MAX_M || target.z < FLOOR_Z_M ||
        !arm_solve(&limits, target, 0.0f, &poses[AT_TAP]) ||
        !path_clear(&limits, &poses[AT_READY], &poses[AT_TAP], FLOOR_Z_M))
    {
        printf("hand at x=%d y=%d z=%d mm is out of reach\n", mm(hand.x), mm(hand.y), mm(hand.z));
        return;
    }
    printf("tap: fingertip to x=%d y=%d z=%d mm\n", mm(target.x), mm(target.y), mm(target.z));
    start_plan((int[]){AT_TAP}, 1, HOLD);
}

int main(void)
{
    board_init();
    uint8_t centers[ZONES];
    for (int k = 0; k < ZONES; k++)
        centers[k] = zone_center_spad(k);
    scan_setup(centers, ZONES, ZONE_SIZE_SPADS, TOF_BUDGET_MS, TOF_PERIOD_MS);
    printf("\nturkish-robot tap test. Blue button: start / fold. Arm stays limp until then.\n");
    uint32_t last_tick = 0;
    uint32_t last_status = 0;

    for (;;)
    {
        sensor_poll();
        if (frame_ready)
        {
            frame_ready = false;
            vec3_t hand = {0, 0, 0};
            int covered;
            bool found = hand_locate(zones, &hand, &covered);
            led(LED_GREEN, found);
            if (state == IDLE || state == READY)
                print_frame(found, hand, covered);
            if (state == READY && millis() >= cooldown_until)
                consider(found, hand);
        }

        bool pressed = button_pressed();
        switch (state)
        {
        case IDLE:
            if (pressed)
            {
                try_arm();
                break;
            }
            if (millis() - last_status >= 1000)
            {
                last_status = millis();
                print_arm();
            }
            break;
        case FAULT:
            if (pressed)
            {
                led(LED_RED, false);
                state = IDLE;
                printf("fault cleared\n");
            }
            break;
        case READY:
            if (!scan_ok())
            {
                printf("sensor lost; folding\n");
                fold(IDLE);
            }
            else if (pressed || fold_requested)
            {
                printf("folding\n");
                fold(IDLE);
            }
            break;
        case HOLD:
            if (pressed)
                fold_requested = true;
            if (millis() - hold_start >= TAP_HOLD_MS)
                start_plan((int[]){AT_READY}, 1, READY);
            break;
        case MOVING:
            if (pressed)
                fold_requested = true;  // finish this move, then fold
            break;
        }

        if (state != IDLE && state != FAULT && millis() - last_tick >= CONTROL_PERIOD_MS)
        {
            last_tick = millis();
            control_tick();
        }
    }
}
