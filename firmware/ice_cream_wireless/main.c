// Turkish ice cream with the wireless hand sensor: hold the cone out, and whip
// it away from any hand that reaches for it.
//
// IDLE     arm limp; prints the distance, kill switch and arm link. Blue button
//          (or g on the console) starts.
// UNFOLD   rest pose -> home place.
// PLAY     the game: see tease.h. Blue button (or f) folds. b fakes a reaching
//          hand and k a press of the stop button, for testing.
// FAULT    kill switch, a radio that stays quiet, or a servo problem: the arm
//          folded itself and went limp. Blue button (or c) clears.
//
// The arm always returns to its rest pose before its motors are released.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "board.h"
#include "config.h"
#include "feetech.h"
#include "servo.h"
#include "slew.h"
#include "stm32l4xx_hal.h"
#include "tease.h"
#include "wireless.h"

typedef enum
{
    IDLE,
    UNFOLD,
    PLAY,
    TO_HOME,
    TO_REST,
    FAULT
} state_t;

static state_t state = IDLE;
static limits_t limits;
static ticks_t rest;
static ticks_t reach;
static ticks_t home;
static ticks_t held;
static ticks_t target;
static ticks_t goal;
static slew_t slew;
static tease_t tease;
static uint32_t state_since;
static uint32_t told_dodges;
static bool guarded;
static bool faulted;
static bool arm_link;
static bool at_target;
static bool told_blind;
static bool told_sulk;
static bool tired;
static bool timer_ok;
static float recent_speed;  // the fastest the arm has been told to go in the last moment, ticks/s
static int peak_lag;
static int warm_checks;
static int ticks_at_target;
// supply voltage in 0.1 V: unloaded, and the lowest lately
static int volts_rest;
static int volts_low;
static int ease_ticks;
static uint16_t idle_temperature[ARM_JOINTS];
static int idle_volts;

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

// The poses for the arm as it stands. Rest sits on the stops that the reach
// pose moves away from; a joint the reach leaves alone (the pan) stays put, so
// the game plays around whichever way the arm is facing.
static void set_poses(const ticks_t *now)
{
    static const int16_t from_rest[ARM_JOINTS] = REACH_FROM_REST;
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
        reach.t[j] = (int16_t)(rest.t[j] + from_rest[j]);
    }
    place_t place = tease_home();
    home = tease_pose(&place, &reach, &limits);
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
    led(LED_GREEN, false);
    printf(faulted ? "arm released after a fault; press the blue button (or c) to clear\n"
                   : "arm folded and released\n");
    enter(faulted ? FAULT : IDLE);
}

// Fold from wherever the arm is: by way of the home place, unless it is already
// between there and rest.
static void fold(void)
{
    bool below_home = state == UNFOLD || state == TO_REST;
    target = below_home ? rest : home;
    enter(below_home ? TO_REST : TO_HOME);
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
    at_target = false;
    tired = false;
    recent_speed = 0;
    peak_lag = 0;
    warm_checks = 0;
    ease_ticks = 0;
}

// The arm's supply voltage as servo 1 sees it, in 0.1 V; 0 if it does not answer.
static int supply_volts(void)
{
    uint16_t tenths = 0;
    return servo_read(PAN, FT_PRESENT_VOLTAGE, 1, &tenths) ? (int)tenths : 0;
}

static void try_start(void)
{
    ticks_t now;
    int joint;
    if (!timer_ok)
    {
        printf("not starting: the control timer is not keeping time\n");
        return;
    }
    if (kill_active())
    {
        printf("not starting: the kill switch is active\n");
        return;
    }
    if (wireless_stale(DATA_TIMEOUT_MS))
    {
        printf("not starting: no recent reading from the wireless sensor\n");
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
    volts_rest = supply_volts();
    volts_low = volts_rest;
    printf("starting: unfolding. Keep clear of the arm. Supply %d.%d V\n", volts_rest / 10,
           volts_rest % 10);
    power_on(&now);
    target = home;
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
    target = folded(&now) ? rest : home;
    enter(folded(&now) ? TO_REST : TO_HOME);
}

// The newest reading, for the game. Not live once the radio has been quiet too long.
static sight_t look(void)
{
    sight_t sight = {0};
    uint16_t mm;
    uint32_t age;
    sight.count =
        wireless_lines();  // read first: a line arriving now is then seen next time, never missed
    if (wireless_distance(&mm, &age) && age <= DATA_TIMEOUT_MS)
    {
        sight.live = true;
        sight.mm = mm;
        sight.age_s = age / 1000.0f;
    }
    return sight;
}

// Say what just changed in the game.
static void report(bool live)
{
    if (tease.dodges != told_dodges)
    {
        told_dodges = tease.dodges;
        printf("dodge %lu: saw %u mm -> %s\n", (unsigned long)tease.dodges, tease.seen_mm,
               tease.phase == TEASE_SULK ? "chased too long: holding it high for a while" : "away");
    }
    if (!live && !told_blind)
        printf("radio quiet: holding the cone out of reach\n");
    if (live && told_blind)
        printf("radio back\n");
    told_blind = !live;
    if (told_sulk && tease.phase != TEASE_SULK && live)
        printf("back in business\n");
    told_sulk = tease.phase == TEASE_SULK;
}

// A joint is too far behind its target for the speed it is going: a hand has
// caught the cone, or something is in the way. Stop pulling: hold the arm
// where it actually is.
static void concede(int lag, int allowed)
{
    for (int j = 0; j < ARM_JOINTS; j++)
    {
        uint16_t position;
        held.t[j] = goal.t[j];
        if (servo_read(j, FT_PRESENT_POSITION, 2, &position))
            held.t[j] = (int16_t)clamp(position, limits.min[j] + LIMIT_MARGIN_TICKS,
                                       limits.max[j] - LIMIT_MARGIN_TICKS);
    }
    slew_start(&slew, &held);
    goal = held;
    servo_goal(&goal);
    recent_speed = 0;
    tease_caught(&tease);
    printf("caught! (%lu) a joint was %d ticks behind, %d allowed: not pulling for a moment\n",
           (unsigned long)tease.catches, lag, allowed);
}

// Runs on every beat of the timer interrupt (CONTROL_PERIOD_MS) while the arm is powered.
static void control_tick(void)
{
    const float dt = CONTROL_PERIOD_MS / 1000.0f;
    float speed = MOVE_SPEED;
    float acceleration = ACCELERATION;
    if (state == PLAY)
    {
        // The target arriving is not the arm arriving: the joints trail it, and
        // the sensor's view keeps moving until they stop. A wag need not wait.
        bool stopped = servo_motion() <= STILL_TICKS ||
                       ticks_at_target * CONTROL_PERIOD_MS >= STILL_TIMEOUT_MS;
        sight_t sight = look();
        tease_step(&tease, sight, at_target && (stopped || tease.phase == TEASE_TAUNT), dt);
        report(sight.live);
        target = tease.phase == TEASE_CAUGHT ? held : tease_pose(&tease.place, &reach, &limits);
        bool gently = tired || ease_ticks > 0;
        speed = gently ? fminf(tease.speed, TIRED_SPEED) : tease.speed;
        if (!gently && (tease.phase == TEASE_FLEE || tease.phase == TEASE_SULK))
            acceleration = FLEE_ACCELERATION;
        led(LED_GREEN,
            tease.phase == TEASE_FLEE || tease.phase == TEASE_TAUNT || tease.phase == TEASE_HIDE);
    }
    at_target = slew_step(&slew, &target, speed, acceleration, dt, &goal);
    ticks_at_target = at_target ? ticks_at_target + 1 : 0;
    servo_goal(&goal);
    // What it was doing a moment ago still shows in how far the joints trail.
    recent_speed = fmaxf(slew.speed, recent_speed - FLEE_SPEED * dt / 0.5f);

    switch (state)
    {
    case UNFOLD:
        if (!at_target)
            break;
        tease_reset(&tease, millis() ^ (wireless_lines() << 12));
        told_blind = false;
        told_sulk = false;
        told_dodges = 0;
        printf("open for business: come and get it\n");
        enter(PLAY);
        break;
    case TO_HOME:
        if (at_target)
        {
            target = rest;
            enter(TO_REST);
        }
        break;
    case TO_REST:
        if (at_target)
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
        return;
    }
    // Hard moves pull the supply down. If it sags a long way it is close to
    // cutting out, which drops the arm: ease off before it does.
    int volts = state == PLAY ? supply_volts() : 0;
    if (volts && volts < volts_low)
        volts_low = volts;
    if (ease_ticks > 0)
        ease_ticks--;
    if (volts && volts_rest - volts >= SAG_TENTHS)
    {
        if (!ease_ticks)
            printf("supply sagged to %d.%d V (%d.%d V at rest): easing off for a while\n",
                   volts / 10, volts % 10, volts_rest / 10, volts_rest % 10);
        ease_ticks = (int)(EASE_S * 1000 / CONTROL_PERIOD_MS);
    }
    int lag = servo_peak_lag();
    int allowed = HELD_LAG_TICKS + (int)(HELD_LAG_S * recent_speed);
    if (lag > peak_lag)
        peak_lag = lag;
    if (!guarded || lag <= allowed)
        return;
    if (state != PLAY)
    {
        fault("joint fell behind its target");
        return;
    }  // unfolding: nobody should be near
    concede(lag, allowed);
    if (tease.held >= CATCH_LIMIT)
        fault("held, or stuck against something, for too long");
}

static void print_idle(void)
{
    uint16_t mm;
    uint32_t age;
    if (wireless_distance(&mm, &age))
        printf("dist %4u mm  age %3lu ms  %s", mm, (unsigned long)age,
               wireless_stale(DATA_TIMEOUT_MS) ? "DATA STALE" : "ok");
    else
        printf("dist  --- mm  waiting for the wireless sensor");
    printf("  kill %s", kill_active() ? "ACTIVE" : "clear");
    if (kill_spikes())
        printf(" (%lu spikes ignored)", (unsigned long)kill_spikes());
    printf("  arm %s  supply %d.%d V  temp %u %u %u %u\n", arm_link ? "answering" : "NOT answering",
           idle_volts / 10, idle_volts % 10, idle_temperature[0], idle_temperature[1],
           idle_temperature[2], idle_temperature[3]);
}

static void print_play(void)
{
    uint16_t mm = 0;
    uint32_t age = 0;
    int hottest = 0;
    wireless_distance(&mm, &age);
    for (int j = 0; j < ARM_JOINTS; j++)
        if (servo_temperature(j) > hottest)
            hottest = servo_temperature(j);
    // One reading can jump for a moment (see servo.c): believe two looks in a row.
    int warm_c = tired ? TIRED_C - 5 : TIRED_C;
    if (hottest >= warm_c)
        warm_checks++;
    else
        warm_checks = 0;
    if (!tired && warm_checks >= 2)
    {
        tired = true;
        printf("motors warm (%d C): slowing down until they cool\n", hottest);
    }
    if (tired && warm_checks == 0)
    {
        tired = false;
        printf("motors cooler: back to full speed\n");
    }

    printf(
        "%-6s at %+4d %3d %3d %3d  dist %4u mm  flees inside %3u  dodges %lu  caught %lu  lag %3d  low %d.%d V  temp %d %d %d %d\n",
        tease_phase_name(&tease), (int)lroundf(tease.place.side * 100),
        (int)lroundf(tease.place.lean * 100), (int)lroundf(tease.place.rise * 100),
        (int)lroundf(tease.place.tilt * 100), mm, tease_limit(&tease), (unsigned long)tease.dodges,
        (unsigned long)tease.catches, peak_lag, volts_low / 10, volts_low % 10,
        servo_temperature(0), servo_temperature(1), servo_temperature(2), servo_temperature(3));
    peak_lag = 0;
    volts_low = volts_rest;
}

// Nothing in this game uses the Nucleo's own I2C bus (the hand's sensor is on
// the QT Py's), but say what is on it.
static void print_i2c(void)
{
    int found = 0;
    printf("I2C bus on D14/D15:");
    for (uint8_t address = 0x08; address < 0x78; address++)
        if (i2c_answers(address))
        {
            printf(" 0x%02X", address);
            found++;
        }
    printf(found ? " answering\n" : " nothing answers\n");
}

int main(void)
{
    board_init();
    wireless_init();
    printf(
        "\nturkish-robot wireless ice cream. Blue button or g: start. Blue button or f: fold. Arm stays limp until then.\n");
    printf("kill switch mode: %s\n",
           KILL_BENCH_NO ? "BENCH (normally-open button, hold = stop; not fail-safe)"
                         : "normally closed (open or broken wire = stop)");
    // The control loop runs off a hardware timer interrupt. Check it against the
    // millisecond clock before trusting it with the arm.
    ticker_start(CONTROL_PERIOD_MS);
    HAL_Delay(200);
    uint32_t beats = ticker_count();
    timer_ok = beats >= 200 / CONTROL_PERIOD_MS - 1 && beats <= 200 / CONTROL_PERIOD_MS + 1;
    printf("control loop: timer interrupt every %d ms (%lu in 0.2 s)%s\n", CONTROL_PERIOD_MS,
           (unsigned long)beats, timer_ok ? "" : " - WRONG, the arm will not be started");
    printf("stop switch: D8/PF12, by interrupt; it reads %s now\n",
           kill_active() ? "ACTIVE" : "clear");
    print_i2c();
    if (timer_ok)
        recover_after_reset();
    uint32_t last_print = 0;
    uint32_t last_link = 0;

    for (;;)
    {
        bool pressed = button_pressed();
        bool beat =
            ticker_due();  // taken every time round, so a stale one never starts a move late
        int key = console_read();
        switch (state)
        {
        case IDLE:
            if (pressed || key == 'g')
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
                for (int j = 0; arm_link && j < ARM_JOINTS; j++)
                    servo_read(j, FT_PRESENT_TEMPERATURE, 1, &idle_temperature[j]);
                idle_volts = arm_link ? supply_volts() : 0;
            }
            break;
        case FAULT:
            if (pressed || key == 'c')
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
            if (key == 'k' && !kill_test())
                printf("k only fakes the bench button; open the real switch to test it\n");
            // The game rides out a short radio gap with the cone held out of reach.
            if (kill_active() || kill_latched())
                fault("kill switch");
            else if (wireless_stale(LINK_LOST_MS))
                fault("wireless data lost");
            else if (pressed || key == 'f')
            {
                printf("folding\n");
                fold();
            }
            else if (state == PLAY)
            {
                if (key == 'b')
                    tease_poke(&tease);
                if (millis() - last_print >= 500)
                {
                    last_print = millis();
                    print_play();
                }
            }
            break;
        default:
            break;
        }

        if (state != IDLE && state != FAULT && beat)
            control_tick();
    }
}
