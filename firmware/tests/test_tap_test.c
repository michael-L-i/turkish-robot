/* Mac-side checks of the tap test's hardware-independent logic: `make test`. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "feetech.h"
#include "hand.h"
#include "kinematics.h"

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

/* Angle limits read from this arm's servos (IDs 1-4) on 2026-11-17. */
static const limits_t LIMITS = {{853, 729, 617, 86}, {3484, 2985, 2799, 2088}};

static void test_fk_matches_urdf(void)
{
    /* Joint angles -> fingertip, computed from the URDF by tools/urdf_fk.py. */
    static const float cases[][7] = {
        {0, 0, 0, 0, 0.35262f, 0.0f, 0.22647f},
        {-0.73127f, 0.69487f, 0.52755f, -0.48986f, 0.21439f, 0.19234f, -0.05224f},
        {-0.00913f, -0.10102f, 0.30319f, 0.57745f, 0.28777f, 0.00262f, 0.09187f},
        {-0.81228f, -0.94331f, 0.67153f, -0.13447f, 0.16073f, 0.16959f, 0.30224f},
        {0.52456f, -0.99579f, -0.10923f, 0.44308f, 0.11905f, -0.0689f, 0.41582f},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++)
    {
        joints_t joints = {{cases[i][0], cases[i][1], cases[i][2], cases[i][3]}};
        vec3_t tip;
        arm_fk(&joints, NULL, NULL, &tip);
        CHECK(NEAR(tip.x, cases[i][4], 2e-4f) && NEAR(tip.y, cases[i][5], 2e-4f) &&
              NEAR(tip.z, cases[i][6], 2e-4f));
    }
}

static void test_ik_round_trip(void)
{
    int solved = 0;
    for (float x = 0.12f; x <= 0.36f; x += 0.04f)
        for (float y = -0.12f; y <= 0.12f; y += 0.06f)
            for (float z = 0.06f; z <= 0.30f; z += 0.04f)
                for (float pitch = -0.8f; pitch <= 0.8f; pitch += 0.4f)
                {
                    joints_t joints;
                    vec3_t target = {x, y, z}, tip, wrist;
                    if (!arm_ik(target, pitch, &joints))
                        continue;
                    solved++;
                    arm_fk(&joints, NULL, &wrist, &tip);
                    CHECK(NEAR(tip.x, x, 1e-4f) && NEAR(tip.y, y, 1e-4f) && NEAR(tip.z, z, 1e-4f));
                    /* The gripper really points at the requested pitch. */
                    float r = hypotf(tip.x, tip.y); /* the wrist may sit behind the pan axis */
                    float reach = ((tip.x - wrist.x) * tip.x + (tip.y - wrist.y) * tip.y) / r;
                    CHECK(NEAR(atan2f(tip.z - wrist.z, reach), pitch, 1e-3f));
                }
    CHECK(solved > 500);
    joints_t joints;
    CHECK(!arm_ik((vec3_t){0.60f, 0, 0.20f}, 0, &joints)); /* beyond reach */
}

static void test_tick_conversion(void)
{
    ticks_t middle = {{2168, 1857, 1708, 1087}};
    joints_t joints = ticks_to_joints(&LIMITS, &middle);
    for (int i = 0; i < ARM_JOINTS; i++)
        CHECK(NEAR(joints.q[i], 0, 1e-3f));
    ticks_t pose = {{1500, 1641, 1407, 1242}};
    joints = ticks_to_joints(&LIMITS, &pose);
    ticks_t back = joints_to_ticks(&LIMITS, &joints);
    CHECK(memcmp(&pose, &back, sizeof pose) == 0);
    CHECK(within_limits(&LIMITS, &pose, LIMIT_MARGIN_TICKS));
    pose.t[LIFT] = 740;
    CHECK(!within_limits(&LIMITS, &pose, LIMIT_MARGIN_TICKS));
}

static void test_tap_targets_are_reachable(void)
{
    ticks_t ready;
    CHECK(arm_solve(&LIMITS, (vec3_t)READY_TIP, READY_PITCH_RAD, &ready));
    /* The ready pose keeps the whole arm out of the sensor's upward view. */
    joints_t joints = ticks_to_joints(&LIMITS, &ready);
    vec3_t elbow, wrist, tip, sensor = SENSOR_POS;
    arm_fk(&joints, &elbow, &wrist, &tip);
    CHECK(tip.x < sensor.x - 0.10f && wrist.x < sensor.x - 0.10f && elbow.x < sensor.x - 0.10f);

    /* A hand anywhere in the sensor's view, 8-28 cm above it, can be tapped. */
    for (float height = 0.08f; height <= 0.281f; height += 0.04f)
        for (float dx = -0.04f; dx <= 0.041f; dx += 0.04f)
            for (float dy = -0.04f; dy <= 0.041f; dy += 0.04f)
            {
                vec3_t target = {sensor.x + dx, sensor.y + dy, sensor.z + height - TAP_STANDOFF_M};
                ticks_t tap;
                int ok = arm_solve(&LIMITS, target, 0, &tap);
                CHECK(ok);
                if (!ok)
                {
                    printf("  unreachable %.2f %.2f %.2f\n", target.x, target.y, target.z);
                    continue;
                }
                CHECK(path_clear(&LIMITS, &ready, &tap, FLOOR_Z_M));
                joints = ticks_to_joints(&LIMITS, &tap);
                arm_fk(&joints, NULL, NULL, &tip);
                CHECK(NEAR(tip.x, target.x, 1e-3f) && NEAR(tip.y, target.y, 1e-3f) &&
                      NEAR(tip.z, target.z, 1e-3f));
            }

    /* Folded rest -> raised -> ready stays above the floor check too. */
    static const int16_t offsets[] = RAISE_OFFSETS;
    ticks_t rest = {{1310, 736, 2786, 113}}, raised;
    for (int i = 0; i < ARM_JOINTS; i++)
        raised.t[i] = rest.t[i] + offsets[i];
    CHECK(path_clear(&LIMITS, &raised, &ready, FLOOR_Z_M));
    ticks_t low = {{2168, 2700, 1708, 1087}}; /* shoulder pitched far forward */
    CHECK(!path_clear(&LIMITS, &ready, &low, FLOOR_Z_M));
}

static void test_packets(void)
{
    uint8_t packet[FT_MAX_PACKET];
    static const uint8_t ping[] = {0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB};
    CHECK(ft_ping(packet, 1) == sizeof ping && memcmp(packet, ping, sizeof ping) == 0);
    static const uint8_t read[] = {0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE};
    CHECK(ft_read(packet, 1, FT_PRESENT_POSITION, 2) == sizeof read &&
          memcmp(packet, read, sizeof read) == 0);
    /* Same bytes the Python SDK sends for "servo 5, goal 2000" (tests/test_so101.py). */
    static const uint8_t sync[] = {0xFF, 0xFF, 0xFE, 0x07, 0x83, 0x2A,
                                   0x02, 0x05, 0xD0, 0x07, 0x6F};
    uint8_t id = 5;
    uint16_t goal = 2000;
    CHECK(ft_sync_write(packet, FT_GOAL_POSITION, 2, &id, &goal, 1) == sizeof sync &&
          memcmp(packet, sync, sizeof sync) == 0);
    uint8_t ids[] = {1, 2, 3, 4};
    uint16_t on[] = {1, 1, 1, 1};
    CHECK(ft_sync_write(packet, FT_TORQUE_ENABLE, 1, ids, on, 4) == 16 && packet[3] == 12);
}

static void test_reply_parsing(void)
{
    uint8_t sent[FT_MAX_PACKET], params[2], error = 9;
    size_t n_sent = ft_read(sent, 1, FT_PRESENT_POSITION, 2);
    static const uint8_t reply[] = {0xFF, 0xFF, 0x01, 0x04,
                                    0x00, 0xD0, 0x07, 0x23}; /* position 2000 */
    uint8_t line[40];

    CHECK(ft_parse(reply, sizeof reply, sent, n_sent, 1, 2, params, &error) == 0);
    CHECK(error == 0 && params[0] == 0xD0 && params[1] == 0x07);
    /* The board echoes our request first: the echo must not be read as the reply. */
    memcpy(line, sent, n_sent);
    CHECK(ft_parse(line, n_sent, sent, n_sent, 1, 2, params, &error) == -1);
    memcpy(line + n_sent, reply, sizeof reply);
    params[0] = 0;
    CHECK(ft_parse(line, n_sent + sizeof reply, sent, n_sent, 1, 2, params, &error) == 0 &&
          params[0] == 0xD0);
    /* Truncated, corrupted and wrong-servo replies are rejected. */
    CHECK(ft_parse(reply, sizeof reply - 1, sent, n_sent, 1, 2, params, &error) == -1);
    memcpy(line, reply, sizeof reply);
    line[5] ^= 1;
    CHECK(ft_parse(line, sizeof reply, sent, n_sent, 1, 2, params, &error) == -1);
    CHECK(ft_parse(reply, sizeof reply, sent, n_sent, 2, 2, params, &error) == -1);
    /* A leading noise byte is skipped. */
    line[0] = 0x00;
    memcpy(line + 1, reply, sizeof reply);
    CHECK(ft_parse(line, sizeof reply + 1, sent, n_sent, 1, 2, params, &error) == 0);
}

static void test_hand(void)
{
    CHECK(zone_center_spad(4) == 199); /* ST's documented optical centre */
    CHECK(zone_center_spad(0) == 128 + 8 * 4 + 3 && zone_center_spad(8) == 127 - 8 * 12 - 3);

    zone_t zones[ZONES];
    vec3_t hand, sensor = SENSOR_POS;
    int covered;
    for (int k = 0; k < ZONES; k++)
        zones[k] = (zone_t){900, true}; /* only the ceiling */
    CHECK(!hand_locate(zones, &hand, &covered) && covered == 0);
    for (int k = 0; k < ZONES; k++)
        zones[k] = (zone_t){200, true}; /* hand fills the view */
    CHECK(hand_locate(zones, &hand, &covered) && covered == 9);
    CHECK(NEAR(hand.x, sensor.x, 1e-4f) && NEAR(hand.y, sensor.y, 1e-4f) &&
          NEAR(hand.z, sensor.z + 0.2f, 1e-4f));
    /* Hand over one side only: the estimate shifts that way by one zone step. */
    for (int k = 0; k < ZONES; k++)
        zones[k] = (zone_t){k % ZONE_COLS == 2 ? 200 : 900, true};
    CHECK(hand_locate(zones, &hand, &covered) && covered == 3);
    CHECK(NEAR(hand.y - sensor.y, 0.2f * tanf(ZONE_STEP_SPADS * SPAD_PITCH_RAD), 1e-4f) &&
          NEAR(hand.x, sensor.x, 1e-4f));
    /* Invalid and too-close readings are ignored; a far background does not drag the estimate. */
    for (int k = 0; k < ZONES; k++)
        zones[k] = (zone_t){280, true};
    zones[4] = (zone_t){150, true};
    zones[0] = (zone_t){20, true};
    zones[8] = (zone_t){100, false};
    CHECK(hand_locate(zones, &hand, &covered) && covered == 1 &&
          NEAR(hand.z, sensor.z + 0.15f, 1e-4f));
}

int main(void)
{
    test_fk_matches_urdf();
    test_ik_round_trip();
    test_tick_conversion();
    test_tap_targets_are_reachable();
    test_packets();
    test_reply_parsing();
    test_hand();
    printf(failures ? "tap test: %d check(s) FAILED\n" : "tap test: all checks passed\n", failures);
    return failures != 0;
}
