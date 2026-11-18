/* Everything you might tune for the tap test lives here.
 *
 * Base frame (metres): origin on the table directly under the shoulder-pan
 * axis; +x is the way the base faces (pan at mid-range), +y is to the arm's
 * left, +z is up.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---- Where the sensor sits: measure with a ruler from the pan axis. ---- */
#define SENSOR_POS   {0.25f, 0.0f, 0.02f}
/* Unit vectors in the base frame. Default: breakout flat on the breadboard,
 * looking straight up. COL/ROW are the directions a hand moves to shift
 * toward a higher zone column/row; flip a sign if the idle printout shows
 * the hand moving the wrong way. */
#define SENSOR_BORE  {0.0f, 0.0f, 1.0f}
#define SENSOR_COL   {0.0f, 1.0f, 0.0f}
#define SENSOR_ROW   {1.0f, 0.0f, 0.0f}

/* ---- Hand detection ---- */
#define HAND_MIN_MM        60     /* closer than this is ignored */
#define HAND_MAX_MM        300    /* farther than this is not a hand */
#define HAND_DEPTH_MM      50     /* zones within this of the nearest zone are "hand" */
#define ZONE_STEP_SPADS    4      /* zone-centre spacing on the 16x16 array */
#define ZONE_SIZE_SPADS    6      /* each zone is this many SPADs square */
#define SPAD_PITCH_RAD     0.0295f /* 27 deg field of view / 16 SPADs */
#define TOF_BUDGET_MS      20     /* measuring time per zone */
#define TOF_PERIOD_MS      35     /* per zone; the gap leaves time to re-aim. 9 zones = 0.3 s */
#define STABLE_FRAMES      3      /* consecutive frames the hand must hold still */
#define STABLE_RADIUS_M    0.025f

/* ---- Tap behaviour ---- */
#define TAP_STANDOFF_M     0.015f /* stop this far short of the hand; 0 = touch */
#define TAP_HOLD_MS        300
#define TAP_COOLDOWN_MS    1000
#define READY_TIP          {0.10f, 0.0f, 0.30f}  /* tucked pose, clear of the sensor's view */
#define READY_PITCH_RAD    1.05f

/* ---- Motion and safety ---- */
#define CONTROL_PERIOD_MS  20
#define SPEED_TICKS_PER_S  1000   /* peak joint speed, about 88 deg/s */
#define MIN_MOVE_MS        300
#define FLOOR_Z_M          0.05f  /* elbow, wrist and fingertip stay above this */
#define REACH_MIN_M        0.10f  /* horizontal distance of the target from the pan axis */
#define REACH_MAX_M        0.38f
#define LIMIT_MARGIN_TICKS 30
#define MAX_LAG_TICKS      400    /* fault if a joint falls this far behind */
#define MAX_TEMPERATURE_C  65
#define REST_TOLERANCE     200    /* arm must be folded this close to its stops to arm */
/* +1 if a servo's ticks rise in the URDF's positive direction (pan right;
 * lift, elbow and wrist downward), -1 if it is mounted the other way round.
 * Check with the idle printout before arming: see firmware/README.md. */
#define JOINT_SIGNS        {1, 1, 1, 1}
/* Folded rest -> raised pose, in ticks. Same offsets the Mac wave demo ran. */
#define RAISE_OFFSETS      {0, 900, -1400, 900}

#endif
