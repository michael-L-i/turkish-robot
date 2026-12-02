/* Everything you might tune for the wave demo. Same motion as
 * experiments/full_arm_wave.py on the Mac, minus the gripper (the Nucleo only
 * drives the four arm joints: pan, lift, elbow, wrist flex).
 */
#ifndef CONFIG_H
#define CONFIG_H

#define RAISE_FROM_REST   {0, 900, -1400, 900}   /* folded rest -> raised pose, ticks */
#define WAVE_AMPLITUDE    {130, 0, 0, 260}       /* ticks either side of the raised pose */
#define WAVE_CYCLES       4
#define WAVE_PERIOD_S     1.1f

#define CONTROL_PERIOD_MS  20
#define MOVE_SPEED         900.0f    /* ticks/s for unfolding and folding */
#define WAVE_SPEED         1800.0f   /* ticks/s while waving */
#define ACCELERATION       10000.0f  /* ticks/s^2 */
#define LIMIT_MARGIN_TICKS 30
#define MAX_LAG_TICKS      500       /* fault if a joint falls this far behind */
#define MAX_TEMPERATURE_C  65
#define REST_TOLERANCE     200       /* arm must be folded this close to its stops to start */

#endif
