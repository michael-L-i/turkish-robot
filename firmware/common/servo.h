/* Talk to the arm's servos (IDs 1-4: pan, lift, elbow, wrist flex) through the
 * Seeed driver board. Wrist roll (5) and gripper (6) are never commanded. */
#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>

#include "arm.h"

bool servo_ping(int joint);
/* Read a 1- or 2-byte register; retried a few times. False if the servo stays silent. */
bool servo_read(int joint, uint8_t address, uint8_t width, uint16_t *value);
/* Broadcast writes: servos send no reply to these. */
void servo_torque(bool on);
void servo_goal(const ticks_t *goal);
/* Read every joint's limits and position. On failure returns false with the
 * silent joint's index in *silent. */
bool servo_read_arm(limits_t *limits, ticks_t *now, int *silent);
/* One health check per call, cycling through the joints: is each keeping up
 * with `goal`, cool, and answering? Returns NULL when healthy, else the reason
 * with the joint's index in *joint. */
const char *servo_health(const ticks_t *goal, int max_lag_ticks, int max_temperature_c, int *joint);
/* Print what the link to the driver board looks like electrically, and try the
 * D1/D0 wires both ways round. Returns true if it found a way that works. */
bool servo_diagnose(void);

#endif
