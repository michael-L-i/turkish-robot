/* SO-101 arm geometry: ticks <-> joint angles <-> fingertip position.
 * Portable C, no hardware access; also compiled on the Mac for tests. */
#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdbool.h>
#include <stdint.h>

#include "arm.h"

typedef struct
{
    float x, y, z;
} vec3_t;
typedef struct
{
    float q[ARM_JOINTS];
} joints_t; /* radians, URDF sign and zero */

/* Joint zero is the middle of each servo's stored range (lerobot calibration). */
joints_t ticks_to_joints(const limits_t *limits, const ticks_t *ticks);
ticks_t joints_to_ticks(const limits_t *limits, const joints_t *joints);
bool within_limits(const limits_t *limits, const ticks_t *ticks, int margin);

/* Positions of the elbow, wrist and fingertip in the base frame. Any may be NULL. */
void arm_fk(const joints_t *joints, vec3_t *elbow, vec3_t *wrist, vec3_t *tip);

/* Joint angles that put the fingertip at `tip` with the gripper pointing
 * `pitch` radians above horizontal. False if the point is out of reach. */
bool arm_ik(vec3_t tip, float pitch, joints_t *out);

/* IK that also respects joint limits, trying several gripper pitches. */
bool arm_solve(const limits_t *limits, vec3_t tip, float preferred_pitch, ticks_t *out);

/* True if a straight joint-space move keeps elbow, wrist and tip above floor_z. */
bool path_clear(const limits_t *limits, const ticks_t *from, const ticks_t *to, float floor_z);

#endif
