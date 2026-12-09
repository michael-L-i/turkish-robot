#include "kinematics.h"

#include <math.h>
#include <stddef.h>

#include "config.h"

/* Planar constants derived from so101_new_calib.urdf (see tools/urdf_fk.py).
 * Shoulder lift, elbow and wrist flex share one vertical plane that turns with
 * the pan joint; the fingertip (gripper_frame_link) lies in that plane.
 * (r, z) = horizontal distance from the pan axis, height above the table. */
#define SHOULDER_R 0.030399f
#define SHOULDER_Z 0.116600f
#define L1         0.116000f /* shoulder lift -> elbow */
#define L2         0.135000f /* elbow -> wrist flex */
#define L3         0.159423f /* wrist flex -> fingertip */
/* Elevation of each link above horizontal when all joints are zero. A positive
 * joint angle rotates everything after it downward. Positive pan turns right. */
#define A1         1.327013f
#define A2         0.038528f
#define A3         (-0.049576f)

#define TICKS_PER_RAD (4096.0f / 6.2831853f)
static const int8_t SIGNS[ARM_JOINTS] = JOINT_SIGNS;

joints_t ticks_to_joints(const limits_t *limits, const ticks_t *ticks)
{
    joints_t joints;
    for (int i = 0; i < ARM_JOINTS; i++)
    {
        float mid = 0.5f * (limits->min[i] + limits->max[i]);
        joints.q[i] = SIGNS[i] * (ticks->t[i] - mid) / TICKS_PER_RAD;
    }
    return joints;
}

ticks_t joints_to_ticks(const limits_t *limits, const joints_t *joints)
{
    ticks_t ticks;
    for (int i = 0; i < ARM_JOINTS; i++)
    {
        float mid = 0.5f * (limits->min[i] + limits->max[i]);
        ticks.t[i] = (int16_t)lroundf(mid + SIGNS[i] * joints->q[i] * TICKS_PER_RAD);
    }
    return ticks;
}

bool within_limits(const limits_t *limits, const ticks_t *ticks, int margin)
{
    for (int i = 0; i < ARM_JOINTS; i++)
        if (ticks->t[i] < limits->min[i] + margin || ticks->t[i] > limits->max[i] - margin)
            return false;
    return true;
}

static vec3_t in_plane(float r, float z, float pan)
{
    return (vec3_t){r * cosf(pan), -r * sinf(pan), z};
}

void arm_fk(const joints_t *joints, vec3_t *elbow, vec3_t *wrist, vec3_t *tip)
{
    const float *q = joints->q;
    float a1 = A1 - q[LIFT];
    float a2 = A2 - q[LIFT] - q[ELBOW];
    float a3 = A3 - q[LIFT] - q[ELBOW] - q[WRIST];
    float r = SHOULDER_R + L1 * cosf(a1), z = SHOULDER_Z + L1 * sinf(a1);
    if (elbow)
        *elbow = in_plane(r, z, q[PAN]);
    r += L2 * cosf(a2);
    z += L2 * sinf(a2);
    if (wrist)
        *wrist = in_plane(r, z, q[PAN]);
    r += L3 * cosf(a3);
    z += L3 * sinf(a3);
    if (tip)
        *tip = in_plane(r, z, q[PAN]);
}

bool arm_ik(vec3_t tip, float pitch, joints_t *out)
{
    float r = hypotf(tip.x, tip.y);
    /* Wrist position, measured from the shoulder-lift axis. */
    float dr = r - L3 * cosf(pitch) - SHOULDER_R;
    float dz = tip.z - L3 * sinf(pitch) - SHOULDER_Z;
    float d = hypotf(dr, dz);
    if (d > L1 + L2 - 1e-4f || d < fabsf(L1 - L2) + 1e-4f)
        return false;
    /* Elbow-up solution: the upper arm sits above the shoulder-to-wrist line. */
    float a1 = atan2f(dz, dr) + acosf((L1 * L1 + d * d - L2 * L2) / (2.0f * L1 * d));
    float a2 = atan2f(dz - L1 * sinf(a1), dr - L1 * cosf(a1));
    out->q[PAN] = -atan2f(tip.y, tip.x);
    out->q[LIFT] = A1 - a1;
    out->q[ELBOW] = A2 - a2 - out->q[LIFT];
    out->q[WRIST] = A3 - pitch - out->q[LIFT] - out->q[ELBOW];
    return true;
}

bool arm_solve(const limits_t *limits, vec3_t tip, float preferred_pitch, ticks_t *out)
{
    static const float offsets[] = {0.0f,   -0.26f, 0.26f,  -0.52f, 0.52f,
                                    -0.79f, 0.79f,  -1.05f, 1.05f};
    for (size_t i = 0; i < sizeof offsets / sizeof offsets[0]; i++)
    {
        joints_t joints;
        if (!arm_ik(tip, preferred_pitch + offsets[i], &joints))
            continue;
        ticks_t ticks = joints_to_ticks(limits, &joints);
        if (within_limits(limits, &ticks, LIMIT_MARGIN_TICKS))
        {
            *out = ticks;
            return true;
        }
    }
    return false;
}

bool path_clear(const limits_t *limits, const ticks_t *from, const ticks_t *to, float floor_z)
{
    enum
    {
        STEPS = 16
    };
    for (int step = 0; step <= STEPS; step++)
    {
        ticks_t ticks;
        for (int i = 0; i < ARM_JOINTS; i++)
            ticks.t[i] = (int16_t)(from->t[i] + (to->t[i] - from->t[i]) * step / STEPS);
        joints_t joints = ticks_to_joints(limits, &ticks);
        vec3_t elbow, wrist, tip;
        arm_fk(&joints, &elbow, &wrist, &tip);
        if (elbow.z < floor_z || wrist.z < floor_z || tip.z < floor_z)
            return false;
    }
    return true;
}
