"""Forward kinematics straight from the SO-101 URDF, used to derive and
cross-check the planar constants in src/kinematics.c.

    python3 firmware/tools/urdf_fk.py path/to/so101_new_calib.urdf

URDF: TheRobotStudio/SO-ARM100, Simulation/SO101/so101_new_calib.urdf
(joint zero = middle of each joint's range, matching lerobot calibration).
"""
import math, re, sys

CHAIN = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper_frame_joint"]

def mul(a, b): return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
def rot(axis, t):
    c, s = math.cos(t), math.sin(t)
    m = {"x": [[1,0,0],[0,c,-s],[0,s,c]], "y": [[c,0,s],[0,1,0],[-s,0,c]], "z": [[c,-s,0],[s,c,0],[0,0,1]]}[axis]
    return [r + [0] for r in m] + [[0,0,0,1]]
def origin(xyz, rpy):
    m = mul(mul(rot("z", rpy[2]), rot("y", rpy[1])), rot("x", rpy[0]))
    for i in range(3): m[i][3] = xyz[i]
    return m

def load(path):
    joints = {}
    for m in re.finditer(r'<joint name="([^"]+)" type="[^"]+">(.*?)</joint>', open(path).read(), re.S):
        o = re.search(r'<origin xyz="([^"]+)" rpy="([^"]+)"', m.group(2))
        joints[m.group(1)] = origin(*[[float(v) for v in g.split()] for g in o.groups()])
    return joints

def fk(joints, q):
    """q: pan, lift, elbow, wrist_flex, wrist_roll (rad). Returns joint-origin points and the tip."""
    t, points = [[float(i == j) for j in range(4)] for i in range(4)], []
    for name, angle in zip(CHAIN, list(q) + [0.0]):
        t = mul(t, joints[name])
        points.append([t[i][3] for i in range(3)])
        t = mul(t, rot("z", angle))
    return points

if __name__ == "__main__":
    j = load(sys.argv[1])
    for label, q in [("zero", [0]*5), ("lift+0.5", [0,.5,0,0,0]), ("elbow+0.5", [0,0,.5,0,0]),
                     ("wrist+0.5", [0,0,0,.5,0]), ("pan+0.5", [.5,0,0,0,0])]:
        print(label, [[round(v, 4) for v in p] for p in fk(j, q)])
