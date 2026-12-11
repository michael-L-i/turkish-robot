# /// script
# requires-python = ">=3.11"
# dependencies = ["manifold3d>=3", "numpy", "trimesh"]
# ///
"""Printable ice cream cone for the SO-101 gripper, with a flat for the VL53L1X.

    uv run cad/ice_cream_cone.py                 # writes ~/Desktop/so101_ice_cream_cone.stl
    uv run cad/ice_cream_cone.py --out other.stl

A plain cone, tip down, with a round rim. Two parallel flats are notched into
its middle for the jaws, and a third flat on the front carries the sensor.

All sizes in millimetres; heights are measured up from the tip. The grip sizes
come from the SO-101 jaw meshes (TheRobotStudio/SO-ARM100,
Simulation/SO101/assets): the jaw faces are about 25 mm apart when parallel,
and the fingers are at most 21.5 mm tall where they hold the cone.

The STL is written rim-down, which is how to print it: no supports needed.
"""

import argparse
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold

# ---- Cone ----
HEIGHT = 110.0
TIP_DIAMETER = 18.0
RIM_DIAMETER = 56.0        # a 60-75 mm foam ball sits in this rim
WALL = 1.6
SOLID_TIP = 12.0           # the hollow starts this far above the tip

# ---- Grip: two parallel flats for the jaws (on +X and -X) ----
GRIP_ACROSS = 25.0         # distance between the flats
GRIP_BOTTOM = 38.0         # the cone is wider than the flats from here up, so both ends have a ledge
GRIP_HEIGHT = 24.0         # fingers are 21.5 tall
FLAT_WALL = 2.0

# ---- Sensor flat on +Y (Adafruit VL53L1X breakout, about 25.4 x 17.8) ----
SENSOR_FLAT_DISTANCE = 17.0   # from the cone's axis
SENSOR_FLAT_TOP = 92.0        # the rim is round above this
BOARD = (25.4, 17.8)          # width, height; only used to place the slot
BOARD_CENTRE = 80.0
HEADER_SLOT = (19.0, 6.0)     # width, height: header pins and jumper plugs pass into the cone
HEADER_SLOT_BELOW_BOARD_TOP = 0.5

# ---- Wire exit on -Y, facing back along the arm ----
WIRE_HOLE_DIAMETER = 10.0
WIRE_HOLE_HEIGHT = 80.0

SEGMENTS = 128
BIG = 100.0


def radius(z: float) -> float:
    return TIP_DIAMETER / 2 + (RIM_DIAMETER - TIP_DIAMETER) / 2 * z / HEIGHT


def box(x0, x1, y0, y1, z0, z1) -> Manifold:
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def wedge(start: float, z_low: float, z_high: float, low_slope: float, high_slope: float) -> Manifold:
    """Everything beyond x = start between two heights. Each end can climb or
    drop at 45 degrees with distance (slope +1 / -1) so that ledges print
    without supports."""
    far = start + BIG
    profile = [(start, z_low), (far, z_low + low_slope * BIG),
               (far, z_high + high_slope * BIG), (start, z_high)]
    return Manifold.hull_points([[x, y, z] for x, z in profile for y in (-BIG, BIG)])


def build() -> Manifold:
    cone = Manifold.cylinder(HEIGHT, radius(0), radius(HEIGHT), SEGMENTS)
    cavity = Manifold.cylinder(HEIGHT + 1, radius(0) - WALL, radius(HEIGHT + 1) - WALL, SEGMENTS)
    # Pointed floor, so the closed tip prints as a self-supporting cone when rim-down.
    cavity ^= Manifold.cylinder(BIG, 0, BIG, SEGMENTS).translate([0, 0, SOLID_TIP])

    grip_top = GRIP_BOTTOM + GRIP_HEIGHT
    half = GRIP_ACROSS / 2
    for turn in (0, 180):   # the two jaw flats
        # Outside: square ledge at the top (it carries the weight), 45 degrees at the bottom.
        cone -= wedge(half, GRIP_BOTTOM, grip_top, -1, 0).rotate([0, 0, turn])
        # Inside: keep a wall behind each flat, sloped where it rejoins the round wall.
        cavity -= wedge(half - FLAT_WALL, -1, grip_top + FLAT_WALL, 0, 1).rotate([0, 0, turn])

    # Sensor flat: same idea, turned to face +Y.
    cone -= wedge(SENSOR_FLAT_DISTANCE, -1, SENSOR_FLAT_TOP, 0, 0).rotate([0, 0, 90])
    cavity -= wedge(SENSOR_FLAT_DISTANCE - FLAT_WALL, -1, SENSOR_FLAT_TOP + FLAT_WALL, 0, 1).rotate([0, 0, 90])

    slot_w, slot_h = HEADER_SLOT
    slot_top = BOARD_CENTRE + BOARD[1] / 2 - HEADER_SLOT_BELOW_BOARD_TOP
    slot = box(-slot_w / 2, slot_w / 2, 0, SENSOR_FLAT_DISTANCE + 1, slot_top - slot_h, slot_top)

    wire_hole = (
        Manifold.cylinder(BIG, WIRE_HOLE_DIAMETER / 2, circular_segments=48)
        .rotate([90, 0, 0])                                   # axis along -Y
        .translate([0, 0, WIRE_HOLE_HEIGHT])
    )
    return cone - cavity - slot - wire_hole


def to_trimesh(solid: Manifold) -> trimesh.Trimesh:
    mesh = solid.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=Path.home() / "Desktop" / "so101_ice_cream_cone.stl")
    args = parser.parse_args()

    upright = build()
    printable = upright.rotate([180, 0, 0]).translate([0, 0, HEIGHT])   # rim on the bed
    part = to_trimesh(printable)
    part.export(args.out)
    size = part.bounds[1] - part.bounds[0]
    print(f"Wrote {args.out} (rim-down, ready to print)")
    print(f"  size {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm, watertight: {part.is_watertight}")
    print(f"  plastic if printed solid: {part.volume / 1000:.1f} cm3 = {part.volume / 1000 * 1.24:.0f} g PLA")
    print(f"  jaw flats: {GRIP_ACROSS:.0f} apart, {GRIP_HEIGHT:.0f} tall; ledge above "
          f"{radius(GRIP_BOTTOM + GRIP_HEIGHT) - GRIP_ACROSS / 2:.1f}, below {radius(GRIP_BOTTOM) - GRIP_ACROSS / 2:.1f}")


if __name__ == "__main__":
    main()
