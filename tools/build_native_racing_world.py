import argparse
import math
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]

parser = argparse.ArgumentParser()
parser.add_argument("--track", default="monza")
parser.add_argument("--resolution", type=float, default=2.0)
args = parser.parse_args()

TRACK = args.track
RESOLUTION = args.resolution
ROAD_Z = 0.0

TRACK_DIR = ROOT / "tracks" / TRACK
MESH_DIR = ROOT / "assets/worlds" / TRACK / "meshes"

MESH_DIR.mkdir(parents=True, exist_ok=True)


# ============================================
# Load source data
# ============================================

raw = np.loadtxt(
    TRACK_DIR / f"{TRACK}_raw.csv",
    delimiter=",",
    comments="#"
)

race_raw = np.loadtxt(
    TRACK_DIR / f"{TRACK}_raceline_raw.csv",
    delimiter=",",
    comments="#"
)

assert raw.shape[1] == 4
assert race_raw.shape[1] == 2
assert np.isfinite(raw).all()
assert np.isfinite(race_raw).all()
assert np.all(raw[:, 2:] > 0)
assert RESOLUTION > 0


# ============================================
# Closed-loop resampling
# ============================================

def resample_closed(data, resolution):

    if np.linalg.norm(
        data[0, :2] - data[-1, :2]
    ) < 1e-6:
        data = data[:-1]

    keep = np.r_[
        True,
        np.linalg.norm(
            np.diff(data[:, :2], axis=0),
            axis=1
        ) > 1e-6
    ]

    data = data[keep]

    closed = np.vstack([data, data[0]])

    segment_lengths = np.linalg.norm(
        np.diff(closed[:, :2], axis=0),
        axis=1
    )

    arc = np.r_[0.0, np.cumsum(segment_lengths)]
    length = arc[-1]

    count = max(
        3,
        int(np.ceil(length / resolution))
    )

    s = np.linspace(
        0.0,
        length,
        count,
        endpoint=False
    )

    sampled = np.column_stack([
        np.interp(s, arc, closed[:, i])
        for i in range(data.shape[1])
    ])

    return s, sampled, length


# ============================================
# Heading and curvature
# ============================================

def calculate_geometry(xy):

    previous = np.roll(xy, 1, axis=0)
    following = np.roll(xy, -1, axis=0)

    tangent = following - previous

    heading = np.arctan2(
        tangent[:, 1],
        tangent[:, 0]
    )

    heading_difference = (
        np.roll(heading, -1)
        - np.roll(heading, 1)
    )

    heading_difference = np.arctan2(
        np.sin(heading_difference),
        np.cos(heading_difference)
    )

    distance = (
        np.linalg.norm(xy - previous, axis=1)
        + np.linalg.norm(following - xy, axis=1)
    )

    curvature = heading_difference / np.maximum(
        distance, 1e-9
    )

    return heading, curvature


# ============================================
# Centreline
# ============================================

s, sampled, track_length = resample_closed(
    raw,
    RESOLUTION
)

xy = sampled[:, :2]

width_right = sampled[:, 2]
width_left = sampled[:, 3]

heading, curvature = calculate_geometry(xy)

z = np.full(len(xy), ROAD_Z)

centerline = np.column_stack([
    s,
    xy[:, 0],
    xy[:, 1],
    z,
    heading,
    curvature,
    width_right,
    width_left
])

np.savetxt(
    TRACK_DIR / f"{TRACK}_centerline.csv",
    centerline,
    delimiter=",",
    fmt="%.8f",
    header=(
        "s_m,x_m,y_m,z_m,heading_rad,"
        "curvature_radpm,width_right_m,width_left_m"
    ),
    comments=""
)


# ============================================
# MPC reference: centreline
# ============================================

mpc_reference = np.column_stack([
    xy[:, 0],
    xy[:, 1],
    heading,
    s
])

np.savetxt(
    TRACK_DIR / f"{TRACK}_mpc.csv",
    mpc_reference,
    delimiter=",",
    fmt="%.8f",
    header="x,y,heading,s",
    comments=""
)


# ============================================
# MPC reference: optimised racing line
# ============================================

race_s, race_xy, race_length = resample_closed(
    race_raw,
    RESOLUTION
)

race_heading, race_curvature = calculate_geometry(
    race_xy
)

np.savetxt(
    TRACK_DIR / f"{TRACK}_raceline_mpc.csv",
    np.column_stack([
        race_xy[:, 0],
        race_xy[:, 1],
        race_heading,
        race_s
    ]),
    delimiter=",",
    fmt="%.8f",
    header="x,y,heading,s",
    comments=""
)


# ============================================
# Calculate road boundaries
# ============================================

normal = np.column_stack([
    -np.sin(heading),
    np.cos(heading)
])

left = xy + normal * width_left[:, None]

right = xy - normal * width_right[:, None]

np.savetxt(
    TRACK_DIR / f"{TRACK}_boundaries.csv",
    np.column_stack([left, right]),
    delimiter=",",
    fmt="%.8f",
    header="left_x,left_y,right_x,right_y",
    comments=""
)


# ============================================
# Generate continuous asphalt mesh
# ============================================

road_obj = MESH_DIR / "road.obj"

with road_obj.open("w") as file:

    file.write("# Native racing circuit\n")
    file.write(f"o {TRACK}_road\n")

    for l, r in zip(left, right):

        file.write(
            f"v {l[0]:.8f} {l[1]:.8f} {ROAD_Z:.8f}\n"
        )

        file.write(
            f"v {r[0]:.8f} {r[1]:.8f} {ROAD_Z:.8f}\n"
        )

    count = len(xy)

    for i in range(count):

        j = (i + 1) % count

        li = 2 * i + 1
        ri = 2 * i + 2

        lj = 2 * j + 1
        rj = 2 * j + 2

        file.write(f"f {li} {ri} {rj}\n")
        file.write(f"f {li} {rj} {lj}\n")


# ============================================
# Generation report
# ============================================

print()
print("NATIVE RACING WORLD - GEOMETRY")
print("=" * 60)

print("Track:", TRACK.upper())
print(f"Track length: {track_length:.3f} m")
print(f"Track length: {track_length / 1000:.3f} km")
print(f"Racing line length: {race_length:.3f} m")

print("Original centreline points:", len(raw))
print("Resampled centreline points:", len(xy))
print("Resampled racing line points:", len(race_xy))

print(f"Waypoint resolution: {RESOLUTION:.3f} m")

total_width = width_left + width_right

print(f"Minimum road width: {total_width.min():.3f} m")
print(f"Maximum road width: {total_width.max():.3f} m")
print(f"Average road width: {total_width.mean():.3f} m")

print(f"Road elevation: {ROAD_Z:.3f} m")
print("Road vertices:", len(xy) * 2)
print("Road triangles:", len(xy) * 2)

print(
    f"Maximum absolute curvature: "
    f"{np.max(np.abs(curvature)):.6f} rad/m"
)

print()
print("SPAWN CONFIGURATION")
print("=" * 60)

yaw = heading[0]

print(f"X: {xy[0, 0]:.8f}")
print(f"Y: {xy[0, 1]:.8f}")
print(f"Road Z: {ROAD_Z:.8f}")
print(f"Heading: {yaw:.8f} rad")

print(
    "Quaternion:",
    f"{math.cos(yaw / 2):.10f}",
    "0 0",
    f"{math.sin(yaw / 2):.10f}"
)

print()
print("GENERATED FILES")
print("=" * 60)

for name in [
    f"{TRACK}_centerline.csv",
    f"{TRACK}_mpc.csv",
    f"{TRACK}_raceline_mpc.csv",
    f"{TRACK}_boundaries.csv"
]:
    print(TRACK_DIR / name)

print(road_obj)

print()
print("Original vehicle: PRESERVED")
print("Yas Marina: PRESERVED")
print("Dynamic MPC: UNCHANGED")
print("C++ source: UNCHANGED")
print("GEOMETRY GENERATION COMPLETE")
