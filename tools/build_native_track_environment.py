import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

TRACK = "monza"

SOURCE = ROOT / "models/formula1_monza_scenery.xml"
OUTPUT = ROOT / "models/formula1_monza_environment.xml"

TRACK_DIR = ROOT / "tracks" / TRACK

assert SOURCE.exists()

rng = np.random.default_rng(42)

reference = np.loadtxt(
    TRACK_DIR / "monza_mpc.csv",
    delimiter=",",
    skiprows=1
)

boundaries = np.loadtxt(
    TRACK_DIR / "monza_boundaries.csv",
    delimiter=",",
    skiprows=1
)

xy = reference[:, :2]
heading = reference[:, 2]
s = reference[:, 3]

left = boundaries[:, :2]
right = boundaries[:, 2:]

normal = np.column_stack([
    -np.sin(heading),
    np.cos(heading)
])

road_width = np.maximum(
    np.linalg.norm(left - xy, axis=1),
    np.linalg.norm(right - xy, axis=1)
)

parser = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)

tree = ET.parse(SOURCE, parser=parser)
root = tree.getroot()

world = root.find("worldbody")

assert world is not None

root.set("model", "F1_Monza_Native_Environment")

occupied = []

# ============================================
# Existing building footprints
# ============================================

for geom in world.findall("geom"):

    name = geom.get("name", "")

    if name.startswith((
        "monza_pit_building_",
        "monza_stand_"
    )):

        p = np.array([
            float(v)
            for v in geom.get("pos").split()
        ])

        size = np.array([
            float(v)
            for v in geom.get("size").split()
        ])

        radius = np.linalg.norm(size[:2])

        occupied.append((p[:2], radius))


# ============================================
# Geometry helper
# ============================================

def add_geom(name, kind, pos, size,
             rgba, yaw=0.0, collision=True):

    ET.SubElement(
        world,
        "geom",
        {
            "name": name,
            "type": kind,
            "pos": " ".join(
                f"{v:.8f}" for v in pos
            ),
            "size": " ".join(
                f"{v:.8f}" for v in size
            ),
            "quat": (
                f"{math.cos(yaw / 2):.10f} "
                f"0 0 {math.sin(yaw / 2):.10f}"
            ),
            "rgba": rgba,
            "group": "3",
            "contype": "1" if collision else "0",
            "conaffinity": "1" if collision else "0"
        }
    )


def track_index(distance):

    return int(
        np.argmin(np.abs(s - distance))
    )


def safe_position(position, radius):

    clearance = np.linalg.norm(
        xy - position,
        axis=1
    )

    if np.any(
        clearance < road_width + radius + 5.0
    ):
        return False

    for p, r in occupied:

        if np.linalg.norm(
            position - p
        ) < radius + r + 1.0:

            return False

    return True


# ============================================
# Generate trackside trees
# ============================================

tree_count = 0
TARGET_TREES = 150

for distance in np.arange(
    500.0, s[-1], 25.0
):

    if tree_count >= TARGET_TREES:
        break

    i = track_index(distance)

    for side in [-1, 1]:

        if tree_count >= TARGET_TREES:
            break

        offset = rng.uniform(12.0, 30.0)

        edge = left[i] if side == 1 else right[i]

        p = (
            edge
            + side * normal[i] * offset
        )

        height = rng.uniform(5.0, 10.0)

        canopy_radius = rng.uniform(
            1.5, 2.8
        )

        if not safe_position(
            p, canopy_radius
        ):
            continue

        trunk_height = height * 0.55

        trunk_radius = rng.uniform(
            0.18, 0.35
        )

        add_geom(
            f"monza_tree_trunk_{tree_count}",
            "cylinder",
            [p[0], p[1], trunk_height / 2],
            [trunk_radius, trunk_height / 2],
            "0.32 0.20 0.10 1"
        )

        canopy_height = height * 0.25

        green = rng.uniform(0.28, 0.45)

        add_geom(
            f"monza_tree_canopy_{tree_count}",
            "ellipsoid",
            [
                p[0],
                p[1],
                height - canopy_height
            ],
            [
                canopy_radius,
                canopy_radius,
                canopy_height
            ],
            f"0.08 {green:.3f} 0.06 1",
            collision=False
        )

        occupied.append(
            (p.copy(), canopy_radius)
        )

        tree_count += 1


# ============================================
# Generate trackside landmark boards
# ============================================

board_count = 0

for distance in np.arange(
    500.0, s[-1], 150.0
):

    i = track_index(distance)

    p = (
        right[i] - normal[i] * 7.0
    )

    if not safe_position(p, 0.5):
        continue

    yaw = heading[i]

    add_geom(
        f"monza_board_post_{board_count}",
        "cylinder",
        [p[0], p[1], 0.8],
        [0.06, 0.8],
        "0.50 0.50 0.50 1"
    )

    add_geom(
        f"monza_landmark_board_{board_count}",
        "box",
        [p[0], p[1], 1.65],
        [0.06, 0.45, 0.30],
        "0.95 0.95 0.95 1",
        yaw=yaw
    )

    occupied.append((p.copy(), 0.5))

    board_count += 1


# ============================================
# Generate overhead gantries
# ============================================

bridge_count = 0

for distance in [20.0, 1800.0, 3600.0]:

    i = track_index(distance)

    yaw = heading[i]

    left_post = left[i] + normal[i] * 9.0
    right_post = right[i] - normal[i] * 9.0

    if not safe_position(left_post, 0.4):
        continue

    if not safe_position(right_post, 0.4):
        continue

    center = (
        left_post + right_post
    ) / 2.0

    span = np.linalg.norm(
        left_post - right_post
    )

    height = 7.0

    for side, p in [
        ("left", left_post),
        ("right", right_post)
    ]:

        add_geom(
            f"monza_gantry_{bridge_count}_{side}",
            "box",
            [p[0], p[1], height / 2],
            [0.25, 0.25, height / 2],
            "0.42 0.44 0.47 1",
            yaw=yaw
        )

        occupied.append((p.copy(), 0.4))

    add_geom(
        f"monza_gantry_beam_{bridge_count}",
        "box",
        [center[0], center[1], height],
        [0.6, span / 2 + 0.25, 0.5],
        "0.18 0.22 0.28 1",
        yaw=yaw
    )

    bridge_count += 1


# ============================================
# Save environment
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

additional = (
    tree_count * 2
    + board_count * 2
    + bridge_count * 3
)

print()
print("MONZA ENVIRONMENT GENERATED")
print("=" * 60)
print("Trees:", tree_count)
print("Landmark boards:", board_count)
print("Overhead gantries:", bridge_count)
print("Additional geometries:", additional)

print()
print("Buildings: PRESERVED")
print("Grandstands: PRESERVED")
print("Road markings: PRESERVED")
print("Physical barriers: PRESERVED")
print("Ground collision: UNCHANGED")
print("Vehicle dynamics: UNCHANGED")
print("Dynamic MPC: UNCHANGED")
print("External GLB: NOT REQUIRED")

print()
print("Generated:", OUTPUT)
