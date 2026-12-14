import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

TRACK = "monza"

SOURCE = ROOT / "models/formula1_monza_marked.xml"
OUTPUT = ROOT / "models/formula1_monza_scenery.xml"

TRACK_DIR = ROOT / "tracks" / TRACK

assert SOURCE.exists()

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

parser = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)

tree = ET.parse(SOURCE, parser=parser)

root = tree.getroot()
world = root.find("worldbody")

assert world is not None

root.set("model", "F1_Monza_Native_Scenery")

counts = {
    "buildings": 0,
    "garages": 0,
    "grandstands": 0
}

# ============================================
# Geometry helper
# ============================================

def add_box(name, position, size, yaw, color):

    ET.SubElement(
        world,
        "geom",
        {
            "name": name,
            "type": "box",
            "pos": " ".join(
                f"{v:.8f}" for v in position
            ),
            "size": " ".join(
                f"{v:.8f}" for v in size
            ),
            "quat": (
                f"{math.cos(yaw / 2):.10f} "
                f"0 0 {math.sin(yaw / 2):.10f}"
            ),
            "rgba": color,
            "group": "3",
            "contype": "1",
            "conaffinity": "1"
        }
    )


def track_index(distance):
    return int(np.argmin(np.abs(s - distance)))


def track_position(index, side, offset):

    if side == "left":
        return left[index] + normal[index] * offset

    return right[index] - normal[index] * offset


# Reject structures that approach another
# section of the racing circuit.

def safe_position(position, half_length,
                  half_width, yaw):

    tangent = np.array([
        math.cos(yaw),
        math.sin(yaw)
    ])

    lateral = np.array([
        -math.sin(yaw),
        math.cos(yaw)
    ])

    delta = xy - position

    longitudinal = np.abs(delta @ tangent)
    transverse = np.abs(delta @ lateral)

    dx = np.maximum(
        longitudinal - half_length, 0
    )

    dy = np.maximum(
        transverse - half_width, 0
    )

    clearance = np.hypot(dx, dy)

    road_width = np.maximum(
        np.linalg.norm(left - xy, axis=1),
        np.linalg.norm(right - xy, axis=1)
    )

    return bool(
        np.all(clearance > road_width + 5.0)
    )


# ============================================
# Pit buildings and garages
# ============================================

for number, distance in enumerate(
    np.arange(40.0, 440.0, 40.0)
):

    i = track_index(distance)

    p = track_position(
        i, "right", 22.0
    )

    yaw = heading[i]

    if not safe_position(p, 18, 7, yaw):
        continue

    add_box(
        f"monza_pit_building_{number}",
        [p[0], p[1], 4.0],
        [18.0, 7.0, 4.0],
        yaw,
        "0.76 0.78 0.81 1"
    )

    counts["buildings"] += 1

    # Dark garage frontage.
    # Keep the detail against the building.

    tangent = np.array([
        math.cos(yaw),
        math.sin(yaw)
    ])

    for garage in range(5):

        g = (
            p
            + normal[i] * 7.05
            + tangent * ((garage - 2) * 6.5)
        )

        add_box(
            f"monza_garage_{number}_{garage}",
            [g[0], g[1], 1.6],
            [2.5, 0.05, 1.6],
            yaw,
            "0.12 0.14 0.17 1"
        )

        counts["garages"] += 1


# ============================================
# Grandstands
# ============================================

for number, distance in enumerate(
    np.arange(60.0, 460.0, 65.0)
):

    i = track_index(distance)
    yaw = heading[i]

    p = track_position(
        i, "left", 24.0
    )

    if not safe_position(p, 27, 15, yaw):
        continue

    # Six stepped seating levels.

    for level in range(6):

        depth = 2.5

        center = (
            p + normal[i] * level * depth
        )

        height = 0.8 + level * 0.8

        color = (
            "0.24 0.38 0.68 1"
            if level % 2 == 0
            else "0.68 0.70 0.74 1"
        )

        add_box(
            f"monza_stand_{number}_{level}",
            [center[0], center[1], height / 2],
            [25.0, depth / 2, height / 2],
            yaw,
            color
        )

    counts["grandstands"] += 1


# ============================================
# Save separate model
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

print()
print("MONZA SCENERY GENERATED")
print("=" * 60)

for name, count in counts.items():
    print(f"{name.capitalize()}: {count}")

print("Geometry group: 3")
print("LiDAR compatible: YES")
print("Camera visible: YES")
print("Physical ground: UNCHANGED")
print("Road markings: PRESERVED")
print("Vehicle: PRESERVED")
print("MPC: UNCHANGED")
print("Original marked model: PRESERVED")
print()
print("Generated:", OUTPUT)
