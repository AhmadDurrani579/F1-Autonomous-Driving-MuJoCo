import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

parser = argparse.ArgumentParser()
parser.add_argument("--track", default="monza")
args = parser.parse_args()

TRACK = args.track

SOURCE = ROOT / f"models/formula1_{TRACK}.xml"
OUTPUT = ROOT / f"models/formula1_{TRACK}_barriers.xml"

BOUNDARIES = (
    ROOT / "tracks" / TRACK /
    f"{TRACK}_boundaries.csv"
)

RUNOFF = 3.0
HEIGHT = 1.0
THICKNESS = 0.20

MAX_SEGMENT_LENGTH = 10.0
MAX_DEVIATION = 0.05

GROUP = "3"

assert SOURCE.exists()
assert BOUNDARIES.exists()

# ============================================
# Load road boundaries
# ============================================

boundary = np.loadtxt(
    BOUNDARIES,
    delimiter=",",
    skiprows=1
)

assert boundary.shape[1] == 4
assert np.isfinite(boundary).all()

left = boundary[:, :2]
right = boundary[:, 2:]

width_vector = left - right

width = np.linalg.norm(
    width_vector,
    axis=1,
    keepdims=True
)

assert np.all(width > 0)

normal = width_vector / width

# Offset barriers outside asphalt.

left_barrier = (
    left + RUNOFF * normal
)

right_barrier = (
    right - RUNOFF * normal
)

# ============================================
# Simplify barrier paths
# ============================================

def simplify_closed(points):

    points = np.vstack([
        points,
        points[0]
    ])

    segments = []
    i = 0

    while i < len(points) - 1:

        best = i + 1

        for j in range(i + 2, len(points)):

            a = points[i]
            b = points[j]

            delta = b - a

            length = np.linalg.norm(delta)

            if length > MAX_SEGMENT_LENGTH:
                break

            if length < 1e-9:
                break

            intermediate = points[i+1:j]

            direction = delta / length

            relative = intermediate - a

            projection = np.clip(
                relative @ direction,
                0.0,
                length
            )

            nearest = (
                a + projection[:, None] * direction
            )

            deviation = np.linalg.norm(
                intermediate - nearest,
                axis=1
            )

            if (
                len(deviation) and
                deviation.max() > MAX_DEVIATION
            ):
                break

            best = j

        segments.append((
            points[i],
            points[best]
        ))

        i = best

    return segments


left_segments = simplify_closed(
    left_barrier
)

right_segments = simplify_closed(
    right_barrier
)

# ============================================
# Load working native world
# ============================================

xml_parser = ET.XMLParser(
    target=ET.TreeBuilder(
        insert_comments=True
    )
)

tree = ET.parse(
    SOURCE,
    parser=xml_parser
)

root = tree.getroot()

worldbody = root.find("worldbody")
asset = root.find("asset")

assert worldbody is not None
assert asset is not None

ground = worldbody.find(
    f"./geom[@name='{TRACK}_ground']"
)

assert ground is not None

ground_z = float(
    ground.get("pos", "0 0 0").split()[2]
)

root.set(
    "model",
    f"F1_{TRACK.capitalize()}_Native_Barriers"
)

# ============================================
# Barrier material
# ============================================

material_name = f"{TRACK}_barrier_material"

ET.SubElement(
    asset,
    "material",
    {
        "name": material_name,
        "rgba": "0.65 0.68 0.72 1",
        "specular": "0.2",
        "shininess": "0.2"
    }
)

# ============================================
# Generate physical barrier geometries
# ============================================

def create_barriers(segments, side):

    count = 0
    total_length = 0.0

    for index, (a, b) in enumerate(segments):

        delta = b - a

        length = float(
            np.linalg.norm(delta)
        )

        if length < 1e-6:
            continue

        center = (a + b) / 2.0

        yaw = math.atan2(
            delta[1],
            delta[0]
        )

        qw = math.cos(yaw / 2)
        qz = math.sin(yaw / 2)

        half_length = (
            length / 2.0 + 0.02
        )

        ET.SubElement(
            worldbody,
            "geom",
            {
                "name": (
                    f"{TRACK}_barrier_"
                    f"{side}_{index:04d}"
                ),

                "type": "box",

                "pos": (
                    f"{center[0]:.8f} "
                    f"{center[1]:.8f} "
                    f"{ground_z + HEIGHT/2:.8f}"
                ),

                "quat": (
                    f"{qw:.10f} "
                    f"0 0 {qz:.10f}"
                ),

                "size": (
                    f"{half_length:.8f} "
                    f"{THICKNESS/2:.8f} "
                    f"{HEIGHT/2:.8f}"
                ),

                "group": GROUP,

                "material": material_name,

                "contype": "1",
                "conaffinity": "1",

                "condim": "3",

                "friction": (
                    "0.8 0.005 0.0001"
                ),

                "solref": "0.02 1",

                "solimp": "0.9 0.95 0.001"
            }
        )

        count += 1
        total_length += length

    return count, total_length


left_count, left_length = create_barriers(
    left_segments,
    "left"
)

right_count, right_length = create_barriers(
    right_segments,
    "right"
)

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
print("NATIVE TRACK BARRIERS GENERATED")
print("=" * 60)

print("Track:", TRACK.upper())

print("Left barriers:", left_count)
print("Right barriers:", right_count)

print(
    "Total barrier geometries:",
    left_count + right_count
)

print(
    f"Total barrier length: "
    f"{left_length + right_length:.3f} m"
)

print(f"Height: {HEIGHT:.2f} m")
print(f"Thickness: {THICKNESS:.2f} m")
print(f"Runoff offset: {RUNOFF:.2f} m")

print("Geometry group:", GROUP)
print("Physical collision: ENABLED")
print("LiDAR geometry filter: COMPATIBLE")
print("Original ground: PRESERVED")
print("Original vehicle: PRESERVED")
print("Original Monza model: PRESERVED")
print("MPC: UNCHANGED")

print()
print("Generated:", OUTPUT)
