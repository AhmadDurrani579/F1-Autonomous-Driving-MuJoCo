import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

parser = argparse.ArgumentParser()
parser.add_argument("--track", default="monza")
args = parser.parse_args()

TRACK = args.track

SOURCE = ROOT / f"models/formula1_{TRACK}_barriers.xml"
OUTPUT = ROOT / f"models/formula1_{TRACK}_marked.xml"

TRACK_DIR = ROOT / "tracks" / TRACK
MESH_DIR = ROOT / "assets/worlds" / TRACK / "meshes"

CENTER_WIDTH = 0.25
EDGE_WIDTH = 0.15
EDGE_INSET = 0.15
MARKING_Z = 0.012

assert SOURCE.exists()

# ============================================
# Load existing trajectory and boundaries
# ============================================

reference = np.loadtxt(
    TRACK_DIR / f"{TRACK}_mpc.csv",
    delimiter=",",
    skiprows=1
)

boundaries = np.loadtxt(
    TRACK_DIR / f"{TRACK}_boundaries.csv",
    delimiter=",",
    skiprows=1
)

assert reference.shape[1] == 4
assert boundaries.shape[1] == 4
assert len(reference) == len(boundaries)
assert np.isfinite(reference).all()
assert np.isfinite(boundaries).all()

center = reference[:, :2]
heading = reference[:, 2]

left = boundaries[:, :2]
right = boundaries[:, 2:]

normal = np.column_stack([
    -np.sin(heading),
    np.cos(heading)
])

# Keep edge markings inside the asphalt.

left = left - EDGE_INSET * normal
right = right + EDGE_INSET * normal

# ============================================
# Generate continuous marking mesh
# ============================================

def generate_strip(points, width, name):

    inner = points + normal * width / 2
    outer = points - normal * width / 2

    path = MESH_DIR / f"{name}.obj"

    count = len(points)

    with path.open("w") as file:

        file.write(f"o {name}\n")

        for a, b in zip(inner, outer):

            file.write(
                f"v {a[0]:.8f} "
                f"{a[1]:.8f} "
                f"{MARKING_Z:.8f}\n"
            )

            file.write(
                f"v {b[0]:.8f} "
                f"{b[1]:.8f} "
                f"{MARKING_Z:.8f}\n"
            )

        for i in range(count):

            j = (i + 1) % count

            ai = 2 * i + 1
            bi = 2 * i + 2

            aj = 2 * j + 1
            bj = 2 * j + 2

            file.write(f"f {ai} {bi} {bj}\n")
            file.write(f"f {ai} {bj} {aj}\n")

    return path


center_mesh = generate_strip(
    center,
    CENTER_WIDTH,
    "yellow_centerline"
)

left_mesh = generate_strip(
    left,
    EDGE_WIDTH,
    "white_left_boundary"
)

right_mesh = generate_strip(
    right,
    EDGE_WIDTH,
    "white_right_boundary"
)

# ============================================
# Load working barrier model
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

asset = root.find("asset")
worldbody = root.find("worldbody")

assert asset is not None
assert worldbody is not None

root.set(
    "model",
    f"F1_{TRACK.capitalize()}_Native_Marked"
)

# ============================================
# Create marking materials
# ============================================

ET.SubElement(
    asset,
    "material",
    {
        "name": "road_marking_yellow",
        "rgba": "1.0 0.85 0.02 1",
        "specular": "0",
        "shininess": "0",
        "emission": "0.15"
    }
)

ET.SubElement(
    asset,
    "material",
    {
        "name": "road_marking_white",
        "rgba": "1 1 1 1",
        "specular": "0",
        "shininess": "0",
        "emission": "0.1"
    }
)

# ============================================
# Add visual-only road markings
# ============================================

def add_marking(name, path, material):

    mesh_name = f"{name}_mesh"

    ET.SubElement(
        asset,
        "mesh",
        {
            "name": mesh_name,
            "file": str(path),
            "inertia": "shell"
        }
    )

    ET.SubElement(
        worldbody,
        "geom",
        {
            "name": name,
            "type": "mesh",
            "mesh": mesh_name,
            "material": material,
            "group": "2",
            "contype": "0",
            "conaffinity": "0"
        }
    )


add_marking(
    "yellow_centerline",
    center_mesh,
    "road_marking_yellow"
)

add_marking(
    "white_left_boundary",
    left_mesh,
    "road_marking_white"
)

add_marking(
    "white_right_boundary",
    right_mesh,
    "road_marking_white"
)

# ============================================
# Save separate world
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

print()
print("NATIVE ROAD MARKINGS GENERATED")
print("=" * 60)

print("Track:", TRACK.upper())
print("Reference points:", len(center))
print("Yellow centreline: GENERATED")
print("White left boundary: GENERATED")
print("White right boundary: GENERATED")

print(f"Centreline width: {CENTER_WIDTH:.2f} m")
print(f"Boundary width: {EDGE_WIDTH:.2f} m")
print(f"Marking elevation: {MARKING_Z:.3f} m")

print("Additional geometries: 3")
print("Marking collisions: DISABLED")
print("Physical barriers: PRESERVED")
print("Ground collision: PRESERVED")
print("Original vehicle: PRESERVED")
print("MPC reference: UNCHANGED")

print()
print("Generated:", OUTPUT)
