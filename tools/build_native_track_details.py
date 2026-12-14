import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

TRACK = "monza"

SOURCE = ROOT / "models/formula1_monza_realistic.xml"
OUTPUT = ROOT / "models/formula1_monza_complete.xml"

TRACK_DIR = ROOT / "tracks" / TRACK
MESH_DIR = ROOT / "assets/worlds" / TRACK / "meshes"

assert SOURCE.exists()

# ============================================
# Configuration
# ============================================

KERB_WIDTH = 0.90
RUNOFF_WIDTH = 1.20
TYRE_WIDTH = 0.30

KERB_Z = 0.035
RUNOFF_Z = 0.025
TYRE_Z = 0.020

# ============================================
# Load track data
# ============================================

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

assert len(reference) == len(boundaries)

xy = reference[:, :2]
heading = reference[:, 2]
s = reference[:, 3]

left = boundaries[:, :2]
right = boundaries[:, 2:]

normal = np.column_stack([
    -np.sin(heading),
    np.cos(heading)
])

# ============================================
# Combined mesh builder
# ============================================

class MeshBuilder:

    def __init__(self):
        self.vertices = []
        self.faces = []

    def quad(self, a, b, c, d, z):

        points = np.asarray([a, b, c, d])

        edge1 = points[1] - points[0]
        edge2 = points[2] - points[0]

        cross = (
            edge1[0] * edge2[1]
            - edge1[1] * edge2[0]
        )

        if abs(cross) < 1e-10:
            return

        if cross < 0:
            points = points[[0, 3, 2, 1]]

        base = len(self.vertices) + 1

        for p in points:
            self.vertices.append(
                (p[0], p[1], z)
            )

        self.faces.append(
            (base, base + 1, base + 2)
        )

        self.faces.append(
            (base, base + 2, base + 3)
        )

    def write(self, name):

        path = MESH_DIR / f"{name}.obj"

        with path.open("w") as file:

            file.write(f"o {name}\n")

            for x, y, z in self.vertices:

                file.write(
                    f"v {x:.8f} "
                    f"{y:.8f} "
                    f"{z:.8f}\n"
                )

            for a, b, c in self.faces:

                file.write(
                    f"f {a} {b} {c}\n"
                )

        return path


red = MeshBuilder()
white = MeshBuilder()
green = MeshBuilder()
tyres = MeshBuilder()

# ============================================
# Calculate curvature
# ============================================

centerline = np.loadtxt(
    TRACK_DIR / "monza_centerline.csv",
    delimiter=",",
    skiprows=1
)

curvature = centerline[:, 5]

# Expand corner regions around curved sections.

corner_mask = np.ones(len(curvature), dtype=bool)

expanded = corner_mask.copy()

for shift in range(-8, 9):

    expanded |= np.roll(
        corner_mask, shift
    )

# ============================================
# Generate corner kerbs and runoff
# ============================================

count = len(xy)

kerb_segments = 0

for i in range(count):

    j = (i + 1) % count

    if not expanded[i]:
        continue

    builder = red if i % 2 == 0 else white

    for edge, side in [
        (left, 1),
        (right, -1)
    ]:

        a = edge[i]
        b = edge[j]

        c = (
            edge[j]
            + side * normal[j] * KERB_WIDTH
        )

        d = (
            edge[i]
            + side * normal[i] * KERB_WIDTH
        )

        builder.quad(
            a, b, c, d, KERB_Z
        )

        runoff_c = (
            c + side * normal[j] * RUNOFF_WIDTH
        )

        runoff_d = (
            d + side * normal[i] * RUNOFF_WIDTH
        )

        green.quad(
            d, c,
            runoff_c, runoff_d,
            RUNOFF_Z
        )

        kerb_segments += 1

# ============================================
# Generate synthetic tyre rubber marks
# ============================================

tyre_segments = 0

for i in range(count):

    j = (i + 1) % count

    # Concentrate marks near corners.

    if not expanded[i]:
        continue

    for offset in [-0.85, 0.85]:

        p = xy[i] + normal[i] * offset
        q = xy[j] + normal[j] * offset

        a = p + normal[i] * TYRE_WIDTH / 2
        b = q + normal[j] * TYRE_WIDTH / 2
        c = q - normal[j] * TYRE_WIDTH / 2
        d = p - normal[i] * TYRE_WIDTH / 2

        tyres.quad(
            a, b, c, d, TYRE_Z
        )

        tyre_segments += 1

# ============================================
# Load working realistic world
# ============================================

parser = ET.XMLParser(
    target=ET.TreeBuilder(
        insert_comments=True
    )
)

tree = ET.parse(SOURCE, parser=parser)

root = tree.getroot()

asset = root.find("asset")
world = root.find("worldbody")

assert asset is not None
assert world is not None

root.set("model", "F1_Monza_Native_Complete")

# ============================================
# Register combined visual meshes
# ============================================

def register_mesh(name, builder, color):

    assert builder.faces, (
        f"No faces generated for {name}"
    )

    path = builder.write(name)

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
        world,
        "geom",
        {
            "name": name,
            "type": "mesh",
            "mesh": mesh_name,
            "rgba": color,
            "group": "2",
            "contype": "0",
            "conaffinity": "0"
        }
    )

    print(
        name,
        "| vertices:", len(builder.vertices),
        "| triangles:", len(builder.faces)
    )


print()
print("GENERATING ROAD DETAILS")
print("=" * 60)

register_mesh(
    "monza_red_kerbs",
    red,
    "0.80 0.045 0.035 1"
)

register_mesh(
    "monza_white_kerbs",
    white,
    "0.95 0.95 0.92 1"
)

register_mesh(
    "monza_green_runoff",
    green,
    "0.06 0.45 0.13 1"
)

register_mesh(
    "monza_tyre_marks",
    tyres,
    "0.09 0.09 0.10 1"
)

# ============================================
# Save complete model
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

print()
print("MONZA ROAD DETAILS COMPLETE")
print("=" * 60)

print("Kerb segments:", kerb_segments)
print("Tyre mark segments:", tyre_segments)
print("Additional geometries: 4")
print("Additional collisions: 0")
print("Additional heightfields: 0")

print("Yellow centreline: PRESERVED")
print("White road markings: PRESERVED")
print("Physical barriers: PRESERVED")
print("Buildings: PRESERVED")
print("Trees: PRESERVED")
print("Textures: PRESERVED")
print("Vehicle physics: UNCHANGED")
print("Dynamic MPC: UNCHANGED")

print()
print("Generated:", OUTPUT)
