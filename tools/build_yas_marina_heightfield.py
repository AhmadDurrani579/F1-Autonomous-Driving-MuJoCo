
import math
import xml.etree.ElementTree as ET

from pathlib import Path

import numpy as np


# ============================================
# Configuration
# ============================================

ROOT = Path.home() / "projects/F1-MuJoCo"

ROAD_OBJ = (
    ROOT /
    "assets/worlds/yas_marina/meshes/yas_marina_road.obj"
)

SOURCE_XML = (
    ROOT /
    "models/formula1_yas_marina.xml"
)

OUTPUT_XML = (
    ROOT /
    "models/formula1_yas_marina_heightfield.xml"
)

RESOLUTION = 0.20

DISTANCE_BEHIND = 20.0
DISTANCE_AHEAD = 150.0

PADDING = 2.0

BASE_THICKNESS = 0.30

ROAD_FRICTION = "1.2 0.005 0.0001"

ROAD_GROUP = "4"


# ============================================
# Load original OBJ
# ============================================

vertices = []
faces = []

with ROAD_OBJ.open() as file:

    for line in file:

        parts = line.strip().split()

        if not parts:
            continue

        if parts[0] == "v":

            vertices.append([
                float(parts[1]),
                float(parts[2]),
                float(parts[3])
            ])

        elif parts[0] == "f":

            if len(parts) != 4:
                raise ValueError(
                    "Expected triangular OBJ faces"
                )

            faces.append([
                int(value.split("/")[0]) - 1
                for value in parts[1:]
            ])

vertices = np.asarray(
    vertices,
    dtype=np.float64
)

faces = np.asarray(
    faces,
    dtype=np.int32
)

if not np.isfinite(vertices).all():
    raise ValueError("Invalid vertex coordinates")

if len(vertices) % 2 != 0:
    raise ValueError("Invalid road strip")

if faces.min() < 0 or faces.max() >= len(vertices):
    raise ValueError("Invalid face indices")


# ============================================
# Select road around starting position
# ============================================

# Original road has approximately 2 m
# longitudinal cross-section spacing.

SECTION_SPACING = 2.0

sections_behind = math.ceil(
    DISTANCE_BEHIND / SECTION_SPACING
)

sections_ahead = math.ceil(
    DISTANCE_AHEAD / SECTION_SPACING
)

faces_behind = sections_behind * 2
faces_ahead = sections_ahead * 2

selected_faces = np.concatenate([
    faces[-faces_behind:],
    faces[:faces_ahead]
])

selected_vertices = vertices[
    np.unique(selected_faces)
]

print("YAS MARINA HEIGHTFIELD GENERATOR")
print("=" * 60)

print("Original vertices:", len(vertices))
print("Original triangles:", len(faces))
print("Selected triangles:", len(selected_faces))


# ============================================
# Determine local rectangular grid
# ============================================

xmin = (
    math.floor(
        selected_vertices[:, 0].min()
        / RESOLUTION
    ) * RESOLUTION - PADDING
)

xmax = (
    math.ceil(
        selected_vertices[:, 0].max()
        / RESOLUTION
    ) * RESOLUTION + PADDING
)

ymin = (
    math.floor(
        selected_vertices[:, 1].min()
        / RESOLUTION
    ) * RESOLUTION - PADDING
)

ymax = (
    math.ceil(
        selected_vertices[:, 1].max()
        / RESOLUTION
    ) * RESOLUTION + PADDING
)

ncol = int(
    round((xmax - xmin) / RESOLUTION)
) + 1

nrow = int(
    round((ymax - ymin) / RESOLUTION)
) + 1

x_grid = np.linspace(
    xmin, xmax, ncol
)

y_grid = np.linspace(
    ymin, ymax, nrow
)

height = np.full(
    (nrow, ncol),
    np.nan,
    dtype=np.float64
)


# ============================================
# Rasterize original road triangles
# ============================================

for face in selected_faces:

    a, b, c = vertices[face]

    min_x = min(a[0], b[0], c[0])
    max_x = max(a[0], b[0], c[0])

    min_y = min(a[1], b[1], c[1])
    max_y = max(a[1], b[1], c[1])

    ix0 = max(
        0,
        int(math.floor(
            (min_x - xmin) / RESOLUTION
        ))
    )

    ix1 = min(
        ncol - 1,
        int(math.ceil(
            (max_x - xmin) / RESOLUTION
        ))
    )

    iy0 = max(
        0,
        int(math.floor(
            (min_y - ymin) / RESOLUTION
        ))
    )

    iy1 = min(
        nrow - 1,
        int(math.ceil(
            (max_y - ymin) / RESOLUTION
        ))
    )

    X, Y = np.meshgrid(
        x_grid[ix0:ix1 + 1],
        y_grid[iy0:iy1 + 1]
    )

    denominator = (
        (b[1] - c[1]) * (a[0] - c[0])
        +
        (c[0] - b[0]) * (a[1] - c[1])
    )

    if abs(denominator) < 1e-12:
        continue

    w0 = (
        (b[1] - c[1]) * (X - c[0])
        +
        (c[0] - b[0]) * (Y - c[1])
    ) / denominator

    w1 = (
        (c[1] - a[1]) * (X - c[0])
        +
        (a[0] - c[0]) * (Y - c[1])
    ) / denominator

    w2 = 1.0 - w0 - w1

    inside = (
        (w0 >= -1e-9)
        & (w1 >= -1e-9)
        & (w2 >= -1e-9)
    )

    Z = (
        w0 * a[2]
        + w1 * b[2]
        + w2 * c[2]
    )

    patch = height[
        iy0:iy1 + 1,
        ix0:ix1 + 1
    ]

    patch[inside] = np.fmax(
        patch[inside],
        Z[inside]
    )


# ============================================
# Validate rasterized surface
# ============================================

valid = np.isfinite(height)

if not np.any(valid):
    raise RuntimeError(
        "Heightfield contains no road samples"
    )

road_min = float(
    np.nanmin(height)
)

road_max = float(
    np.nanmax(height)
)

valid_count = int(
    np.count_nonzero(valid)
)


# ============================================
# Fill non-road grid cells
# ============================================

# A heightfield is rectangular and cannot
# contain holes. For this controlled test,
# cells outside the road are placed below
# the lowest road elevation.
#
# This is not a realistic runoff surface.

outside_elevation = road_min - 0.50

height[~valid] = outside_elevation

zmin = float(height.min())
zmax = float(height.max())

zrange = max(
    zmax - zmin,
    0.01
)


# ============================================
# Normalize elevation values
# ============================================

normalized = (
    (height - zmin) / zrange
)

normalized = np.clip(
    normalized,
    0.0,
    1.0
)

# MJCF elevation rows run from top to bottom.
# Our generated grid runs from ymin to ymax.

xml_elevation = normalized[::-1, :]

elevation_string = " ".join(
    f"{value:.8f}"
    for value in xml_elevation.ravel()
)


# ============================================
# Load existing vehicle XML
# ============================================

xml_parser = ET.XMLParser(
    target=ET.TreeBuilder(
        insert_comments=True
    )
)

tree = ET.parse(
    SOURCE_XML,
    parser=xml_parser
)

root = tree.getroot()

asset = root.find("asset")
worldbody = root.find("worldbody")

if asset is None or worldbody is None:
    raise RuntimeError("Invalid vehicle XML")

temporary_plane = worldbody.find(
    "./geom[@name='temporary_road_support']"
)

if temporary_plane is None:
    raise RuntimeError(
        "Temporary road plane not found"
    )

worldbody.remove(temporary_plane)


# ============================================
# Define heightfield asset
# ============================================

half_x = (xmax - xmin) / 2.0
half_y = (ymax - ymin) / 2.0

center_x = (xmin + xmax) / 2.0
center_y = (ymin + ymax) / 2.0

ET.SubElement(
    asset,
    "hfield",
    {
        "name": "yas_road_heightfield_00000",

        "nrow": str(nrow),
        "ncol": str(ncol),

        "size": (
            f"{half_x:.9f} "
            f"{half_y:.9f} "
            f"{zrange:.9f} "
            f"{BASE_THICKNESS:.9f}"
        ),

        "elevation": elevation_string
    }
)


# ============================================
# Define physical road geometry
# ============================================

# Preserve the existing road geometry prefix
# so our updated C++ contact mask recognizes it.

ET.SubElement(
    worldbody,
    "geom",
    {
        "name": "yas_road_collision_hfield_00000",

        "type": "hfield",

        "hfield": "yas_road_heightfield_00000",

        "pos": (
            f"{center_x:.9f} "
            f"{center_y:.9f} "
            f"{zmin:.9f}"
        ),

        "group": ROAD_GROUP,

        "rgba": "0.15 0.75 0.30 1",

        "contype": "1",
        "conaffinity": "1",

        "condim": "3",

        "friction": ROAD_FRICTION,

        "solref": "0.02 1",
        "solimp": "0.9 0.95 0.001"
    }
)


# ============================================
# Save independent heightfield model
# ============================================

root.set(
    "model",
    "F1_Yas_Marina_Heightfield"
)

ET.indent(
    tree,
    space="    "
)

tree.write(
    OUTPUT_XML,
    encoding="utf-8",
    xml_declaration=True
)


# ============================================
# Report
# ============================================

print()
print("HEIGHTFIELD GENERATION COMPLETE")
print("=" * 60)

print("Heightfield assets: 1")
print("Collision geoms: 1")

print(
    f"Grid resolution: "
    f"{RESOLUTION:.3f} m"
)

print(f"Grid rows: {nrow}")
print(f"Grid columns: {ncol}")
print(f"Total grid samples: {height.size:,}")
print(f"Road grid samples: {valid_count:,}")

print(
    f"Grid dimensions: "
    f"{xmax - xmin:.3f} x "
    f"{ymax - ymin:.3f} m"
)

print(
    f"Road minimum elevation: "
    f"{road_min:.6f} m"
)

print(
    f"Road maximum elevation: "
    f"{road_max:.6f} m"
)

print(
    f"Outside elevation: "
    f"{outside_elevation:.6f} m"
)

print(
    f"Heightfield data memory: "
    f"{height.size * 4 / 1024**2:.3f} MB"
)

print()
print("Temporary plane: REMOVED")
print("Original prism model: PRESERVED")
print("Original vehicle XML: PRESERVED")
print("Original GLB: PRESERVED")
print("MPC configuration: UNCHANGED")

print()
print("Generated:", OUTPUT_XML)
