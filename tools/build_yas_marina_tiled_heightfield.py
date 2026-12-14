
import math
import xml.etree.ElementTree as ET

from pathlib import Path
from collections import defaultdict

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
    "models/formula1_yas_marina_heightfield_full.xml"
)

TILE_SIZE = 50.0
RESOLUTION = 0.20

BASE_THICKNESS = 0.30

ROAD_GROUP = "4"
ROAD_FRICTION = "1.2 0.005 0.0001"

CELLS = int(round(TILE_SIZE / RESOLUTION))
SAMPLES = CELLS + 1


# ============================================
# Load road OBJ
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
                    "Expected triangular faces"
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
    raise ValueError("Invalid vertices")

if faces.min() < 0 or faces.max() >= len(vertices):
    raise ValueError("Invalid face indices")

triangles = vertices[faces]

print("YAS MARINA FULL HEIGHTFIELD")
print("=" * 60)

print("Road vertices:", len(vertices))
print("Road triangles:", len(faces))


# ============================================
# Shared global elevation configuration
# ============================================

road_min = float(vertices[:, 2].min())
road_max = float(vertices[:, 2].max())

outside_elevation = road_min - 0.50

print(f"Road minimum Z: {road_min:.6f}")
print(f"Road maximum Z: {road_max:.6f}")


# ============================================
# Spatially index road triangles
# ============================================

tile_faces = defaultdict(list)

for index, triangle in enumerate(triangles):

    xmin = float(triangle[:, 0].min())
    xmax = float(triangle[:, 0].max())

    ymin = float(triangle[:, 1].min())
    ymax = float(triangle[:, 1].max())

    tx0 = math.floor((xmin - 1e-8) / TILE_SIZE)
    tx1 = math.floor((xmax + 1e-8) / TILE_SIZE)

    ty0 = math.floor((ymin - 1e-8) / TILE_SIZE)
    ty1 = math.floor((ymax + 1e-8) / TILE_SIZE)

    for tx in range(tx0, tx1 + 1):

        for ty in range(ty0, ty1 + 1):

            tile_faces[(tx, ty)].append(index)

print("Candidate tiles:", len(tile_faces))


# ============================================
# Rasterize one tile
# ============================================

def rasterize_tile(tx, ty, indices):

    # Integer-based global grid indices ensure
    # identical coordinates on shared boundaries.

    x_grid = (
        tx * CELLS + np.arange(SAMPLES)
    ) * RESOLUTION

    y_grid = (
        ty * CELLS + np.arange(SAMPLES)
    ) * RESOLUTION

    xmin = x_grid[0]
    ymin = y_grid[0]

    height = np.full(
        (SAMPLES, SAMPLES),
        np.nan,
        dtype=np.float64
    )

    for index in indices:

        a, b, c = triangles[index]

        min_x = min(a[0], b[0], c[0])
        max_x = max(a[0], b[0], c[0])

        min_y = min(a[1], b[1], c[1])
        max_y = max(a[1], b[1], c[1])

        ix0 = max(
            0,
            math.floor(
                (min_x - xmin) / RESOLUTION
            )
        )

        ix1 = min(
            CELLS,
            math.ceil(
                (max_x - xmin) / RESOLUTION
            )
        )

        iy0 = max(
            0,
            math.floor(
                (min_y - ymin) / RESOLUTION
            )
        )

        iy1 = min(
            CELLS,
            math.ceil(
                (max_y - ymin) / RESOLUTION
            )
        )

        if ix0 > ix1 or iy0 > iy1:
            continue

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

    return height


# ============================================
# Generate occupied tiles
# ============================================

tiles = {}

for key, indices in sorted(tile_faces.items()):

    tx, ty = key

    height = rasterize_tile(
        tx,
        ty,
        indices
    )

    valid = np.isfinite(height)

    if not np.any(valid):
        continue

    height[~valid] = outside_elevation

    tiles[key] = height

print("Occupied tiles:", len(tiles))


# ============================================
# Validate shared tile boundaries
# ============================================

max_boundary_error = 0.0
boundary_count = 0

for (tx, ty), height in tiles.items():

    right = tiles.get((tx + 1, ty))

    if right is not None:

        error = float(np.max(np.abs(
            height[:, -1] - right[:, 0]
        )))

        max_boundary_error = max(
            max_boundary_error, error
        )

        boundary_count += 1

    above = tiles.get((tx, ty + 1))

    if above is not None:

        error = float(np.max(np.abs(
            height[-1, :] - above[0, :]
        )))

        max_boundary_error = max(
            max_boundary_error, error
        )

        boundary_count += 1

print("Shared boundaries:", boundary_count)

print(
    f"Maximum boundary error: "
    f"{max_boundary_error:.9f} m"
)

if max_boundary_error > 1e-5:

    raise RuntimeError(
        "Heightfield boundary mismatch detected"
    )


# ============================================
# Load original vehicle model
# ============================================

parser = ET.XMLParser(
    target=ET.TreeBuilder(
        insert_comments=True
    )
)

tree = ET.parse(
    SOURCE_XML,
    parser=parser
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
        "Temporary plane not found"
    )

worldbody.remove(temporary_plane)


# ============================================
# Create MJCF heightfield assets
# ============================================

for index, ((tx, ty), height) in enumerate(
    sorted(tiles.items())
):

    # MuJoCo normalizes each heightfield
    # independently. Preserve its actual
    # physical elevation using local min/max.

    zmin = float(height.min())
    zmax = float(height.max())

    elevation_range = zmax - zmin

    if elevation_range > 1e-10:

        normalized = (
            (height - zmin) /
            elevation_range
        )

    else:

        normalized = np.zeros_like(height)

        elevation_range = 0.01

    # MJCF elevation rows are reversed
    # relative to the world Y grid.

    elevation = " ".join(
        f"{value:.9f}"
        for value in normalized[::-1, :].ravel()
    )

    asset_name = (
        f"yas_hfield_{index:04d}"
    )

    geom_name = (
        f"yas_road_collision_hfield_{index:04d}"
    )

    half_size = TILE_SIZE / 2.0

    center_x = (
        tx * TILE_SIZE + half_size
    )

    center_y = (
        ty * TILE_SIZE + half_size
    )

    ET.SubElement(
        asset,
        "hfield",
        {
            "name": asset_name,

            "nrow": str(SAMPLES),
            "ncol": str(SAMPLES),

            "size": (
                f"{half_size:.9f} "
                f"{half_size:.9f} "
                f"{elevation_range:.9f} "
                f"{BASE_THICKNESS:.9f}"
            ),

            "elevation": elevation
        }
    )

    ET.SubElement(
        worldbody,
        "geom",
        {
            "name": geom_name,

            "type": "hfield",

            "hfield": asset_name,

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
# Save full circuit model
# ============================================

root.set(
    "model",
    "F1_Yas_Marina_Heightfield_Full"
)

ET.indent(tree, space="    ")

tree.write(
    OUTPUT_XML,
    encoding="utf-8",
    xml_declaration=True
)


# ============================================
# Final report
# ============================================

tile_count = len(tiles)

total_samples = (
    tile_count * SAMPLES * SAMPLES
)

reduction = (
    1.0 - tile_count / len(faces)
) * 100.0

print()
print("FULL HEIGHTFIELD GENERATION COMPLETE")
print("=" * 60)

print("Original collision geoms:", len(faces))
print("Heightfield assets:", tile_count)
print("Heightfield geoms:", tile_count)

print(
    f"Collision geom reduction: "
    f"{reduction:.2f}%"
)

print(f"Tile size: {TILE_SIZE:.2f} m")

print(
    f"Grid resolution: "
    f"{RESOLUTION:.2f} m"
)

print(
    f"Samples per tile: "
    f"{SAMPLES} x {SAMPLES}"
)

print(f"Total samples: {total_samples:,}")

print(
    f"Elevation data memory: "
    f"{total_samples * 4 / 1024**2:.2f} MB"
)

print(
    f"Boundary error: "
    f"{max_boundary_error:.9f} m"
)

print(
    f"XML file size: "
    f"{OUTPUT_XML.stat().st_size / 1024**2:.2f} MB"
)

print()
print("Original GLB: PRESERVED")
print("Original vehicle: PRESERVED")
print("Convex prism model: PRESERVED")
print("Partial heightfield: PRESERVED")
print("MPC configuration: UNCHANGED")

print()
print("Generated:", OUTPUT_XML)
