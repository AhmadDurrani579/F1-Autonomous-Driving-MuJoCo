
import math
import argparse
import xml.etree.ElementTree as ET

from pathlib import Path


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
    "models/formula1_yas_marina_physics.xml"
)

ROAD_THICKNESS = 0.30

COLLISION_GROUP = "4"

ROAD_FRICTION = "1.2 0.005 0.0001"


# ============================================
# Command-line arguments
# ============================================

parser = argparse.ArgumentParser()

parser.add_argument(
    "--limit",
    type=int,
    default=0,
    help="Limit triangles for initial validation"
)

args = parser.parse_args()


# ============================================
# Read original road OBJ
# ============================================

vertices = []
triangles = []

with ROAD_OBJ.open() as file:

    for line in file:

        parts = line.strip().split()

        if not parts:
            continue

        if parts[0] == "v":

            vertex = tuple(
                float(v) for v in parts[1:4]
            )

            if not all(
                math.isfinite(v) for v in vertex
            ):
                raise ValueError(
                    "Invalid road vertex"
                )

            vertices.append(vertex)

        elif parts[0] == "f":

            if len(parts) != 4:
                raise ValueError(
                    "Expected triangular faces"
                )

            indices = [
                int(value.split("/")[0])
                for value in parts[1:]
            ]

            if any(index <= 0 for index in indices):
                raise ValueError(
                    "Expected positive OBJ indices"
                )

            triangles.append(
                tuple(index - 1 for index in indices)
            )


if not vertices or not triangles:
    raise RuntimeError("Road mesh is empty")

print("YAS MARINA PHYSICAL ROAD GENERATOR")
print("=" * 60)

print("Road vertices:", len(vertices))
print("Road triangles:", len(triangles))


# ============================================
# Load vehicle XML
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
    raise RuntimeError(
        "Invalid vehicle XML"
    )


# ============================================
# Remove temporary flat plane
# ============================================

temporary_plane = worldbody.find(
    "./geom[@name='temporary_road_support']"
)

if temporary_plane is None:
    raise RuntimeError(
        "Temporary support plane not found"
    )

worldbody.remove(temporary_plane)

print("Temporary flat plane: REMOVED")


# ============================================
# Triangle prism face topology
# ============================================

# Top vertices:    0, 1, 2
# Bottom vertices: 3, 4, 5

PRISM_FACES = [
    (0, 1, 2),
    (3, 5, 4),

    (0, 3, 4),
    (0, 4, 1),

    (1, 4, 5),
    (1, 5, 2),

    (2, 5, 3),
    (2, 3, 0)
]


def serialize(values):

    return " ".join(
        f"{value:.9f}"
        for value in values
    )


# ============================================
# Generate convex road collision meshes
# ============================================

selected_triangles = (
    triangles[:args.limit]
    if args.limit > 0
    else triangles
)

created = 0

for index, triangle in enumerate(
    selected_triangles
):

    a, b, c = [
        vertices[i] for i in triangle
    ]

    # Ensure upward-facing top triangle.

    normal_z = (
        (b[0] - a[0]) * (c[1] - a[1])
        -
        (b[1] - a[1]) * (c[0] - a[0])
    )

    if abs(normal_z) < 1e-9:
        raise ValueError(
            f"Degenerate road triangle: {index}"
        )

    if normal_z < 0:
        b, c = c, b

    top = [a, b, c]

    bottom = [
        (x, y, z - ROAD_THICKNESS)
        for x, y, z in top
    ]

    prism = top + bottom

    # Use local coordinates to avoid large
    # world coordinates inside mesh vertices.

    origin = tuple(
        sum(v[axis] for v in prism) / 6.0
        for axis in range(3)
    )

    local_vertices = [
        tuple(
            vertex[axis] - origin[axis]
            for axis in range(3)
        )
        for vertex in prism
    ]

    vertex_data = serialize(
        value
        for vertex in local_vertices
        for value in vertex
    )

    face_data = " ".join(
        str(value)
        for face in PRISM_FACES
        for value in face
    )

    mesh_name = (
        f"yas_road_mesh_{index:05d}"
    )

    geom_name = (
        f"yas_road_collision_{index:05d}"
    )

    # Define convex mesh directly in MJCF.

    ET.SubElement(
        asset,
        "mesh",
        {
            "name": mesh_name,
            "vertex": vertex_data,
            "face": face_data
        }
    )

    # Static physical road geometry.

    ET.SubElement(
        worldbody,
        "geom",
        {
            "name": geom_name,
            "type": "mesh",
            "mesh": mesh_name,
            "pos": serialize(origin),
            "group": COLLISION_GROUP,
            "rgba": "0.15 0.75 0.30 1",
            "contype": "1",
            "conaffinity": "1",
            "condim": "3",
            "friction": ROAD_FRICTION,
            "solref": "0.02 1",
            "solimp": "0.9 0.95 0.001"
        }
    )

    created += 1


# ============================================
# Save generated model
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT_XML,
    encoding="utf-8",
    xml_declaration=True
)


# ============================================
# Validation report
# ============================================

min_z = min(v[2] for v in vertices)
max_z = max(v[2] for v in vertices)

print()
print("PHYSICAL ROAD GENERATION COMPLETE")
print("=" * 60)

print("Collision meshes:", created)
print("Collision geoms:", created)
print("Prism vertices:", created * 6)
print("Prism faces:", created * 8)

print(
    f"Road thickness: {ROAD_THICKNESS:.3f} m"
)

print(
    f"Minimum road elevation: {min_z:.6f} m"
)

print(
    f"Maximum road elevation: {max_z:.6f} m"
)

print(
    f"Elevation variation: "
    f"{max_z - min_z:.6f} m"
)

print("Collision group:", COLLISION_GROUP)
print("Road friction:", ROAD_FRICTION)

print()
print("Original vehicle XML: PRESERVED")
print("Original road mesh: PRESERVED")
print("Original GLB world: PRESERVED")
print("MPC configuration: UNCHANGED")

print()
print("Generated:", OUTPUT_XML)
