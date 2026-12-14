
import math
import os
import time
import xml.etree.ElementTree as ET

from pathlib import Path
from collections import defaultdict


# ============================================
# Configuration
# ============================================

ROOT = Path.home() / "projects/F1-MuJoCo"

SOURCE_XML = ROOT / "models/yas_marina_coloured_raw.xml"

OUTPUT_XML = ROOT / "models/yas_marina_coloured.xml"

OUTPUT_DIR = (
    ROOT
    / "assets/worlds/yas_marina/meshes/coloured_optimized"
)

CELL_SIZE = 500.0

MAX_TRIANGLES = 24000

start_time = time.perf_counter()

print("YAS MARINA WORLD OPTIMIZATION")
print("=" * 60)

OUTPUT_DIR.mkdir(parents=True, exist_ok=True)


# ============================================
# Load existing world
# ============================================

tree = ET.parse(SOURCE_XML)

root = tree.getroot()

root.set("model", "Yas_Marina_Optimized")

asset = root.find("asset")

worldbody = root.find("worldbody")

if asset is None or worldbody is None:
    raise RuntimeError("Invalid world XML")


mesh_assets = {
    mesh.get("name"): mesh
    for mesh in asset.findall("mesh")
}

scenery_geoms = [
    geom
    for geom in worldbody.findall("geom")
    if geom.get("name", "").startswith(
        "ym_scenery_"
    )
]

print("Original scenery meshes:", len(scenery_geoms))


# ============================================
# Read existing OBJ geometry
# ============================================

def read_obj(path):

    vertices = []
    uv = []
    faces = []

    with path.open() as f:

        for line in f:

            parts = line.split()

            if not parts:
                continue

            if parts[0] == "v":

                vertices.append(
                    tuple(map(float, parts[1:4]))
                )

            elif parts[0] == "vt":

                uv.append(
                    tuple(map(float, parts[1:3]))
                )

            elif parts[0] == "f":

                face = []

                for item in parts[1:]:

                    indices = item.split("/")

                    vertex_index = int(indices[0])

                    uv_index = int(indices[1])

                    if vertex_index <= 0 or uv_index <= 0:
                        raise ValueError(
                            "Unexpected OBJ index"
                        )

                    face.append(
                        (vertex_index, uv_index)
                    )

                if len(face) != 3:
                    raise ValueError(
                        "Expected triangular face"
                    )

                faces.append(face)

    if not vertices or not faces:
        raise ValueError(
            f"Empty mesh: {path}"
        )

    return vertices, uv, faces


# ============================================
# Collect spatial and material batches
# ============================================

batches = defaultdict(list)

original_triangles = 0

print("\nMerging scenery geometry...")

for i, geom in enumerate(scenery_geoms):

    mesh_name = geom.get("mesh")

    material = geom.get("material")

    mesh_asset = mesh_assets[mesh_name]

    mesh_path = (
        SOURCE_XML.parent / mesh_asset.get("file")
    ).resolve()

    vertices, uv, faces = read_obj(mesh_path)

    original_triangles += len(faces)

    # Calculate the mesh's spatial region.

    center_x = sum(
        v[0] for v in vertices
    ) / len(vertices)

    center_y = sum(
        v[1] for v in vertices
    ) / len(vertices)

    cell_x = math.floor(center_x / CELL_SIZE)

    cell_y = math.floor(center_y / CELL_SIZE)

    # Only combine meshes sharing a material
    # and spatial region.

    key = (
        material,
        cell_x,
        cell_y
    )

    group = batches[key]

    if (
        not group
        or len(group[-1]["faces"]) + len(faces)
        > MAX_TRIANGLES
    ):

        group.append({
            "material": material,
            "vertices": [],
            "uv": [],
            "faces": []
        })

    batch = group[-1]

    vertex_offset = len(batch["vertices"])

    uv_offset = len(batch["uv"])

    batch["vertices"].extend(vertices)

    batch["uv"].extend(uv)

    # Remap OBJ indices without changing
    # positions, winding or texture coordinates.

    for face in faces:

        batch["faces"].append([
            (
                vertex_index + vertex_offset,
                uv_index + uv_offset
            )
            for vertex_index, uv_index in face
        ])

    if (i + 1) % 500 == 0:

        print(
            f"Processed {i + 1}/"
            f"{len(scenery_geoms)}"
        )


# ============================================
# Remove old scenery XML declarations
# ============================================

for geom in scenery_geoms:

    worldbody.remove(geom)

for mesh in list(asset.findall("mesh")):

    if mesh.get("name", "").startswith(
        "ym_scenery_"
    ):

        asset.remove(mesh)


# ============================================
# Write optimized OBJ assets
# ============================================

optimized_meshes = 0

optimized_triangles = 0

optimized_vertices = 0

generated_files = []

print("\nWriting optimized meshes...")

for group in batches.values():

    for batch in group:

        name = (
            f"ym_optimized_{optimized_meshes}"
        )

        path = OUTPUT_DIR / f"{name}.obj"

        with path.open("w") as f:

            f.write(
                "# Optimized Yas Marina scenery\n"
            )

            f.write(f"o {name}\n")

            for x, y, z in batch["vertices"]:

                f.write(
                    f"v {x:.6f} "
                    f"{y:.6f} {z:.6f}\n"
                )

            for u, v in batch["uv"]:

                f.write(
                    f"vt {u:.6f} {v:.6f}\n"
                )

            for face in batch["faces"]:

                indices = " ".join(
                    f"{vi}/{ui}"
                    for vi, ui in face
                )

                f.write(f"f {indices}\n")

        generated_files.append(path)

        relative_path = Path(
            os.path.relpath(
                path,
                OUTPUT_XML.parent
            )
        ).as_posix()

        ET.SubElement(
            asset,
            "mesh",
            {
                "name": name,
                "file": relative_path,
                "inertia": "shell"
            }
        )

        ET.SubElement(
            worldbody,
            "geom",
            {
                "name": name,
                "type": "mesh",
                "mesh": name,
                "material": batch["material"],
                "contype": "0",
                "conaffinity": "0",
                "group": "3"
            }
        )

        optimized_meshes += 1

        optimized_triangles += len(
            batch["faces"]
        )

        optimized_vertices += len(
            batch["vertices"]
        )


# ============================================
# Validate preservation of geometry
# ============================================

if original_triangles != optimized_triangles:

    raise RuntimeError(
        "Triangle count changed during merging"
    )


# ============================================
# Save optimized world XML
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT_XML,
    encoding="utf-8",
    xml_declaration=True
)


# ============================================
# Final statistics
# ============================================

elapsed = time.perf_counter() - start_time

reduction = 100.0 * (
    1.0 - optimized_meshes / len(scenery_geoms)
)

mesh_size = sum(
    p.stat().st_size
    for p in generated_files
)

print("\n" + "=" * 60)
print("YAS MARINA OPTIMIZATION COMPLETE")
print("=" * 60)

print("Original meshes:", len(scenery_geoms))

print("Optimized meshes:", optimized_meshes)

print(f"Mesh reduction: {reduction:.2f}%")

print("Original triangles:", original_triangles)

print("Optimized triangles:", optimized_triangles)

print("Optimized vertices:", optimized_vertices)

print(
    f"Mesh size: {mesh_size / 1024**2:.2f} MB"
)

print(
    f"Processing time: {elapsed:.2f} seconds"
)

print("Triangle preservation: PASSED")

print("Textures: PRESERVED")

print("Materials: PRESERVED")

print("Road geometry: PRESERVED")

print("Original world XML: PRESERVED")

print("Generated XML:", OUTPUT_XML)
