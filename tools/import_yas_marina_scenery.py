
import json
import base64
import math
import os
import time
import xml.etree.ElementTree as ET

from pathlib import Path


# ============================================
# Configuration
# ============================================

ROOT = Path.home() / "projects/F1-MuJoCo"

SOURCE = (
    Path.home()
    / "Downloads/yas_marina_scenery.json"
)

WORLD = ROOT / "assets/worlds/yas_marina"

MESH_DIR = WORLD / "meshes/scenery"

TEXTURE_DIR = WORLD / "textures/scenery"

PREVIEW_XML = ROOT / "models/yas_marina_preview.xml"

OUTPUT_XML = ROOT / "models/yas_marina_world.xml"


# ============================================
# Load exported scenery
# ============================================

start_time = time.perf_counter()

print("YAS MARINA SCENERY IMPORT")
print("=" * 60)

if not SOURCE.exists():
    raise FileNotFoundError(SOURCE)

if not PREVIEW_XML.exists():
    raise FileNotFoundError(PREVIEW_XML)

print("Loading scenery JSON...")

with SOURCE.open() as f:
    data = json.load(f)

if data.get("version") != 1:
    raise ValueError("Unsupported export version")

if data.get("circuit") != "yas-marina":
    raise ValueError("Unexpected circuit")

if data.get("coordinates") != "MuJoCo Z-up":
    raise ValueError("Unexpected coordinate system")

print("Meshes:", len(data["meshes"]))
print("Materials:", len(data["materials"]))
print("Textures:", len(data["textures"]))

MESH_DIR.mkdir(parents=True, exist_ok=True)
TEXTURE_DIR.mkdir(parents=True, exist_ok=True)


# ============================================
# Load working preview XML
# ============================================

parser = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)

tree = ET.parse(
    PREVIEW_XML,
    parser=parser
)

root = tree.getroot()

root.set(
    "model",
    "Yas_Marina_World"
)

asset = root.find("asset")
worldbody = root.find("worldbody")

if asset is None or worldbody is None:
    raise RuntimeError(
        "Missing asset or worldbody section"
    )


def relative_path(path):
    return Path(
        os.path.relpath(
            path,
            OUTPUT_XML.parent
        )
    ).as_posix()


# ============================================
# Extract PNG textures
# ============================================

print("\nExtracting textures...")

texture_names = {}

for texture in data["textures"]:

    texture_id = texture["id"]

    name = f"ym_{texture_id}"

    encoded = texture["data"]

    prefix = "data:image/png;base64,"

    if not encoded.startswith(prefix):
        raise ValueError(
            f"Unsupported texture: {texture_id}"
        )

    raw = base64.b64decode(
        encoded[len(prefix):],
        validate=True
    )

    if not raw.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError(
            f"Invalid PNG: {texture_id}"
        )

    path = TEXTURE_DIR / f"{texture_id}.png"

    path.write_bytes(raw)

    texture_names[texture_id] = name

    ET.SubElement(
        asset,
        "texture",
        {
            "name": name,
            "type": "2d",
            "file": relative_path(path)
        }
    )

print("Textures extracted:", len(texture_names))


# ============================================
# Generate material definitions
# ============================================

print("\nGenerating materials...")

material_names = {}

for material in data["materials"]:

    material_id = material["id"]

    name = f"ym_{material_id}"

    rgba = material["rgba"]

    attributes = {
        "name": name,
        "rgba": " ".join(
            f"{v:.6f}" for v in rgba
        ),
        "specular": "0.05",
        "shininess": "0.1"
    }

    texture_id = material.get("texture")

    if texture_id in texture_names:

        attributes["texture"] = (
            texture_names[texture_id]
        )

        attributes["texrepeat"] = "1 1"
        attributes["texuniform"] = "false"

    ET.SubElement(
        asset,
        "material",
        attributes
    )

    material_names[material_id] = name

print("Materials generated:", len(material_names))


# ============================================
# Export an indexed OBJ mesh
# ============================================

def write_mesh(path, mesh):

    vertices = mesh["vertices"]
    uv = mesh["uv"]
    faces = mesh["faces"]

    if len(vertices) != len(uv):
        raise ValueError(
            "Vertex/UV count mismatch"
        )

    # Deduplicate identical position/UV pairs.
    # Preserve UV seams.

    vertex_lookup = {}
    unique_vertices = []
    unique_uv = []
    remap = []

    for position, texcoord in zip(vertices, uv):

        key = (
            position[0],
            position[1],
            position[2],
            texcoord[0],
            texcoord[1]
        )

        if not all(math.isfinite(v) for v in key):
            raise ValueError("Non-finite vertex")

        index = vertex_lookup.get(key)

        if index is None:

            index = len(unique_vertices) + 1

            vertex_lookup[key] = index

            unique_vertices.append(position)
            unique_uv.append(texcoord)

        remap.append(index)

    valid_faces = []

    for face in faces:

        if len(face) != 3:
            raise ValueError(
                "Expected triangular face"
            )

        if any(
            i < 1 or i > len(remap)
            for i in face
        ):
            raise ValueError(
                "Invalid face index"
            )

        a, b, c = [
            remap[i - 1] for i in face
        ]

        if len({a, b, c}) != 3:
            continue

        valid_faces.append((a, b, c))

    # MuJoCo requires at least four
    # mesh vertices.

    if len({
        tuple(v) for v in unique_vertices
    }) < 4 or not valid_faces:

        return None

    with path.open("w") as f:

        f.write("# Yas Marina scenery\n")
        f.write(f"o {mesh['id']}\n")

        for x, y, z in unique_vertices:

            f.write(
                f"v {x:.6f} "
                f"{y:.6f} {z:.6f}\n"
            )

        for u, v in unique_uv:

            f.write(
                f"vt {u:.6f} {v:.6f}\n"
            )

        for a, b, c in valid_faces:

            f.write(
                f"f {a}/{a} "
                f"{b}/{b} {c}/{c}\n"
            )

    return {
        "input_vertices": len(vertices),
        "output_vertices": len(unique_vertices),
        "triangles": len(valid_faces)
    }



# ============================================
# Convert scenery batches
# ============================================

print("\nConverting scenery meshes...")

total_meshes = 0
total_faces = 0

input_vertices = 0
output_vertices = 0

skipped_meshes = []

mesh_count = len(data["meshes"])

for i, mesh in enumerate(data["meshes"]):

    mesh_id = mesh["id"]

    name = f"ym_{mesh_id}"

    path = MESH_DIR / f"{mesh_id}.obj"

    stats = write_mesh(
        path,
        mesh
    )

    if stats is None:

        skipped_meshes.append(mesh_id)

        continue

    # Register actual 3D mesh with shell inertia.

    ET.SubElement(
        asset,
        "mesh",
        {
            "name": name,
            "file": relative_path(path),
            "inertia": "shell"
        }
    )

    material = material_names[
        mesh["material"]
    ]

    # Visual-only geometry.
    # Collision proxies will be added separately.

    ET.SubElement(
        worldbody,
        "geom",
        {
            "name": name,
            "type": "mesh",
            "mesh": name,
            "material": material,
            "contype": "0",
            "conaffinity": "0",
            "group": "3"
        }
    )

    total_meshes += 1
    total_faces += stats["triangles"]

    input_vertices += stats["input_vertices"]
    output_vertices += stats["output_vertices"]

    if (i + 1) % 100 == 0:

        print(
            f"Processed "
            f"{i + 1}/{mesh_count}"
        )

# ============================================
# Save independent MuJoCo world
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

elapsed = (
    time.perf_counter() - start_time
)

reduction = (
    100.0 *
    (1.0 - output_vertices / input_vertices)
    if input_vertices else 0.0
)

mesh_size = sum(
    p.stat().st_size
    for p in MESH_DIR.glob("*.obj")
)

texture_size = sum(
    p.stat().st_size
    for p in TEXTURE_DIR.glob("*.png")
)

print("\n" + "=" * 60)
print("YAS MARINA WORLD IMPORT COMPLETE")
print("=" * 60)

print("Meshes generated:", total_meshes)
print("Triangles generated:", total_faces)
print("Skipped meshes:", len(skipped_meshes))

print("Input vertices:", input_vertices)
print("Output vertices:", output_vertices)

print(
    f"Vertex reduction: {reduction:.2f}%"
)

print(
    f"Mesh size: "
    f"{mesh_size / 1024**2:.2f} MB"
)

print(
    f"Texture size: "
    f"{texture_size / 1024**2:.2f} MB"
)

print(
    f"Processing time: {elapsed:.2f} seconds"
)

print("Generated XML:", OUTPUT_XML)

print("Original preview: PRESERVED")
print("Original road: PRESERVED")
print("Centreline CSV: PRESERVED")

if skipped_meshes:

    print(
        "Skipped mesh IDs:",
        ", ".join(skipped_meshes)
    )
