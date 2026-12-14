import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]

SOURCE = ROOT / "models/formula1_monza_ultra.xml"
OUTPUT = ROOT / "models/formula1_monza_full_tree.xml"

TREE_DIR = (
    ROOT / "assets/worlds/monza/realistic/trees"
)

EXPORT_DIR = TREE_DIR / "tree_small_02_full_lod1"

TEXTURE_SOURCE = (
    TREE_DIR / "tree_small_02_4k/textures"
)

OBJ = EXPORT_DIR / "monza_tree.obj"

assert SOURCE.exists()
assert OBJ.exists()

RESOLUTION = 1024
TREE_HEIGHT = 8.0

MATERIALS = {
    "tree_small_02_trunk": "trunk",
    "tree_small_02_branches": "branches",
    "tree_small_02_leaves": "leaves"
}

# ============================================
# Prepare photographic textures
# ============================================

def prepare_rgb(filename, output_name):

    image = Image.open(
        TEXTURE_SOURCE / filename
    ).convert("RGB")

    image = image.resize(
        (RESOLUTION, RESOLUTION),
        Image.Resampling.LANCZOS
    )

    output = EXPORT_DIR / output_name

    image.save(output)

    return output


trunk_texture = prepare_rgb(
    "tree_small_02_diff_4k.jpg",
    "trunk_diff.png"
)

branch_texture = prepare_rgb(
    "tree_small_02_branch_diff_4k.png",
    "branch_diff.png"
)

leaves = Image.open(
    TEXTURE_SOURCE /
    "tree_small_02_leaves_diff_4k.png"
).convert("RGB")

alpha = Image.open(
    TEXTURE_SOURCE /
    "tree_small_02_leaves_alpha_4k.png"
).convert("L")

leaves = leaves.resize(
    (RESOLUTION, RESOLUTION),
    Image.Resampling.LANCZOS
)

alpha = alpha.resize(
    (RESOLUTION, RESOLUTION),
    Image.Resampling.LANCZOS
)

leaves.putalpha(alpha)

leaf_texture = EXPORT_DIR / "leaves_rgba.png"

leaves.save(leaf_texture)

print("PHOTOGRAPHIC TEXTURES: GENERATED")

# ============================================
# Read exported OBJ
# ============================================

vertices = []
texcoords = []
normals = []

faces = {
    name: [] for name in MATERIALS
}

current_material = None


def resolve_index(value, count):

    if not value:
        return None

    i = int(value)

    return i if i > 0 else count + i + 1


for line in OBJ.read_text().splitlines():

    parts = line.split()

    if not parts:
        continue

    kind = parts[0]

    if kind == "v":

        vertices.append(
            tuple(map(float, parts[1:4]))
        )

    elif kind == "vt":

        texcoords.append(
            tuple(map(float, parts[1:3]))
        )

    elif kind == "vn":

        normals.append(
            tuple(map(float, parts[1:4]))
        )

    elif kind == "usemtl":

        current_material = parts[1]

    elif kind == "f":

        if current_material not in faces:
            continue

        face = []

        for item in parts[1:]:

            v = item.split("/")
            v += [""] * (3 - len(v))

            face.append((
                resolve_index(v[0], len(vertices)),
                resolve_index(v[1], len(texcoords)),
                resolve_index(v[2], len(normals))
            ))

        faces[current_material].append(face)


vertices = np.asarray(vertices, dtype=float)

used = sorted({
    item[0] - 1
    for group in faces.values()
    for face in group
    for item in face
})

assert used, "No material faces found"

minimum = vertices[used].min(axis=0)
maximum = vertices[used].max(axis=0)

height = maximum[2] - minimum[2]

assert height > 0

scale = TREE_HEIGHT / height

# Normalise the complete tree around its base.
# Use the same transform for every material.

trunk_ids = sorted({
    item[0] - 1
    for face in faces["tree_small_02_trunk"]
    for item in face
})

assert trunk_ids, "No trunk geometry found"

trunk_vertices = vertices[trunk_ids]

base_vertices = trunk_vertices[
    trunk_vertices[:, 2]
    <= trunk_vertices[:, 2].min() + 0.15
]

origin = np.array([
    np.mean(base_vertices[:, 0]),
    np.mean(base_vertices[:, 1]),
    minimum[2]
])

vertices = (vertices - origin) * scale

print()
print("TREE GEOMETRY")
print("=" * 60)
print("Exported vertices:", len(vertices))
print("Original height:", round(height, 3))
print("Target height:", TREE_HEIGHT)
print("Scale:", round(scale, 4))

# ============================================
# Split material-specific OBJ meshes
# ============================================

def export_material(material, label):

    selected = faces[material]

    assert selected, (
        f"No faces for {material}"
    )

    vertex_map = {}
    uv_map = {}
    normal_map = {}

    output_vertices = []
    output_uvs = []
    output_normals = []
    output_faces = []

    def remap(index, mapping, source, target):

        if index is None:
            return None

        if index not in mapping:

            target.append(source[index - 1])

            mapping[index] = len(target)

        return mapping[index]

    for face in selected:

        output_face = []

        for vi, ti, ni in face:

            v = remap(
                vi, vertex_map,
                vertices, output_vertices
            )

            t = remap(
                ti, uv_map,
                texcoords, output_uvs
            )

            n = remap(
                ni, normal_map,
                normals, output_normals
            )

            if t is not None and n is not None:
                output_face.append(f"{v}/{t}/{n}")

            elif t is not None:
                output_face.append(f"{v}/{t}")

            elif n is not None:
                output_face.append(f"{v}//{n}")

            else:
                output_face.append(str(v))

        output_faces.append(output_face)

    path = EXPORT_DIR / f"monza_tree_{label}.obj"

    with path.open("w") as f:

        f.write(f"o monza_tree_{label}\n")

        for v in output_vertices:
            f.write(
                "v " + " ".join(
                    f"{x:.8f}" for x in v
                ) + "\n"
            )

        for uv in output_uvs:
            f.write(
                "vt " + " ".join(
                    f"{x:.8f}" for x in uv
                ) + "\n"
            )

        for n in output_normals:
            f.write(
                "vn " + " ".join(
                    f"{x:.8f}" for x in n
                ) + "\n"
            )

        for face in output_faces:
            f.write(
                "f " + " ".join(face) + "\n"
            )

    triangles = sum(
        len(face) - 2 for face in selected
    )

    print(
        label,
        "| vertices:", len(output_vertices),
        "| triangles:", triangles
    )

    return path


mesh_paths = {
    label: export_material(material, label)
    for material, label in MATERIALS.items()
}

# ============================================
# Load existing Monza Ultra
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

root.set(
    "model",
    "F1_Monza_Real_Assets"
)

# ============================================
# Register textured tree materials
# ============================================

texture_paths = {
    "trunk": trunk_texture,
    "branches": branch_texture,
    "leaves": leaf_texture
}

for label, path in mesh_paths.items():

    texture_name = f"real_tree_{label}_texture"
    material_name = f"real_tree_{label}_material"
    mesh_name = f"real_tree_{label}_mesh"

    texture_attributes = {
        "name": texture_name,
        "type": "2d",
        "file": str(texture_paths[label])
    }

    if label == "leaves":
        texture_attributes["content_type"] = "image/png"
        texture_attributes["nchannel"] = "4"

    ET.SubElement(
        asset, "texture",
        texture_attributes
    )

    material = ET.SubElement(
        asset,
        "material",
        {
            "name": material_name,
            "rgba": "1 1 1 1",
            "specular": "0.05",
            "shininess": "0.1"
        }
    )

    if label == "leaves":

        ET.SubElement(
            material,
            "layer",
            {
                "texture": texture_name,
                "role": "rgba"
            }
        )

    else:

        material.set(
            "texture",
            texture_name
        )

    ET.SubElement(
        asset,
        "mesh",
        {
            "name": mesh_name,
            "file": str(path),
            "inertia": "shell"
        }
    )

# ============================================
# Find the existing tree nearest to spawn
# ============================================

reference = np.loadtxt(
    ROOT / "tracks/monza/monza_mpc.csv",
    delimiter=",",
    skiprows=1
)

spawn = reference[0, :2]

trunks = []

for g in world.findall("geom"):

    name = g.get("name", "")

    if re.fullmatch(
        r"monza_tree_trunk_\d+", name
    ):

        trunks.append(g)

assert trunks, "No existing trees found"


def geom_position(g):

    return np.fromstring(
        g.get("pos"), sep=" "
    )


selected = min(
    trunks,
    key=lambda g: np.linalg.norm(
        geom_position(g)[:2] - spawn
    )
)

tree_id = selected.get("name").split("_")[-1]

position = geom_position(selected)

x, y = position[:2]

print()
print("TREE PLACEMENT")
print("=" * 60)
print("Selected tree:", tree_id)
print("Position:", x, y)

print(
    "Distance from spawn:",
    round(
        np.linalg.norm(
            position[:2] - spawn
        ), 2
    ),
    "m"
)

# Keep the original physical trunk.
# Remove only its artificial foliage.

removed = 0

prefix = f"monza_tree_canopy_{tree_id}"

for g in list(world.findall("geom")):

    name = g.get("name", "")

    if (
        name == prefix
        or name.startswith(prefix + "_")
    ):

        assert int(g.get("contype", "0")) == 0
        assert int(g.get("conaffinity", "0")) == 0

        world.remove(g)

        removed += 1

# Keep trunk collision settings intact.
# Hide the original primitive visually.

selected.set("rgba", "0.32 0.20 0.10 0")

# ============================================
# Add realistic visual tree
# ============================================

for label in mesh_paths:

    ET.SubElement(
        world,
        "geom",
        {
            "name": f"monza_real_tree_{label}",
            "type": "mesh",
            "mesh": f"real_tree_{label}_mesh",
            "material": f"real_tree_{label}_material",
            "pos": f"{x:.8f} {y:.8f} 0",
            "group": "3",
            "contype": "0",
            "conaffinity": "0"
        }
    )

# ============================================
# Save separate realistic asset model
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

print()
print("MONZA REAL ASSET INTEGRATION COMPLETE")
print("=" * 60)

print("Realistic trees added: 1")
print("Artificial foliage removed:", removed)
print("Textured mesh components: 3")
print("Additional collision geometries: 0")
print("Original trunk collision: PRESERVED")
print("Road: UNCHANGED")
print("Buildings: UNCHANGED")
print("Dynamic MPC: UNCHANGED")
print("Original Ultra model: PRESERVED")
print()
print("Generated:", OUTPUT)
