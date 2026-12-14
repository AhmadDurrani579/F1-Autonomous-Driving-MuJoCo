import struct
import zlib
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

SOURCE = ROOT / "models/formula1_monza_environment.xml"
OUTPUT = ROOT / "models/formula1_monza_realistic.xml"

WORLD_DIR = ROOT / "assets/worlds/monza"
TEXTURE_DIR = WORLD_DIR / "textures"
MESH_DIR = WORLD_DIR / "meshes"

TEXTURE_DIR.mkdir(parents=True, exist_ok=True)

rng = np.random.default_rng(42)

SIZE = 1024

# ============================================
# PNG writer: no additional dependencies
# ============================================

def write_png(path, image):

    image = np.ascontiguousarray(
        image, dtype=np.uint8
    )

    h, w, _ = image.shape

    def chunk(kind, data):

        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(
                ">I",
                zlib.crc32(kind + data) & 0xffffffff
            )
        )

    raw = b"".join(
        b"\x00" + row.tobytes()
        for row in image
    )

    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(
            b"IHDR",
            struct.pack(
                ">IIBBBBB",
                w, h, 8, 2, 0, 0, 0
            )
        )
        + chunk(b"IDAT", zlib.compress(raw))
        + chunk(b"IEND", b"")
    )


# ============================================
# Procedural asphalt texture
# ============================================

noise = rng.normal(0, 9, (SIZE, SIZE))

asphalt = np.stack([
    63 + noise,
    65 + noise,
    68 + noise
], axis=-1)

asphalt = np.clip(
    asphalt, 0, 255
).astype(np.uint8)

asphalt_path = TEXTURE_DIR / "asphalt.png"

write_png(asphalt_path, asphalt)

# ============================================
# Procedural grass texture
# ============================================

noise = rng.normal(0, 14, (SIZE, SIZE))

grass = np.stack([
    57 + noise * 0.6,
    91 + noise,
    38 + noise * 0.5
], axis=-1)

grass = np.clip(
    grass, 0, 255
).astype(np.uint8)

grass_path = TEXTURE_DIR / "grass.png"

write_png(grass_path, grass)

# ============================================
# Generate asphalt mesh with UV coordinates
# ============================================

original_mesh = MESH_DIR / "road.obj"
textured_mesh = MESH_DIR / "road_textured.obj"

vertices = []
faces = []

for line in original_mesh.read_text().splitlines():

    parts = line.split()

    if not parts:
        continue

    if parts[0] == "v":
        vertices.append(
            [float(v) for v in parts[1:4]]
        )

    elif parts[0] == "f":
        faces.append([
            int(v.split("/")[0])
            for v in parts[1:]
        ])

TEXTURE_REPEAT_METRES = 8.0

with textured_mesh.open("w") as file:

    file.write("o monza_textured_asphalt\n")

    for x, y, z in vertices:

        file.write(
            f"v {x:.8f} {y:.8f} {z:.8f}\n"
        )

    for x, y, z in vertices:

        file.write(
            f"vt "
            f"{x / TEXTURE_REPEAT_METRES:.8f} "
            f"{y / TEXTURE_REPEAT_METRES:.8f}\n"
        )

    for face in faces:

        values = " ".join(
            f"{i}/{i}" for i in face
        )

        file.write(f"f {values}\n")

# ============================================
# Load existing environment
# ============================================

parser = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)

tree = ET.parse(SOURCE, parser=parser)
root = tree.getroot()

asset = root.find("asset")
world = root.find("worldbody")

assert asset is not None
assert world is not None

root.set("model", "F1_Monza_Native_Realistic")

# ============================================
# Register textures
# ============================================

ET.SubElement(
    asset,
    "texture",
    {
        "name": "monza_asphalt_texture",
        "type": "2d",
        "file": str(asphalt_path)
    }
)

ET.SubElement(
    asset,
    "texture",
    {
        "name": "monza_grass_texture",
        "type": "2d",
        "file": str(grass_path)
    }
)

# ============================================
# Update existing materials
# ============================================

asphalt_material = asset.find(
    "./material[@name='monza_asphalt_material']"
)

grass_material = asset.find(
    "./material[@name='monza_grass_material']"
)

assert asphalt_material is not None
assert grass_material is not None

asphalt_material.set(
    "texture", "monza_asphalt_texture"
)

asphalt_material.set("rgba", "1 1 1 1")
asphalt_material.set("specular", "0.05")
asphalt_material.set("shininess", "0.1")

grass_material.set(
    "texture", "monza_grass_texture"
)

grass_material.set("rgba", "1 1 1 1")
grass_material.set("texuniform", "true")
grass_material.set("texrepeat", "0.15 0.15")

ground = world.find(
    "./geom[@name='monza_ground']"
)

assert ground is not None

ground.set("rgba", "1 1 1 1")

road_mesh = asset.find(
    "./mesh[@name='monza_road_mesh']"
)

assert road_mesh is not None

road_mesh.set("file", str(textured_mesh))
road_mesh.set("inertia", "shell")

# ============================================
# Native skybox
# ============================================

for texture in list(asset.findall("texture")):

    if texture.get("type") == "skybox":
        asset.remove(texture)

ET.SubElement(
    asset,
    "texture",
    {
        "name": "monza_daylight_sky",
        "type": "skybox",
        "builtin": "gradient",
        "rgb1": "0.32 0.55 0.85",
        "rgb2": "0.82 0.88 0.94",
        "width": "512",
        "height": "3072"
    }
)

# ============================================
# Daylight
# ============================================

ET.SubElement(
    world,
    "light",
    {
        "name": "monza_daylight",
        "directional": "true",
        "pos": "0 0 100",
        "dir": "-0.3 -0.4 -1",
        "diffuse": "0.65 0.65 0.62",
        "ambient": "0.25 0.25 0.28",
        "specular": "0.15 0.15 0.15",
        "castshadow": "false"
    }
)

# ============================================
# Save realistic environment
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

print()
print("MONZA VISUAL UPGRADE COMPLETE")
print("=" * 60)

print("Asphalt texture:", asphalt_path)
print("Grass texture:", grass_path)
print("Textured road mesh:", textured_mesh)
print("Texture resolution: 1024 x 1024")
print("Skybox: GENERATED")
print("Daylight: ENABLED")

print("Additional collision geometries: 0")
print("Physical ground: UNCHANGED")
print("Road markings: PRESERVED")
print("Barriers: PRESERVED")
print("Buildings: PRESERVED")
print("Trees: PRESERVED")
print("Dynamic MPC: UNCHANGED")
print()
print("Generated:", OUTPUT)
