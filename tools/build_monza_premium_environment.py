import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path.cwd()

SOURCE = ROOT / "models/formula1_monza_dense_tree.xml"
OUTPUT = ROOT / "models/formula1_monza_premium.xml"

ASSETS = ROOT / "assets/worlds/monza/realistic"
TEXTURES = ASSETS / "textures"

TEXTURES.mkdir(parents=True, exist_ok=True)

rng = np.random.default_rng(42)

tree = ET.parse(SOURCE)
root = tree.getroot()

asset = root.find("asset")
world = root.find("worldbody")

reference = np.loadtxt(
    ROOT / "tracks/monza/monza_mpc.csv",
    delimiter=",",
    skiprows=1
)

boundaries = np.loadtxt(
    ROOT / "tracks/monza/monza_boundaries.csv",
    delimiter=",",
    skiprows=1
)

xy = reference[:, :2]
heading = reference[:, 2]
distance = reference[:, 3]

left = boundaries[:, :2]
right = boundaries[:, 2:]

normal = np.column_stack([
    -np.sin(heading),
    np.cos(heading)
])

width = np.maximum(
    np.linalg.norm(left - xy, axis=1),
    np.linalg.norm(right - xy, axis=1)
)

original = list(world.findall("geom"))

root.set("model", "F1_Monza_Premium")


def fmt(values):
    return " ".join(
        f"{v:.8f}" for v in values
    )


def quat(yaw):
    return fmt([
        math.cos(yaw / 2),
        0, 0,
        math.sin(yaw / 2)
    ])


def add_visual(name, kind, pos, size,
               color, yaw=0):

    ET.SubElement(world, "geom", {
        "name": name,
        "type": kind,
        "pos": fmt(pos),
        "size": fmt(size),
        "quat": quat(yaw),
        "rgba": color,
        "group": "3",
        "contype": "0",
        "conaffinity": "0"
    })


def safe_position(p, radius):

    clearance = np.linalg.norm(
        xy - p, axis=1
    )

    return np.all(
        clearance > width + radius + 1.0
    )


# ============================================
# 1. Realistic grass clusters
# ============================================

grass_vertices = []
grass_faces = []

grass_count = 0

for i in range(0, len(xy), 5):

    for side, edge in [
        (1, left),
        (-1, right)
    ]:

        p = (
            edge[i]
            + side * normal[i]
            * rng.uniform(3.8, 6.5)
        )

        if not safe_position(p, 0.5):
            continue

        # Each tuft contains 12 grass blades.

        for blade in range(12):

            angle = rng.uniform(0, 2 * math.pi)

            height = rng.uniform(0.12, 0.40)
            blade_width = rng.uniform(0.02, 0.06)

            center = p + rng.uniform(
                -0.35, 0.35, 2
            )

            direction = np.array([
                math.cos(angle),
                math.sin(angle)
            ])

            base_a = center - direction * blade_width
            base_b = center + direction * blade_width

            tip = center + rng.uniform(
                -0.12, 0.12, 2
            )

            index = len(grass_vertices) + 1

            grass_vertices.extend([
                [*base_a, 0.03],
                [*base_b, 0.03],
                [*tip, height]
            ])

            grass_faces.append([
                index, index + 1, index + 2
            ])

        grass_count += 1

grass_path = ASSETS / "grass_clusters.obj"

with grass_path.open("w") as f:

    for v in grass_vertices:
        f.write("v " + fmt(v) + "\n")

    for face in grass_faces:
        f.write(
            "f " + " ".join(map(str, face)) + "\n"
        )

ET.SubElement(asset, "mesh", {
    "name": "premium_grass_mesh",
    "file": str(grass_path),
    "inertia": "shell"
})

ET.SubElement(world, "geom", {
    "name": "premium_grass",
    "type": "mesh",
    "mesh": "premium_grass_mesh",
    "rgba": "0.19 0.38 0.08 1",
    "group": "3",
    "contype": "0",
    "conaffinity": "0"
})


# ============================================
# 2. Bushes and shrubs
# ============================================

bush_count = 0

for i in range(50, len(xy), 18):

    for side, edge in [
        (1, left),
        (-1, right)
    ]:

        p = (
            edge[i]
            + side * normal[i]
            * rng.uniform(5.5, 10.0)
        )

        if not safe_position(p, 1.5):
            continue

        height = rng.uniform(0.6, 1.4)

        for j in range(3):

            offset = rng.uniform(
                -0.5, 0.5, 2
            )

            green = rng.uniform(0.22, 0.40)

            add_visual(
                f"premium_bush_{bush_count}_{j}",
                "ellipsoid",
                [
                    p[0] + offset[0],
                    p[1] + offset[1],
                    height / 2
                ],
                [
                    rng.uniform(0.6, 1.0),
                    rng.uniform(0.6, 1.0),
                    height / 2
                ],
                f"0.10 {green:.3f} 0.055 1"
            )

        bush_count += 1


# ============================================
# 3. Reuse realistic tree assets
# ============================================

trunks = [
    g for g in original
    if re.fullmatch(
        r"monza_tree_trunk_\d+",
        g.get("name", "")
    )
]

visible_trunks = [
    g for g in trunks
    if float(
        g.get("rgba", "1 1 1 1").split()[-1]
    ) > 0
]

# Choose trees near the starting area.

visible_trunks.sort(
    key=lambda g: np.linalg.norm(
        np.fromstring(
            g.get("pos"), sep=" "
        )[:2] - xy[0]
    )
)

real_tree_count = 1

for trunk in visible_trunks[:7]:

    tree_id = trunk.get("name").split("_")[-1]

    p = np.fromstring(
        trunk.get("pos"), sep=" "
    )

    prefix = f"monza_tree_canopy_{tree_id}"

    for g in list(world.findall("geom")):

        name = g.get("name", "")

        if (
            name == prefix
            or name.startswith(prefix + "_")
        ):

            assert g.get("contype", "0") == "0"
            assert g.get("conaffinity", "0") == "0"

            world.remove(g)

    # Preserve physical trunk but hide its rendering.

    trunk.set("rgba", "0.32 0.20 0.10 0")

    yaw = rng.uniform(0, 2 * math.pi)

    for label in ["trunk", "branches", "leaves"]:

        ET.SubElement(world, "geom", {
            "name": (
                f"premium_tree_{tree_id}_{label}"
            ),
            "type": "mesh",
            "mesh": f"real_tree_{label}_mesh",
            "material": f"real_tree_{label}_material",
            "pos": fmt([p[0], p[1], 0]),
            "quat": quat(yaw),
            "group": "3",
            "contype": "0",
            "conaffinity": "0"
        })

    real_tree_count += 1


# ============================================
# 4. Camera-readable speed-limit signs
# ============================================

LIMITS = [40, 60, 80, 100, 120, 140]

font_paths = [
    Path("/System/Library/Fonts/Supplemental/Arial Bold.ttf"),
    Path("/System/Library/Fonts/Supplemental/Arial.ttf")
]

font_path = next(
    (p for p in font_paths if p.exists()),
    None
)

assert font_path, "Arial font not found"

for speed in LIMITS:

    image = Image.new(
        "RGB", (512, 512), (235, 235, 235)
    )

    draw = ImageDraw.Draw(image)

    draw.ellipse(
        (6, 6, 506, 506),
        fill="white",
        outline=(210, 12, 20),
        width=48
    )

    font = ImageFont.truetype(
        str(font_path),
        190 if speed < 100 else 155
    )

    draw.text(
        (256, 256),
        str(speed),
        font=font,
        fill="black",
        anchor="mm"
    )

    path = TEXTURES / f"speed_limit_{speed}.png"

    image.save(path)

    ET.SubElement(asset, "texture", {
        "name": f"speed_texture_{speed}",
        "type": "2d",
        "file": str(path)
    })

    ET.SubElement(asset, "material", {
        "name": f"speed_material_{speed}",
        "texture": f"speed_texture_{speed}",
        "rgba": "1 1 1 1",
        "specular": "0",
        "emission": "0.15"
    })


# ============================================
# 5. Circular sign mesh with explicit UVs
# ============================================

sign_mesh = ASSETS / "speed_sign.obj"

with sign_mesh.open("w") as f:

    f.write("v 0 0 0\n")
    f.write("vt 0.5 0.5\n")

    segments = 64
    radius = 0.55

    for i in range(segments):

        angle = 2 * math.pi * i / segments

        x = radius * math.cos(angle)
        z = radius * math.sin(angle)

        f.write(f"v 0 {x} {z}\n")

    for i in range(segments):

        angle = 2 * math.pi * i / segments

        u = 0.5 + 0.5 * math.cos(angle)
        v = 0.5 + 0.5 * math.sin(angle)

        f.write(f"vt {u} {v}\n")

    for i in range(segments):

        a = i + 2
        b = (i + 1) % segments + 2

        f.write(
            f"f 1/1 {b}/{b} {a}/{a}\n"
        )

ET.SubElement(asset, "mesh", {
    "name": "premium_speed_sign_mesh",
    "file": str(sign_mesh),
    "inertia": "shell"
})


# ============================================
# 6. Place speed-limit signs
# ============================================

# Initial synthetic test zones.
# Distances measured along the reference track.

zones = [
    (30, 140),
    (500, 100),
    (650, 60),
    (850, 120),
    (1300, 80),
    (1650, 100),
    (2100, 60),
    (2400, 120),
    (2900, 80),
    (3250, 140),
    (3900, 100),
    (4200, 60),
    (4550, 120),
    (5100, 80),
    (5500, 140)
]

sign_count = 0

for s, speed in zones:

    i = int(
        np.argmin(np.abs(distance - s))
    )

    p = right[i] - normal[i] * 1.5

    yaw = heading[i]

    add_visual(
        f"speed_post_{sign_count}",
        "cylinder",
        [p[0], p[1], 1.15],
        [0.045, 1.15],
        "0.55 0.58 0.61 1"
    )

    ET.SubElement(world, "geom", {
        "name": f"speed_sign_{speed}_{sign_count}",
        "type": "mesh",
        "mesh": "premium_speed_sign_mesh",
        "material": f"speed_material_{speed}",
        "pos": fmt([p[0], p[1], 2.5]),
        "quat": quat(yaw + math.pi),
        "group": "3",
        "contype": "0",
        "conaffinity": "0"
    })

    sign_count += 1


# ============================================
# Save separate premium world
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

print()
print("MONZA PREMIUM ENVIRONMENT")
print("=" * 60)
print("Grass clusters:", grass_count)
print("Grass triangles:", len(grass_faces))
print("Bushes:", bush_count)
print("Realistic trees:", real_tree_count)
print("Speed-limit signs:", sign_count)
print("Additional collision geometries: 0")
print("Road: UNCHANGED")
print("Vehicle physics: UNCHANGED")
print("Dynamic MPC: UNCHANGED")
print("Generated:", OUTPUT)
