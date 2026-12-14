import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

SOURCE = ROOT / "models/formula1_monza_complete.xml"
OUTPUT = ROOT / "models/formula1_monza_ultra.xml"

assert SOURCE.exists()

parser = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)

tree = ET.parse(SOURCE, parser=parser)
root = tree.getroot()

world = root.find("worldbody")
asset = root.find("asset")

root.set("model", "F1_Monza_Ultra")

rng = np.random.default_rng(42)

original = list(world.findall("geom"))

counts = {
    "building_details": 0,
    "grandstand_details": 0,
    "fence_details": 0,
    "tree_details": 0
}

# ============================================
# Decorative materials
# ============================================

materials = {
    "ultra_glass": {
        "rgba": "0.12 0.24 0.34 1",
        "specular": "0.8",
        "shininess": "0.8"
    },
    "ultra_metal": {
        "rgba": "0.65 0.69 0.74 1",
        "specular": "0.7",
        "shininess": "0.5"
    },
    "ultra_dark": {
        "rgba": "0.10 0.12 0.15 1"
    },
    "ultra_red": {
        "rgba": "0.80 0.05 0.04 1"
    },
    "ultra_roof": {
        "rgba": "0.82 0.84 0.87 1"
    }
}

for name, attributes in materials.items():

    ET.SubElement(
        asset,
        "material",
        {"name": name, **attributes}
    )

# ============================================
# Geometry helpers
# ============================================

def values(array):

    return " ".join(
        f"{v:.8f}" for v in array
    )


def read_geom(g):

    p = np.fromstring(
        g.get("pos", "0 0 0"), sep=" "
    )

    size = np.fromstring(
        g.get("size"), sep=" "
    )

    q = np.fromstring(
        g.get("quat", "1 0 0 0"), sep=" "
    )

    yaw = 2 * math.atan2(q[3], q[0])

    return p, size, yaw


def local_position(p, yaw, x, y, z):

    c = math.cos(yaw)
    s = math.sin(yaw)

    return p + np.array([
        c*x - s*y,
        s*x + c*y,
        z
    ])


def add_visual(name, position, size, yaw,
               material=None, rgba=None,
               kind="box"):

    attributes = {
        "name": name,
        "type": kind,
        "pos": values(position),
        "size": values(size),
        "quat": values([
            math.cos(yaw/2),
            0, 0,
            math.sin(yaw/2)
        ]),
        "group": "2",
        "contype": "0",
        "conaffinity": "0"
    }

    if material:
        attributes["material"] = material

    if rgba:
        attributes["rgba"] = rgba

    ET.SubElement(
        world, "geom", attributes
    )


# ============================================
# 1. Premium pit building facades
# ============================================

for g in original:

    name = g.get("name", "")

    if not name.startswith(
        "monza_pit_building_"
    ):
        continue

    p, size, yaw = read_geom(g)

    hx, hy, hz = size

    g.set(
        "rgba", "0.78 0.80 0.83 1"
    )

    # Metallic roof trim

    add_visual(
        name + "_roof",
        local_position(
            p, yaw, 0, 0, hz + 0.15
        ),
        [hx + 0.4, hy + 0.4, 0.15],
        yaw,
        material="ultra_roof"
    )

    counts["building_details"] += 1

    # Continuous red architectural stripe

    add_visual(
        name + "_red_trim",
        local_position(
            p, yaw, 0, hy + 0.08, hz - 0.5
        ),
        [hx, 0.08, 0.22],
        yaw,
        material="ultra_red"
    )

    counts["building_details"] += 1

    # Glass upper-floor windows

    for j, x in enumerate(
        np.linspace(-hx + 2, hx - 2, 10)
    ):

        add_visual(
            name + f"_window_{j}",
            local_position(
                p, yaw, x, hy + 0.07, 1.5
            ),
            [1.25, 0.07, 0.85],
            yaw,
            material="ultra_glass"
        )

        counts["building_details"] += 1

    # Horizontal metallic facade trim

    for level, z in enumerate([-0.1, 2.5]):

        add_visual(
            name + f"_facade_trim_{level}",
            local_position(
                p, yaw, 0, hy + 0.12, z
            ),
            [hx, 0.12, 0.12],
            yaw,
            material="ultra_metal"
        )

        counts["building_details"] += 1


# ============================================
# 2. Grandstand roof structures
# ============================================

stands = {}

for g in original:

    name = g.get("name", "")

    if name.startswith("monza_stand_"):

        key = name.rsplit("_", 1)[0]

        stands.setdefault(key, []).append(g)


for name, levels in stands.items():

    positions = [
        read_geom(g)[0] for g in levels
    ]

    p = np.mean(positions, axis=0)

    _, _, yaw = read_geom(levels[0])

    p[2] = 7.5

    # Covered spectator roof

    add_visual(
        name + "_premium_roof",
        p,
        [26.0, 8.0, 0.22],
        yaw,
        material="ultra_roof"
    )

    counts["grandstand_details"] += 1

    # Red roof frontage

    add_visual(
        name + "_roof_frontage",
        local_position(
            p, yaw, 0, -8, 0
        ),
        [26.0, 0.15, 0.35],
        yaw,
        material="ultra_red"
    )

    counts["grandstand_details"] += 1

    # Rear support columns

    for j, x in enumerate(
        [-24, -12, 0, 12, 24]
    ):

        pos = local_position(
            p, yaw, x, 7.5, -3.75
        )

        add_visual(
            name + f"_support_{j}",
            pos,
            [0.15, 0.15, 3.75],
            yaw,
            material="ultra_metal"
        )

        counts["grandstand_details"] += 1


# ============================================
# 3. Metallic guardrails
# ============================================

barrier_material = asset.find(
    "./material[@name='monza_barrier_material']"
)

if barrier_material is not None:

    barrier_material.set(
        "rgba", "0.62 0.66 0.71 1"
    )

    barrier_material.set(
        "specular", "0.65"
    )

    barrier_material.set(
        "shininess", "0.45"
    )


# Add decorative fencing near the first
# 450 metres of the circuit.

reference = np.loadtxt(
    ROOT / "tracks/monza/monza_mpc.csv",
    delimiter=",",
    skiprows=1
)

main_straight = reference[
    reference[:, 3] < 450, :2
]

for g in original:

    name = g.get("name", "")

    if not name.startswith("monza_barrier_"):
        continue

    p, size, yaw = read_geom(g)

    hx, hy, hz = size

    distance = np.min(
        np.linalg.norm(
            main_straight - p[:2],
            axis=1
        )
    )

    if distance > 20:
        continue

    # Upper metallic guardrail

    add_visual(
        name + "_upper_rail",
        [p[0], p[1], 1.15],
        [hx, 0.12, 0.09],
        yaw,
        material="ultra_metal"
    )

    counts["fence_details"] += 1

    # Fence support posts

    add_visual(
        name + "_fence_post",
        [p[0], p[1], 1.65],
        [0.045, 0.045, 0.65],
        yaw,
        material="ultra_dark"
    )

    counts["fence_details"] += 1

    # Horizontal fence rails

    for j, z in enumerate([1.5, 2.2]):

        add_visual(
            name + f"_fence_rail_{j}",
            [p[0], p[1], z],
            [hx, 0.025, 0.025],
            yaw,
            material="ultra_metal"
        )

        counts["fence_details"] += 1


# ============================================
# 4. More natural tree canopies
# ============================================

for g in original:

    name = g.get("name", "")

    if not name.startswith(
        "monza_tree_canopy_"
    ):
        continue

    p, size, yaw = read_geom(g)

    rx, ry, rz = size

    green = rng.uniform(0.28, 0.46)

    g.set(
        "rgba",
        f"0.10 {green:.3f} 0.07 1"
    )

    # Supplement the main canopy with smaller
    # irregular foliage clusters.

    for j in range(3):

        angle = (
            2 * math.pi * j / 3
            + rng.uniform(-0.3, 0.3)
        )

        pos = p + np.array([
            math.cos(angle) * rx * 0.48,
            math.sin(angle) * ry * 0.48,
            rng.uniform(-0.3, 0.4)
        ])

        scale = rng.uniform(0.55, 0.75)

        green = rng.uniform(0.30, 0.50)

        add_visual(
            name + f"_foliage_{j}",
            pos,
            [
                rx * scale,
                ry * scale,
                rz * scale
            ],
            angle,
            rgba=f"0.09 {green:.3f} 0.06 1",
            kind="ellipsoid"
        )

        counts["tree_details"] += 1


# ============================================
# Save premium environment
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

print()
print("MONZA ULTRA SCENERY GENERATED")
print("=" * 60)

for name, count in counts.items():
    print(f"{name}: {count}")

print("Additional visual geometries:", sum(counts.values()))

print()
print("Premium building facades: ENABLED")
print("Glass windows: ENABLED")
print("Covered grandstands: ENABLED")
print("Metallic guardrails: ENABLED")
print("Decorative fencing: ENABLED")
print("Detailed tree canopies: ENABLED")
print("Additional collision geometries: 0")
print("Asphalt: UNCHANGED")
print("Grass: UNCHANGED")
print("Kerbs: UNCHANGED")
print("Vehicle physics: UNCHANGED")
print("Dynamic MPC: UNCHANGED")
print()
print("Generated:", OUTPUT)
