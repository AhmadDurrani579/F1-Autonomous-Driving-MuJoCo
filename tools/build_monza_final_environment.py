import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]

SOURCE = ROOT / "models/formula1_monza_premium.xml"
OUTPUT = ROOT / "models/formula1_monza_final.xml"

ASSETS = ROOT / "assets/worlds/monza/realistic"
MESHES = ASSETS / "final_meshes"
TEXTURES = ASSETS / "textures"

MESHES.mkdir(parents=True, exist_ok=True)
TEXTURES.mkdir(parents=True, exist_ok=True)

rng = np.random.default_rng(42)

assert SOURCE.exists()

parser = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)

tree = ET.parse(SOURCE, parser=parser)
root = tree.getroot()

asset = root.find("asset")
world = root.find("worldbody")

assert asset is not None
assert world is not None

root.set("model", "F1_Monza_Final")

# ============================================
# Track data
# ============================================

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

assert len(reference) == len(boundaries)

xy = reference[:, :2]
heading = reference[:, 2]
distance = reference[:, 3]

left = boundaries[:, :2]
right = boundaries[:, 2:]

normal = np.column_stack([
    -np.sin(heading),
    np.cos(heading)
])

road_width = np.maximum(
    np.linalg.norm(left - xy, axis=1),
    np.linalg.norm(right - xy, axis=1)
)

original = list(world.findall("geom"))

occupied = []

stats = {
    "buildings": 0,
    "grandstands": 0,
    "seats": 0,
    "windows": 0,
    "towers": 0,
    "floodlights": 0,
    "advertising_boards": 0
}

# ============================================
# Helpers
# ============================================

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


def local(p, yaw, x, y, z):

    c = math.cos(yaw)
    s = math.sin(yaw)

    return np.asarray(p) + np.array([
        c*x - s*y,
        s*x + c*y,
        z
    ])


def track_index(s):

    return int(
        np.argmin(np.abs(distance - s))
    )


def track_position(i, side, offset):

    edge = left[i] if side == 1 else right[i]

    return edge + side * normal[i] * offset


def geom_data(g):

    p = np.fromstring(
        g.get("pos", "0 0 0"),
        sep=" "
    )

    size = np.fromstring(
        g.get("size", ""),
        sep=" "
    )

    q = np.fromstring(
        g.get("quat", "1 0 0 0"),
        sep=" "
    )

    yaw = 2 * math.atan2(q[3], q[0])

    return p, size, yaw


# ============================================
# Existing scenery occupancy
# ============================================

for g in original:

    name = g.get("name", "")

    if not name.startswith((
        "monza_pit_building_",
        "monza_stand_",
        "monza_tree_trunk_",
        "monza_gantry_",
        "premium_bush_",
        "speed_post_"
    )):
        continue

    if "beam" in name:
        continue

    if not g.get("size"):
        continue

    p, size, _ = geom_data(g)

    kind = g.get("type", "sphere")

    if kind == "box":
        radius = np.linalg.norm(size[:2])

    elif kind == "cylinder":
        radius = float(size[0])

    elif kind == "ellipsoid":
        radius = max(size[:2])

    else:
        radius = float(size[0])

    if name.startswith("monza_tree_trunk_"):
        radius = max(radius, 4.0)

    occupied.append((p[:2], radius))


def safe_position(p, radius, clearance=5.0):

    d = np.linalg.norm(xy - p, axis=1)

    if np.any(
        d < road_width + radius + clearance
    ):
        return False

    for center, r in occupied:

        if np.linalg.norm(
            p - center
        ) < radius + r + 2.0:

            return False

    return True


# ============================================
# Batched geometry builder
# ============================================

class MeshBuilder:

    def __init__(self):
        self.vertices = []
        self.faces = []

    def box(self, position, size, yaw=0):

        hx, hy, hz = size

        corners = [
            [-hx, -hy, -hz],
            [ hx, -hy, -hz],
            [ hx,  hy, -hz],
            [-hx,  hy, -hz],
            [-hx, -hy,  hz],
            [ hx, -hy,  hz],
            [ hx,  hy,  hz],
            [-hx,  hy,  hz]
        ]

        start = len(self.vertices) + 1

        for x, y, z in corners:

            self.vertices.append(
                local(position, yaw, x, y, z)
            )

        faces = [
            (0, 3, 2, 1),
            (4, 5, 6, 7),
            (0, 1, 5, 4),
            (1, 2, 6, 5),
            (2, 3, 7, 6),
            (3, 0, 4, 7)
        ]

        for a, b, c, d in faces:

            self.faces.append([
                start+a, start+b, start+c
            ])

            self.faces.append([
                start+a, start+c, start+d
            ])

    def save(self, name):

        path = MESHES / f"{name}.obj"

        with path.open("w") as f:

            for v in self.vertices:
                f.write("v " + fmt(v) + "\n")

            for face in self.faces:

                f.write(
                    "f " +
                    " ".join(map(str, face)) +
                    "\n"
                )

        return path


PALETTE = {
    "concrete": "0.72 0.74 0.76 1",
    "white": "0.94 0.94 0.95 1",
    "metal": "0.48 0.51 0.55 1",
    "glass": "0.09 0.20 0.30 1",
    "dark": "0.10 0.12 0.15 1",
    "red": "0.77 0.045 0.035 1",
    "blue": "0.08 0.25 0.67 1",
    "yellow": "0.96 0.71 0.05 1",
    "light": "1.0 0.98 0.87 1"
}

batches = {
    name: MeshBuilder()
    for name in PALETTE
}


def box(color, p, size, yaw=0):

    batches[color].box(p, size, yaw)


# ============================================
# 1. Detailed existing pit buildings
# ============================================

for g in original:

    name = g.get("name", "")

    if not re.fullmatch(
        r"monza_pit_building_\d+",
        name
    ):
        continue

    p, size, yaw = geom_data(g)

    hx, hy, hz = size

    # Roof equipment.

    for x in [-hx * 0.5, hx * 0.5]:

        box(
            "metal",
            local(p, yaw, x, 0, hz + 0.7),
            [1.8, 1.4, 0.45],
            yaw
        )

    # Balcony and railing.

    box(
        "metal",
        local(p, yaw, 0, hy + 0.7, 0.3),
        [hx, 0.7, 0.12],
        yaw
    )

    box(
        "metal",
        local(p, yaw, 0, hy + 1.25, 1.1),
        [hx, 0.045, 0.045],
        yaw
    )

    for x in np.arange(-hx, hx, 2.5):

        box(
            "metal",
            local(
                p, yaw, x,
                hy + 1.25, 0.75
            ),
            [0.045, 0.045, 0.45],
            yaw
        )

    # Side windows.

    for side in [-1, 1]:

        for y in np.arange(
            -hy + 1.2,
            hy - 0.5,
            2.5
        ):

            box(
                "glass",
                local(
                    p, yaw,
                    side*(hx + 0.04),
                    y, 1.5
                ),
                [0.04, 0.8, 0.9],
                yaw
            )

            stats["windows"] += 1


# ============================================
# 2. Additional hospitality buildings
# ============================================

for s in np.arange(850, 5500, 200):

    if stats["buildings"] >= 24:
        break

    i = track_index(s)

    side = 1 if rng.random() > 0.5 else -1

    hx = rng.uniform(9, 15)
    hy = rng.uniform(5, 8)
    hz = rng.uniform(4, 7)

    radius = math.hypot(hx, hy) + 1.0

    p = track_position(
        i, side,
        rng.uniform(30, 55)
    )

    if not safe_position(p, radius):
        continue

    occupied.append((p.copy(), radius))

    yaw = heading[i]

    center = np.array([p[0], p[1], hz])

    # Main structure.

    box(
        "concrete",
        center,
        [hx, hy, hz],
        yaw
    )

    # Roof.

    box(
        "white",
        local(center, yaw, 0, 0, hz + 0.2),
        [hx + 0.5, hy + 0.5, 0.2],
        yaw
    )

    # Coloured roof trim.

    trim = ["red", "blue", "dark"][
        stats["buildings"] % 3
    ]

    box(
        trim,
        local(
            center, yaw,
            0, -side*(hy + 0.08),
            hz - 0.35
        ),
        [hx, 0.08, 0.30],
        yaw
    )

    # Glass windows on multiple floors.

    for z in np.arange(2.5, 2*hz-1, 3.0):

        for x in np.arange(
            -hx + 1.5,
            hx - 1,
            2.6
        ):

            for face in [-1, 1]:

                box(
                    "glass",
                    local(
                        center, yaw,
                        x, face*(hy+0.06),
                        z-hz
                    ),
                    [1.0, 0.06, 0.95],
                    yaw
                )

                stats["windows"] += 1

    # Entrance and canopy.

    box(
        "glass",
        local(
            center, yaw,
            0, -side*(hy+0.08),
            1.5-hz
        ),
        [2.0, 0.08, 1.5],
        yaw
    )

    box(
        "metal",
        local(
            center, yaw,
            0, -side*(hy+1.0),
            3.2-hz
        ),
        [3.0, 1.0, 0.12],
        yaw
    )

    stats["buildings"] += 1


# ============================================
# 3. Individual spectator seats
# ============================================

def add_seating(p, yaw, hx, hy, top_z,
                row, facing):

    # Leave two gaps for spectator aisles.

    for x in np.arange(
        -hx + 0.5,
        hx - 0.3,
        0.55
    ):

        if abs(x - hx/3) < 0.65:
            continue

        if abs(x + hx/3) < 0.65:
            continue

        for y in [-hy*0.42, hy*0.42]:

            base = np.array([
                p[0], p[1], top_z
            ])

            color = [
                "blue", "red", "white"
            ][(row // 2) % 3]

            # Seat cushion.

            box(
                color,
                local(base, yaw, x, y, 0.28),
                [0.22, 0.23, 0.07],
                yaw
            )

            # Seat back, away from the track.

            box(
                color,
                local(
                    base, yaw,
                    x,
                    y-facing*0.19,
                    0.52
                ),
                [0.22, 0.055, 0.25],
                yaw
            )

            # Seat support.

            box(
                "metal",
                local(base, yaw, x, y, 0.10),
                [0.065, 0.065, 0.10],
                yaw
            )

            stats["seats"] += 1


# Upgrade existing grandstand steps.

for g in original:

    name = g.get("name", "")

    if not re.fullmatch(
        r"monza_stand_\d+_\d+",
        name
    ):
        continue

    p, size, yaw = geom_data(g)

    hx, hy, hz = size

    row = int(name.split("_")[-1])

    # Replace solid coloured seating appearance
    # with concrete platforms and individual seats.

    g.set("rgba", PALETTE["concrete"])

    add_seating(
        p, yaw,
        hx, hy,
        p[2] + hz,
        row,
        facing=-1
    )


# ============================================
# 4. Additional grandstands
# ============================================

for s in [750, 1400, 2200, 3000, 4200, 4900]:

    i = track_index(s)

    side = -1 if rng.random() < 0.5 else 1

    p = track_position(i, side, 42.0)

    hx = 18.0
    rows = 6
    depth = 2.2

    radius = 26.0

    if not safe_position(p, radius):
        continue

    occupied.append((p.copy(), radius))

    yaw = heading[i]

    base = np.array([p[0], p[1], 0])

    for row in range(rows):

        h = 0.6 + row*0.65

        step = local(
            base, yaw,
            0,
            side*(row-2.5)*depth,
            h/2
        )

        box(
            "concrete",
            step,
            [hx, depth/2, h/2],
            yaw
        )

        add_seating(
            step, yaw,
            hx, depth/2,
            h,
            row,
            facing=-side
        )

    # Covered roof.

    box(
        "white",
        local(base, yaw, 0, 0, 7.0),
        [hx+0.5, 7.5, 0.2],
        yaw
    )

    box(
        "red",
        local(
            base, yaw,
            0, -side*7.5, 7.0
        ),
        [hx+0.5, 0.12, 0.30],
        yaw
    )

    # Roof support columns.

    for x in [-17, -8.5, 0, 8.5, 17]:

        box(
            "metal",
            local(
                base, yaw,
                x, side*6.5, 3.5
            ),
            [0.14, 0.14, 3.5],
            yaw
        )

    # Stairways between seating sections.

    for row in range(rows):

        h = 0.6 + row*0.65

        for x in [-hx/3, hx/3]:

            box(
                "concrete",
                local(
                    base, yaw, x,
                    side*(row-2.5)*depth,
                    h+0.12
                ),
                [0.60, depth/2, 0.12],
                yaw
            )

    stats["grandstands"] += 1


# ============================================
# 5. Observation towers
# ============================================

for s in np.linspace(650, 5350, 8):

    i = track_index(s)

    p = track_position(i, 1, 24)

    if not safe_position(p, 4.5):
        continue

    occupied.append((p.copy(), 4.5))

    yaw = heading[i]

    base = np.array([p[0], p[1], 0])

    # Supporting legs.

    for x in [-1.6, 1.6]:

        for y in [-1.6, 1.6]:

            box(
                "metal",
                local(base, yaw, x, y, 3.0),
                [0.15, 0.15, 3.0],
                yaw
            )

    # Observation room.

    box(
        "white",
        local(base, yaw, 0, 0, 7),
        [2.0, 2.0, 1.0],
        yaw
    )

    for side in [-1, 1]:

        box(
            "glass",
            local(
                base, yaw,
                0, side*2.05, 7.15
            ),
            [1.65, 0.06, 0.65],
            yaw
        )

    box(
        "red",
        local(base, yaw, 0, 0, 8.2),
        [2.2, 2.2, 0.2],
        yaw
    )

    stats["towers"] += 1


# ============================================
# 6. Trackside floodlights
# ============================================

for s in np.linspace(100, 5600, 24):

    i = track_index(s)

    side = 1 if stats["floodlights"] % 2 else -1

    p = track_position(i, side, 12)

    if not safe_position(p, 1.2):
        continue

    occupied.append((p.copy(), 1.2))

    yaw = heading[i]

    base = np.array([p[0], p[1], 0])

    box(
        "metal",
        local(base, yaw, 0, 0, 6),
        [0.13, 0.13, 6],
        yaw
    )

    box(
        "metal",
        local(base, yaw, 0, 0, 12),
        [1.7, 0.16, 0.14],
        yaw
    )

    for x in [-1.35, -0.45, 0.45, 1.35]:

        box(
            "dark",
            local(base, yaw, x, 0, 12.25),
            [0.35, 0.25, 0.24],
            yaw
        )

        box(
            "light",
            local(
                base, yaw,
                x, -side*0.26, 12.25
            ),
            [0.28, 0.02, 0.18],
            yaw
        )

    stats["floodlights"] += 1


# ============================================
# 7. Premium advertising textures
# ============================================

font_path = Path(
    "/System/Library/Fonts/Supplemental/Arial Bold.ttf"
)

assert font_path.exists(), "Arial font not found"

font = ImageFont.truetype(
    str(font_path), 108
)

small_font = ImageFont.truetype(
    str(font_path), 35
)

BANNERS = [
    ("MONZA", (165, 15, 22)),
    ("F1 AUTONOMOUS", (15, 24, 38)),
    ("MOTORSPORT", (15, 58, 125)),
    ("RACE TECHNOLOGY", (20, 95, 65)),
    ("GRAND PRIX", (155, 23, 36)),
    ("DYNAMIC MPC", (22, 30, 48))
]

for n, (text, background) in enumerate(BANNERS):

    image = Image.new(
        "RGB", (1024, 256), background
    )

    draw = ImageDraw.Draw(image)

    draw.rectangle(
        (10, 10, 1014, 246),
        outline="white",
        width=5
    )

    draw.text(
        (512, 115),
        text,
        font=font,
        fill="white",
        anchor="mm"
    )

    draw.text(
        (512, 208),
        "AUTONOMOUS RACING CIRCUIT",
        font=small_font,
        fill="white",
        anchor="mm"
    )

    path = TEXTURES / f"final_banner_{n}.png"

    image.save(path)

    ET.SubElement(asset, "texture", {
        "name": f"final_banner_tex_{n}",
        "type": "2d",
        "file": str(path)
    })

    ET.SubElement(asset, "material", {
        "name": f"final_banner_mat_{n}",
        "texture": f"final_banner_tex_{n}",
        "rgba": "1 1 1 1",
        "specular": "0",
        "emission": "0.1"
    })


# Double-sided board with separately
# oriented UV coordinates on each face.

board_path = MESHES / "advertising_board.obj"

board_path.write_text("""
v -3 -0.06 -0.75
v 3 -0.06 -0.75
v 3 -0.06 0.75
v -3 -0.06 0.75
v -3 0.06 -0.75
v 3 0.06 -0.75
v 3 0.06 0.75
v -3 0.06 0.75
vt 0 0
vt 1 0
vt 1 1
vt 0 1
f 1/1 2/2 3/3
f 1/1 3/3 4/4
f 5/2 8/3 7/4
f 5/2 7/4 6/1
""".strip() + "\n")

ET.SubElement(asset, "mesh", {
    "name": "final_advertising_mesh",
    "file": str(board_path),
    "inertia": "shell"
})

for s in np.arange(120, 5600, 220):

    i = track_index(s)

    side = 1 if rng.random() > 0.5 else -1

    p = track_position(i, side, 8.0)

    if not safe_position(
        p, 3.1, clearance=2.0
    ):
        continue

    occupied.append((p.copy(), 3.1))

    yaw = heading[i]

    n = stats["advertising_boards"]

    ET.SubElement(world, "geom", {
        "name": f"final_advertising_{n}",
        "type": "mesh",
        "mesh": "final_advertising_mesh",
        "material": (
            f"final_banner_mat_{n % len(BANNERS)}"
        ),
        "pos": fmt([p[0], p[1], 2.1]),
        "quat": quat(yaw),
        "group": "3",
        "contype": "0",
        "conaffinity": "0"
    })

    for x in [-2.5, 2.5]:

        box(
            "metal",
            local(
                [p[0], p[1], 0],
                yaw, x, 0, 1
            ),
            [0.08, 0.08, 1],
            yaw
        )

    stats["advertising_boards"] += 1


# ============================================
# 8. Register batched scenery
# ============================================

print()
print("GENERATING FINAL VISUAL MESHES")
print("=" * 60)

total_triangles = 0
batch_count = 0

for color, builder in batches.items():

    if not builder.faces:
        continue

    name = f"final_scenery_{color}"

    path = builder.save(name)

    ET.SubElement(asset, "mesh", {
        "name": name + "_mesh",
        "file": str(path),
        "inertia": "shell"
    })

    ET.SubElement(world, "geom", {
        "name": name,
        "type": "mesh",
        "mesh": name + "_mesh",
        "rgba": PALETTE[color],
        "group": "3",
        "contype": "0",
        "conaffinity": "0"
    })

    total_triangles += len(builder.faces)
    batch_count += 1

    print(
        color,
        "| triangles:",
        len(builder.faces)
    )


# ============================================
# Save final environment
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

print()
print("MONZA FINAL ENVIRONMENT GENERATED")
print("=" * 60)

for name, count in stats.items():
    print(f"{name}: {count}")

print("Batched scenery meshes:", batch_count)
print("Additional scenery triangles:", total_triangles)

print()
print("Existing speed signs: PRESERVED")
print("Existing trees: PRESERVED")
print("Grass and bushes: PRESERVED")
print("Asphalt and kerbs: PRESERVED")
print("Physical barriers: PRESERVED")
print("Additional collision geometries: 0")
print("Vehicle physics: UNCHANGED")
print("Dynamic MPC: UNCHANGED")
print("Premium model: PRESERVED")
print()
print("Generated:", OUTPUT)
