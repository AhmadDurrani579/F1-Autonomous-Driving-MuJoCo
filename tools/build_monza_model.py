import math
import csv
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

SOURCE = ROOT / "models/formula1_yas_marina_flat_test.xml"
OUTPUT = ROOT / "models/formula1_monza.xml"

REFERENCE = ROOT / "tracks/monza/monza_mpc.csv"
ROAD_MESH = ROOT / "assets/worlds/monza/meshes/road.obj"

assert SOURCE.exists()
assert REFERENCE.exists()
assert ROAD_MESH.exists()

parser = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)

tree = ET.parse(SOURCE, parser=parser)
root = tree.getroot()

root.set("model", "F1_Monza_Native")

asset = root.find("asset")
worldbody = root.find("worldbody")

assert asset is not None
assert worldbody is not None

# ============================================
# Remove old track support plane
# ============================================

old_plane = worldbody.find(
    "./geom[@name='temporary_road_support']"
)

assert old_plane is not None

old_ground_z = float(
    old_plane.get("pos").split()[2]
)

worldbody.remove(old_plane)

# ============================================
# Monza spawn position
# ============================================

with REFERENCE.open() as file:
    spawn = next(csv.DictReader(file))

x = float(spawn["x"])
y = float(spawn["y"])
yaw = float(spawn["heading"])

chassis = worldbody.find(
    "./body[@name='chassis']"
)

assert chassis is not None

old_z = float(
    chassis.get("pos").split()[2]
)

road_z = 0.0
spawn_z = road_z + old_z - old_ground_z

chassis.set(
    "pos",
    f"{x:.8f} {y:.8f} {spawn_z:.8f}"
)

chassis.set(
    "quat",
    f"{math.cos(yaw / 2):.10f} "
    f"0 0 {math.sin(yaw / 2):.10f}"
)

# ============================================
# Grass material
# ============================================

ET.SubElement(
    asset,
    "material",
    {
        "name": "monza_grass_material",
        "rgba": "0.20 0.35 0.15 1",
        "specular": "0.0",
        "shininess": "0.0"
    }
)

# ============================================
# Asphalt material
# ============================================

ET.SubElement(
    asset,
    "material",
    {
        "name": "monza_asphalt_material",
        "rgba": "0.15 0.16 0.18 1",
        "specular": "0.05",
        "shininess": "0.1"
    }
)

# ============================================
# Road visual mesh
# ============================================

ET.SubElement(
    asset,
    "mesh",
    {
        "name": "monza_road_mesh",
        "inertia": "shell",
        "file": str(ROAD_MESH)
    }
)

# ============================================
# Continuous physical ground
# Preserve existing contact configuration
# ============================================

ground = dict(old_plane.attrib)

ground.update({
    "name": "monza_ground",
    "pos": "0 0 0",
    "size": "2500 2500 0.1",
    "material": "monza_grass_material",
    "rgba": "0.20 0.35 0.15 1"
})

ET.SubElement(worldbody, "geom", ground)

# ============================================
# Visual asphalt surface
# No physical collisions
# ============================================

ET.SubElement(
    worldbody,
    "geom",
    {
        "name": "monza_asphalt",
        "type": "mesh",
        "mesh": "monza_road_mesh",
        "material": "monza_asphalt_material",
        "pos": "0 0 0.002",
        "group": "2",
        "contype": "0",
        "conaffinity": "0"
    }
)

# ============================================
# Save new model
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

print()
print("MONZA NATIVE MODEL CREATED")
print("=" * 60)
print("Model:", OUTPUT)
print(f"Spawn X: {x:.8f}")
print(f"Spawn Y: {y:.8f}")
print(f"Spawn Z: {spawn_z:.8f}")
print(f"Heading: {yaw:.8f}")
print("Physical ground: continuous plane")
print("Road mesh collision: DISABLED")
print("Original vehicle: PRESERVED")
print("Original sensors: PRESERVED")
print("Dynamic MPC: UNCHANGED")
print("Yas Marina: PRESERVED")
