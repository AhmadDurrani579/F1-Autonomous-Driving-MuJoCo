
import math
import xml.etree.ElementTree as ET
from pathlib import Path


# ============================================
# Configuration
# ============================================

ROOT = Path.home() / "projects/F1-MuJoCo"

SOURCE = ROOT / "models/formula1_custom.xml"

OUTPUT = ROOT / "models/formula1_yas_marina.xml"


# Yas Marina starting position.

START_X = -116.33596725
START_Y = 52.41561821

ROAD_Z = -2.0

START_HEADING = 0.21097245

CHASSIS_CLEARANCE = 0.01

START_Z = ROAD_Z + CHASSIS_CLEARANCE


# ============================================
# Load original vehicle model
# ============================================

if not SOURCE.exists():
    raise FileNotFoundError(SOURCE)

parser = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)

tree = ET.parse(SOURCE, parser=parser)

root = tree.getroot()

root.set("model", "F1_Yas_Marina")

asset = root.find("asset")
worldbody = root.find("worldbody")

if asset is None or worldbody is None:
    raise RuntimeError("Invalid source model")

chassis = worldbody.find(
    "./body[@name='chassis']"
)

if chassis is None:
    raise RuntimeError("Chassis body not found")


# ============================================
# Remove previous racing environment
# ============================================

removed_objects = 0

for element in list(worldbody):

    # Preserve the complete vehicle hierarchy.

    if element is chassis:
        continue

    # Preserve existing lighting.

    if element.tag == "light":
        continue

    # Remove previous track, ground, scenery,
    # external cameras and static objects.

    worldbody.remove(element)

    removed_objects += 1


# ============================================
# Remove previous custom track assets
# ============================================

removed_assets = 0

for element in list(asset):

    name = element.get("name", "")

    if name.startswith("custom_"):

        asset.remove(element)

        removed_assets += 1


# ============================================
# Position Formula 1 vehicle
# ============================================

qw = math.cos(START_HEADING / 2.0)
qz = math.sin(START_HEADING / 2.0)

chassis.set(
    "pos",
    f"{START_X:.8f} "
    f"{START_Y:.8f} "
    f"{START_Z:.8f}"
)

chassis.set(
    "quat",
    f"{qw:.10f} 0 0 {qz:.10f}"
)


# ============================================
# Temporary physical support
# ============================================

# This supports the stationary vehicle only.
# Full elevation-aware collision geometry
# will be implemented separately.

ET.SubElement(
    worldbody,
    "geom",
    {
        "name": "temporary_road_support",
        "type": "plane",
        "pos": f"0 0 {ROAD_Z}",
        "size": "2500 2500 0.1",
        "friction": "1.2 0.005 0.0001",
        "rgba": "0 0 0 0",
        "contype": "1",
        "conaffinity": "1",
        "group": "4"
    }
)


# ============================================
# Rear vehicle camera
# ============================================

# Vehicle-local coordinates.
# Camera is positioned behind the chassis
# and slightly above the vehicle.

ET.SubElement(
    chassis,
    "camera",
    {
        "name": "yas_marina_chase",
        "mode": "fixed",
        "pos": "-9 0 3.5",
        "xyaxes": "0 -1 0 0.30 0 0.953939",
        "fovy": "65"
    }
)


# ============================================
# External vehicle inspection camera
# ============================================

ET.SubElement(
    chassis,
    "camera",
    {
        "name": "yas_marina_side",
        "mode": "fixed",
        "pos": "-6 -8 3",
        "xyaxes": "0.8 -0.6 0 0.168 0.224 0.96",
        "fovy": "60"
    }
)


# ============================================
# Aerial circuit camera
# ============================================

ET.SubElement(
    worldbody,
    "camera",
    {
        "name": "yas_marina_aerial",
        "pos": "0 170 1800",
        "quat": "1 0 0 0",
        "fovy": "60"
    }
)


# ============================================
# Default view configuration
# ============================================

visual = root.find("visual")

if visual is None:
    visual = ET.SubElement(root, "visual")

global_view = visual.find("global")

if global_view is None:
    global_view = ET.SubElement(
        visual, "global"
    )

global_view.set("azimuth", "135")
global_view.set("elevation", "-25")

visual_map = visual.find("map")

if visual_map is None:
    visual_map = ET.SubElement(
        visual, "map"
    )

visual_map.set("znear", "0.01")
visual_map.set("zfar", "2000")

statistic = root.find("statistic")

if statistic is None:
    statistic = ET.SubElement(
        root, "statistic"
    )

statistic.set(
    "center",
    f"{START_X} {START_Y} {ROAD_Z}"
)

statistic.set("extent", "10")


# ============================================
# Preserve vehicle configuration
# ============================================

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)


# ============================================
# Results
# ============================================

print("YAS MARINA VEHICLE INTEGRATION")
print("=" * 60)

print("Removed old world objects:", removed_objects)
print("Removed old track assets:", removed_assets)

print()
print("Vehicle starting position:")
print(f"X: {START_X:.6f} m")
print(f"Y: {START_Y:.6f} m")
print(f"Z: {START_Z:.6f} m")

print(
    f"Heading: "
    f"{math.degrees(START_HEADING):.6f} degrees"
)

print()
print("Chassis hierarchy: PRESERVED")
print("Vehicle mesh assets: PRESERVED")
print("Sensors: PRESERVED")
print("Actuators: PRESERVED")
print("Original XML: PRESERVED")
print("Temporary support plane: CREATED")
print("Chase camera: CREATED")
print("Side camera: CREATED")

print()
print("Generated model:", OUTPUT)
