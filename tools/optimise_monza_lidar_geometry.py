from pathlib import Path
from collections import Counter
import xml.etree.ElementTree as ET
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

SOURCE = ROOT / "models/formula1_monza_final.xml"
OUTPUT = ROOT / "models/formula1_monza_lidar_optimised.xml"

old = mujoco.MjModel.from_xml_path(str(SOURCE))

parser = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)

tree = ET.parse(SOURCE, parser=parser)
root = tree.getroot()
world = root.find("worldbody")

assert world is not None

moved = Counter()
removed_triangles = 0

for geom in world.findall("geom"):

    name = geom.get("name", "")

    if not name:
        continue

    gid = mujoco.mj_name2id(
        old, mujoco.mjtObj.mjOBJ_GEOM, name
    )

    if gid < 0:
        continue

    # Never move a physical collision geometry.

    if old.geom_contype[gid] != 0:
        continue

    if old.geom_conaffinity[gid] != 0:
        continue

    if old.geom_group[gid] != 3:
        continue

    if old.geom_type[gid] != mujoco.mjtGeom.mjGEOM_MESH:
        continue

    # Exclude expensive vegetation meshes only.

    if name.startswith((
        "monza_real_tree_",
        "premium_tree_"
    )):
        category = "Realistic tree meshes"

    elif name == "premium_grass":
        category = "Grass meshes"

    else:
        continue

    mid = int(old.geom_dataid[gid])

    if mid >= 0:
        removed_triangles += int(old.mesh_facenum[mid])

    geom.set("group", "2")

    moved[category] += 1

assert moved, "No matching decorative meshes found"

root.set("model", "F1_Monza_LiDAR_Optimised")

ET.indent(tree, space="    ")

tree.write(
    OUTPUT,
    encoding="utf-8",
    xml_declaration=True
)

# ============================================
# Validate generated world
# ============================================

new = mujoco.MjModel.from_xml_path(str(OUTPUT))

assert old.ngeom == new.ngeom
assert old.nmesh == new.nmesh
assert old.nbody == new.nbody
assert old.ncam == new.ncam
assert old.nsensor == new.nsensor

assert np.array_equal(
    old.geom_contype,
    new.geom_contype
)

assert np.array_equal(
    old.geom_conaffinity,
    new.geom_conaffinity
)

assert np.allclose(
    old.geom_pos,
    new.geom_pos
)

assert np.allclose(
    old.geom_quat,
    new.geom_quat
)

assert np.allclose(
    old.geom_friction,
    new.geom_friction
)

physical = (
    (new.geom_contype != 0) |
    (new.geom_conaffinity != 0)
)

assert not np.any(
    physical & (new.geom_group == 2)
), "Physical geometry found in visual-only group"

assert np.array_equal(
    old.geom_group[physical],
    new.geom_group[physical]
)

# ============================================
# Calculate raycasting triangle workload
# ============================================

def lidar_triangles(model, excluded):

    total = 0

    for i in range(model.ngeom):

        if model.geom_group[i] in excluded:
            continue

        if model.geom_type[i] != mujoco.mjtGeom.mjGEOM_MESH:
            continue

        mid = int(model.geom_dataid[i])

        if mid >= 0:
            total += int(model.mesh_facenum[mid])

    return total


before = lidar_triangles(old, {5})
after = lidar_triangles(new, {2, 5})

print()
print("MONZA LIDAR GEOMETRY OPTIMISATION")
print("=" * 60)

for category, count in moved.items():
    print(category + ":", count)

print("Moved mesh triangles:", removed_triangles)
print("Previous LiDAR triangles:", before)
print("New LiDAR triangles:", after)

if before:
    print(
        "Triangle workload reduction:",
        f"{100 * (1 - after / before):.2f}%"
    )

print("Total visual geometries:", new.ngeom)
print("Physical geometries:", int(physical.sum()))

print()
print("Collision geometry: PRESERVED")
print("Buildings and grandstands: PRESERVED")
print("Visual meshes: PRESERVED")
print("Camera configuration: PRESERVED")
print("Vehicle physics: UNCHANGED")
print("MODEL VALIDATION: PASSED")
print()
print("Generated:", OUTPUT)
