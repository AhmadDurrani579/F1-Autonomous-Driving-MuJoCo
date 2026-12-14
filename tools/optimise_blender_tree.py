import bpy
from pathlib import Path

ROOT = Path.cwd()

OUTPUT = (
    ROOT / "assets/worlds/monza/realistic/"
    "trees/tree_small_02_optimised"
)

OUTPUT.mkdir(parents=True, exist_ok=True)

TARGET_TRIANGLES = 30000

# ============================================
# Restore collection and view-layer visibility
# ============================================

def enable_collection(layer):

    layer.exclude = False
    layer.hide_viewport = False

    layer.collection.hide_viewport = False
    layer.collection.hide_select = False

    for child in layer.children:
        enable_collection(child)


view_layer = bpy.context.view_layer

enable_collection(
    view_layer.layer_collection
)

view_layer.update()

for obj in bpy.context.scene.objects:

    if obj.type != "MESH":
        continue

    obj.hide_viewport = False
    obj.hide_select = False

    if obj.name in view_layer.objects:
        obj.hide_set(False)

view_layer.update()

missing = [
    obj.name
    for obj in bpy.context.scene.objects
    if obj.type == "MESH"
    and obj.name not in view_layer.objects
]

if missing:
    raise RuntimeError(
        "Objects still excluded: " + str(missing)
    )

print("VIEW LAYER VISIBILITY: RESTORED")
print("Accessible objects:", len(view_layer.objects))



objects = [
    obj for obj in bpy.context.scene.objects
    if obj.type == "MESH"
]

assert objects, "No mesh objects found"

# ============================================
# Triangle counting
# ============================================

def triangle_count(obj):

    depsgraph = (
        bpy.context.evaluated_depsgraph_get()
    )

    evaluated = obj.evaluated_get(depsgraph)

    mesh = evaluated.to_mesh()

    mesh.calc_loop_triangles()

    count = len(mesh.loop_triangles)

    evaluated.to_mesh_clear()

    return count


original_counts = {
    obj.name: triangle_count(obj)
    for obj in objects
}

original_total = sum(original_counts.values())

print()
print("TREE OPTIMISATION")
print("=" * 60)

print("Original triangles:", original_total)
print("Target triangles:", TARGET_TRIANGLES)

ratio = min(
    1.0,
    TARGET_TRIANGLES / original_total
)

print("Decimation ratio:", ratio)

# ============================================
# Optimise each mesh object
# ============================================

for obj in objects:

    before = original_counts[obj.name]

    if before == 0:
        continue

    print()
    print("Processing:", obj.name)
    print("Before:", before)

    bpy.ops.object.select_all(action="DESELECT")

    obj.hide_set(False)
    obj.hide_viewport = False
    obj.select_set(True)

    bpy.context.view_layer.objects.active = obj

    # Convert evaluated modifiers into mesh data.

    bpy.ops.object.convert(target="MESH")

    obj = bpy.context.view_layer.objects.active

    if before > 100:

        modifier = obj.modifiers.new(
            name="MuJoCo_Optimisation",
            type="DECIMATE"
        )

        modifier.decimate_type = "COLLAPSE"
        modifier.ratio = ratio
        modifier.use_collapse_triangulate = True

        bpy.ops.object.modifier_apply(
            modifier=modifier.name
        )

    after = triangle_count(obj)

    print("After:", after)

    print(
        "Reduction:",
        f"{100 * (1 - after/before):.2f}%"
    )

    print("UV layers:", len(obj.data.uv_layers))

# ============================================
# Resize image textures
# ============================================

print()
print("TEXTURE OPTIMISATION")
print("=" * 60)

MAX_RESOLUTION = 1024

for image in bpy.data.images:

    if image.source != "FILE":
        continue

    width, height = image.size

    if width == 0 or height == 0:
        continue

    if max(width, height) > MAX_RESOLUTION:

        scale = (
            MAX_RESOLUTION / max(width, height)
        )

        new_width = max(1, round(width * scale))
        new_height = max(1, round(height * scale))

        image.scale(new_width, new_height)

        print(
            image.name,
            f"{width}x{height}",
            "->",
            f"{new_width}x{new_height}"
        )

# Preserve textures inside optimised Blender file.

bpy.ops.file.pack_all()

# ============================================
# Final statistics
# ============================================

final_objects = [
    obj for obj in bpy.context.scene.objects
    if obj.type == "MESH"
]

final_total = sum(
    triangle_count(obj)
    for obj in final_objects
)

print()
print("FINAL OPTIMISATION STATISTICS")
print("=" * 60)

print("Original triangles:", original_total)
print("Optimised triangles:", final_total)

print(
    "Total reduction:",
    f"{100 * (1-final_total/original_total):.2f}%"
)

print("Mesh objects:", len(final_objects))

# ============================================
# Save optimised asset separately
# ============================================

output_file = OUTPUT / "tree_small_02_lod0.blend"

bpy.ops.wm.save_as_mainfile(
    filepath=str(output_file)
)

print()
print("Optimised asset:", output_file)
print("Original asset: PRESERVED")
print("TREE OPTIMISATION COMPLETE")
