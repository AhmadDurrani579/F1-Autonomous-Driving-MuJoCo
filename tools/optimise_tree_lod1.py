import bpy
from pathlib import Path

ROOT = Path.cwd()

OUTPUT = (
    ROOT / "assets/worlds/monza/realistic/"
    "trees/tree_small_02_mujoco"
)

OUTPUT.mkdir(parents=True, exist_ok=True)

TARGET_TRIANGLES = 15000
OBJECT_NAME = "tree_small_02_LOD1"

# ============================================
# Enable collection visibility
# ============================================

def enable_collection(layer):

    layer.exclude = False
    layer.hide_viewport = False
    layer.collection.hide_viewport = False
    layer.collection.hide_select = False

    for child in layer.children:
        enable_collection(child)


view = bpy.context.view_layer

enable_collection(view.layer_collection)

view.update()

source = bpy.data.objects.get(OBJECT_NAME)

assert source is not None
assert source.type == "MESH"

source.hide_viewport = False
source.hide_select = False
source.hide_set(False)

# ============================================
# Create independent working copy
# ============================================

obj = source.copy()
obj.data = source.data.copy()

obj.name = "monza_tree_optimised"

bpy.context.scene.collection.objects.link(obj)

obj.parent = None
obj.matrix_world = source.matrix_world.copy()

obj.hide_viewport = False
obj.hide_select = False
obj.hide_set(False)

bpy.ops.object.select_all(action="DESELECT")

obj.select_set(True)
view.objects.active = obj

bpy.ops.object.convert(target="MESH")

obj = view.objects.active

# ============================================
# Count triangles
# ============================================

def count_triangles(mesh):

    mesh.calc_loop_triangles()

    return len(mesh.loop_triangles)


before = count_triangles(obj.data)

print()
print("LOD1 TARGETED OPTIMISATION")
print("=" * 60)

print("Selected source:", OBJECT_NAME)
print("Original triangles:", before)
print("Target triangles:", TARGET_TRIANGLES)

# ============================================
# Apply decimation
# ============================================

modifier = obj.modifiers.new(
    name="MuJoCo_Decimate",
    type="DECIMATE"
)

modifier.decimate_type = "COLLAPSE"

modifier.ratio = min(
    1.0,
    TARGET_TRIANGLES / before
)

modifier.use_collapse_triangulate = True

bpy.ops.object.modifier_apply(
    modifier=modifier.name
)

after = count_triangles(obj.data)

print("Optimised triangles:", after)

print(
    "Reduction:",
    f"{100 * (1 - after / before):.2f}%"
)

print("UV layers:", len(obj.data.uv_layers))

# ============================================
# Export only the optimised object
# ============================================

bpy.ops.object.select_all(action="DESELECT")

obj.select_set(True)
view.objects.active = obj

bpy.ops.wm.obj_export(
    filepath=str(OUTPUT / "monza_tree.obj"),
    export_selected_objects=True,
    export_uv=True,
    export_normals=True,
    export_materials=True,
    export_triangulated_mesh=True,
    apply_modifiers=True,
    forward_axis="NEGATIVE_Y",
    up_axis="Z"
)

print()
print("MATERIAL ASSIGNMENTS")
print("=" * 60)

for material in obj.data.materials:

    if material is None:
        continue

    print("Material:", material.name)

    if material.use_nodes:

        for node in material.node_tree.nodes:

            if node.type == "TEX_IMAGE" and node.image:

                print(
                    "  Texture:",
                    node.image.name
                )

print()
print("Exported:", OUTPUT / "monza_tree.obj")
print("Original asset: PRESERVED")
print("Duplicate tree models: EXCLUDED")
print("LOD1 OPTIMISATION COMPLETE")
