import bpy

from collections import Counter
from mathutils import Vector

print()
print("=" * 60)
print("BLENDER TREE ASSET INSPECTION")
print("=" * 60)

print("Blender version:", bpy.app.version_string)

total_vertices = 0
total_triangles = 0

bounds = []

depsgraph = bpy.context.evaluated_depsgraph_get()

for obj in bpy.context.scene.objects:

    if obj.type != "MESH":
        continue

    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.to_mesh()

    mesh.calc_loop_triangles()

    vertices = len(mesh.vertices)
    triangles = len(mesh.loop_triangles)

    total_vertices += vertices
    total_triangles += triangles

    print()
    print("OBJECT:", obj.name)
    print("Vertices:", vertices)
    print("Triangles:", triangles)
    print("UV layers:", len(mesh.uv_layers))

    print(
        "Dimensions:",
        [round(v, 4) for v in obj.dimensions]
    )

    print(
        "Scale:",
        [round(v, 4) for v in obj.scale]
    )

    material_counts = Counter(
        tri.material_index
        for tri in mesh.loop_triangles
    )

    print("Materials:")

    for index, material in enumerate(mesh.materials):

        if material is None:
            continue

        print(
            "  ",
            index,
            material.name,
            "| triangles:",
            material_counts[index]
        )

        if material.use_nodes:

            for node in material.node_tree.nodes:

                if (
                    node.type == "TEX_IMAGE"
                    and node.image
                ):

                    print(
                        "     Texture:",
                        node.image.name,
                        "| resolution:",
                        list(node.image.size)
                    )

    for corner in evaluated.bound_box:

        bounds.append(
            evaluated.matrix_world @ Vector(corner)
        )

    evaluated.to_mesh_clear()

print()
print("=" * 60)
print("TOTAL ASSET STATISTICS")
print("=" * 60)

print("Total vertices:", total_vertices)
print("Total triangles:", total_triangles)

if bounds:

    minimum = [
        min(v[i] for v in bounds)
        for i in range(3)
    ]

    maximum = [
        max(v[i] for v in bounds)
        for i in range(3)
    ]

    print("Minimum bounds:", minimum)
    print("Maximum bounds:", maximum)

    print(
        "Tree height:",
        round(maximum[2] - minimum[2], 3),
        "m"
    )

print()
print("ASSET INSPECTION COMPLETE")
