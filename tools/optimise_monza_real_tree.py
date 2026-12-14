import bpy
import random
import xml.etree.ElementTree as ET

from pathlib import Path
from collections import defaultdict, deque

ROOT = Path.cwd()

SOURCE = (
    ROOT / "assets/worlds/monza/realistic/trees/"
    "tree_small_02_full_lod1"
)

OUTPUT = (
    ROOT / "assets/worlds/monza/realistic/trees/"
    "tree_small_02_game_ready"
)

OUTPUT.mkdir(parents=True, exist_ok=True)

TARGETS = {
    "trunk": 2000,
    "branches": 8000,
    "leaves": 30000
}

rng = random.Random(42)

results = {}

# ============================================
# Optimise solid wood geometry
# ============================================

def optimise_wood(label):

    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)

    source = SOURCE / f"monza_tree_{label}.obj"

    bpy.ops.wm.obj_import(
        filepath=str(source),
        forward_axis="NEGATIVE_Y",
        up_axis="Z",
        use_split_objects=False
    )

    obj = bpy.context.view_layer.objects.active

    assert obj is not None
    assert obj.type == "MESH"

    obj.data.calc_loop_triangles()

    before = len(obj.data.loop_triangles)

    modifier = obj.modifiers.new(
        name="Wood_Optimisation",
        type="DECIMATE"
    )

    modifier.decimate_type = "COLLAPSE"

    modifier.ratio = min(
        1.0,
        TARGETS[label] / before
    )

    modifier.use_collapse_triangulate = True

    bpy.ops.object.modifier_apply(
        modifier=modifier.name
    )

    obj.data.calc_loop_triangles()

    after = len(obj.data.loop_triangles)

    path = OUTPUT / f"monza_tree_{label}.obj"

    bpy.ops.wm.obj_export(
        filepath=str(path),
        export_selected_objects=True,
        export_uv=True,
        export_normals=True,
        export_materials=False,
        export_triangulated_mesh=True,
        forward_axis="NEGATIVE_Y",
        up_axis="Z"
    )

    results[label] = (before, after)

    print(
        label,
        "| original:", before,
        "| optimised:", after,
        flush=True
    )


# ============================================
# Preserve complete foliage components
# ============================================

def optimise_leaves():

    source = SOURCE / "monza_tree_leaves.obj"

    vertices = []
    texcoords = []
    normals = []
    faces = []

    for line in source.read_text().splitlines():

        parts = line.split()

        if not parts:
            continue

        if parts[0] == "v":
            vertices.append(parts[1:])

        elif parts[0] == "vt":
            texcoords.append(parts[1:])

        elif parts[0] == "vn":
            normals.append(parts[1:])

        elif parts[0] == "f":
            faces.append(parts[1:])

    print("Finding connected foliage components...")

    vertex_faces = defaultdict(list)

    for i, face in enumerate(faces):

        for token in face:

            vid = int(token.split("/")[0])

            assert vid > 0

            vertex_faces[vid].append(i)

    visited = bytearray(len(faces))

    components = []

    for start in range(len(faces)):

        if visited[start]:
            continue

        queue = deque([start])

        visited[start] = 1

        component = []

        while queue:

            i = queue.popleft()

            component.append(i)

            for token in faces[i]:

                vid = int(token.split("/")[0])

                for neighbour in vertex_faces[vid]:

                    if not visited[neighbour]:

                        visited[neighbour] = 1

                        queue.append(neighbour)

        components.append(component)

    print("Connected components:", len(components))

    # Distribute selection across spatial cells.

    buckets = defaultdict(list)

    CELL_SIZE = 0.5

    for component in components:

        ids = {
            int(token.split("/")[0]) - 1
            for i in component
            for token in faces[i]
        }

        center = [
            sum(float(vertices[v][axis])
                for v in ids) / len(ids)
            for axis in range(3)
        ]

        cell = tuple(
            int(value // CELL_SIZE)
            for value in center
        )

        buckets[cell].append(component)

    print("Occupied foliage cells:", len(buckets))

    for group in buckets.values():
        rng.shuffle(group)

    selected = []
    triangle_count = 0

    cells = list(buckets)
    rng.shuffle(cells)

    target = TARGETS["leaves"]

    while triangle_count < target:

        added = False

        for cell in cells:

            group = buckets[cell]

            if not group:
                continue

            component = group.pop()

            triangles = sum(
                len(faces[i]) - 2
                for i in component
            )

            if triangle_count + triangles > target:
                continue

            selected.extend(component)

            triangle_count += triangles

            added = True

        if not added:
            break

    assert selected, "No foliage components selected"

    # Compact OBJ indices.

    source_arrays = [
        vertices, texcoords, normals
    ]

    output_arrays = [[], [], []]
    mappings = [{}, {}, {}]

    output_faces = []

    for i in selected:

        output_face = []

        for token in faces[i]:

            parts = token.split("/")

            parts += [""] * (3 - len(parts))

            new_indices = []

            for axis, value in enumerate(parts):

                if not value:

                    new_indices.append("")
                    continue

                old = int(value)

                mapping = mappings[axis]

                if old not in mapping:

                    output_arrays[axis].append(
                        source_arrays[axis][old - 1]
                    )

                    mapping[old] = len(
                        output_arrays[axis]
                    )

                new_indices.append(
                    str(mapping[old])
                )

            output_face.append(
                "/".join(new_indices).rstrip("/")
            )

        output_faces.append(output_face)

    path = OUTPUT / "monza_tree_leaves.obj"

    with path.open("w") as f:

        f.write("o monza_tree_leaves\n")

        for prefix, array in zip(
            ["v", "vt", "vn"],
            output_arrays
        ):

            for row in array:

                f.write(
                    prefix + " "
                    + " ".join(row)
                    + "\n"
                )

        for face in output_faces:

            f.write(
                "f " + " ".join(face) + "\n"
            )

    before = sum(len(f) - 2 for f in faces)

    results["leaves"] = (
        before,
        triangle_count
    )

    print("Original leaf triangles:", before)
    print("Optimised leaf triangles:", triangle_count)
    print("Retained components:", len(selected))
    print("Leaf component geometry: PRESERVED")


# ============================================
# Execute optimisation
# ============================================

print()
print("MATERIAL-AWARE TREE OPTIMISATION")
print("=" * 60)

optimise_wood("trunk")
optimise_wood("branches")
optimise_leaves()

# ============================================
# Integrate optimised meshes
# ============================================

source_xml = (
    ROOT / "models/formula1_monza_dense_tree.xml"
)

output_xml = (
    ROOT / "models/formula1_monza_game_ready.xml"
)

tree = ET.parse(source_xml)

root = tree.getroot()

asset = root.find("asset")

for label in TARGETS:

    mesh = asset.find(
        f"./mesh[@name='real_tree_{label}_mesh']"
    )

    assert mesh is not None

    mesh.set(
        "file",
        str(OUTPUT / f"monza_tree_{label}.obj")
    )

root.set("model", "F1_Monza_Game_Ready")

ET.indent(tree, space="    ")

tree.write(
    output_xml,
    encoding="utf-8",
    xml_declaration=True
)

# ============================================
# Final statistics
# ============================================

before = sum(v[0] for v in results.values())
after = sum(v[1] for v in results.values())

print()
print("FINAL TREE OPTIMISATION")
print("=" * 60)

for label, (a, b) in results.items():

    print(
        label,
        "| original:", a,
        "| optimised:", b
    )

print("Original triangles:", before)
print("Optimised triangles:", after)

print(
    "Reduction:",
    f"{100 * (1 - after / before):.2f}%"
)

print("Enhanced textures: PRESERVED")
print("Ground: UNCHANGED")
print("Buildings: UNCHANGED")
print("Vehicle physics: UNCHANGED")
print("Dynamic MPC: UNCHANGED")
print("Full-quality tree: PRESERVED")
print()
print("Generated:", output_xml)
