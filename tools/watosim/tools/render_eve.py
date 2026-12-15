# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Render EVE foreground and shadow plates in a fixed chase camera using Blender.

Run using Python 3.11 with bpy 4.5, NumPy 1.26 and SciPy. Supply Kia geometry
from src/interfacing/eve_description/meshes/kia_soul_ev.stl in the WATO checkout.
Coordinates use metres, +X forward, +Y left, +Z up. Pitch is positive downward in degrees.
The sensor housings and livery are visual approximations. Do not use the chase
plates as simulated camera measurements. Lighting and reflections are fixed.

A standalone reproduction from the project root, with WATO pointing at the checkout

    uv run --no-project --python 3.11 --with bpy==4.5.17 --with numpy==1.26.4 \
        --with scipy==1.17.1 python tools/render_eve.py \
        "$WATO/src/interfacing/eve_description/meshes/kia_soul_ev.stl" runs/plates

Overlay shadow.png and then eve.png using straight alpha over the chase background.
The default projection has a centred principal point and square pixels. Regenerate
both plates whenever the field of view or camera transform relative to EVE changes.

"""

import argparse
import hashlib
import math
from pathlib import Path

import bpy
import numpy as np
import scipy.sparse as sp
from mathutils import Matrix, Vector

SHA = "574692c77ba6d43de9f97e60fd39fe702a4a96a3cabda797f17d63ce957d43ca"


def material(name, color, roughness, metal=0, coat=0, emission=0):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1)
    bsdf.inputs["Metallic"].default_value = metal
    bsdf.inputs["Roughness"].default_value = roughness
    bsdf.inputs["Coat Weight"].default_value = coat
    bsdf.inputs["Coat Roughness"].default_value = 0.09
    bsdf.inputs["Emission Color"].default_value = (*color, 1)
    bsdf.inputs["Emission Strength"].default_value = emission
    return mat


def finishes():
    return {
        "pearl": material("Pearl white", (0.81, 0.825, 0.8), 0.255, 0.21, 0.55),
        "glass": material("Solar tint", (0.008, 0.017, 0.025), 0.095, 0.38, 0.4),
        "rubber": material("Rubber", (0.014, 0.015, 0.016), 0.79),
        "trim": material("Trim", (0.019, 0.022, 0.027), 0.37, 0.12),
        "piano": material("Piano black", (0.007, 0.009, 0.013), 0.19, 0.26, 0.45),
        "alloy": material("Bright alloy", (0.61, 0.65, 0.68), 0.205, 0.85, 0.18),
        "rail": material("Extruded aluminium", (0.185, 0.2, 0.224), 0.29, 0.72),
        "red": material("Lamp", (0.36, 0.004, 0.009), 0.195, 0.31, 0.65, 0.08),
        "ruby": material("LED", (0.83, 0.004, 0.0015), 0.16, 0.19, 0.68, 0.22),
        "ink": material("Navy", (0.012, 0.036, 0.11), 0.35, 0.06),
        "lens": material("Lens", (0.011, 0.025, 0.042), 0.075, 0.54, 0.56),
        "asphalt": material("Receiver", (0.145, 0.14, 0.136), 0.92),
    }


def body(path, mats):
    # The STL has disconnected parts but no material metadata. Identify each
    # component by welded vertex count. Protect these labels with a source hash.
    if hashlib.sha256(path.read_bytes()).hexdigest() != SHA:
        raise ValueError("Expected WATO kia_soul_ev.stl with SHA256 " + SHA)
    dtype = [("normal", "<f4", 3), ("verts", "<f4", (3, 3)), ("attr", "<u2")]
    raw = np.fromfile(path, dtype=dtype, offset=84)["verts"].reshape(-1, 3)
    welded = np.ascontiguousarray(np.rint(raw * 1000).astype("i4"))
    points, inv = np.unique(welded.view("V12"), return_inverse=True)
    v = points.view("i4").reshape(-1, 3)[:, [1, 0, 2]] * [-1e-5, 1e-5, 1e-5]
    f = inv.reshape(-1, 3)
    graph = sp.coo_matrix(
        (np.ones(f.size, dtype=np.uint8), (f.ravel(), f[:, [1, 2, 0]].ravel())),
        shape=(len(v), len(v)),
    )
    _, group = sp.csgraph.connected_components(graph, directed=False)
    sizes = np.bincount(group)[group[f[:, 0]]]
    palette = list(mats)
    slots = np.full(len(f), palette.index("trim"), dtype=np.int32)
    mapping = {
        "pearl": [
            29659,
            14453,
            6145,
            6142,
            5453,
            5440,
            4572,
            3589,
            3467,
            3036,
            2929,
            2715,
            2600,
            2434,
            1713,
            1525,
            1133,
            585,
        ],
        "glass": [6560, 4608, 3458, 3280, 2773, 2626, 2007, 1762, 1538, 1357, 1343],
        "alloy": [
            15218,
            2819,
            2785,
            244,
            1666,
            1249,
            962,
            1009,
            120,
            81,
            116,
            114,
            274,
            267,
            245,
            235,
            218,
        ],
        "rubber": [7216],
        "piano": [2357, 386, 3631, 781],
        "red": [5336, 3597, 1554, 1282, 3500, 728, 1986],
        "ruby": [4530, 4130, 2305, 1619, 145, 147, 72],
    }
    for key, counts in mapping.items():
        slots[np.isin(sizes, counts)] = palette.index(key)
    p = v[f].mean(1)
    x, y, z = p[:, 0], np.abs(p[:, 1]), p[:, 2]
    slots[(x < -1.79) & (z > 0.9) & (z < 1.155) & (y < 0.53) & (sizes == 2357)] = palette.index(
        "piano"
    )
    slots[(x < -1.85) & (z > 0.955) & (z < 1.09) & (sizes < 2850) & (sizes != 2357)] = (
        palette.index("alloy")
    )
    slots[(x < -1.85) & (z < 0.575) & (z > 0.422) & (y > 0.59)] = palette.index("red")
    slots[(y > 0.742) & (z < 0.32) & (sizes == 2715)] = palette.index("trim")
    slots[(sizes == 1133) & (y < 0.032) & (z > 1.582)] = palette.index("trim")
    valid = (f[:, 0] != f[:, 1]) & (f[:, 0] != f[:, 2]) & (f[:, 1] != f[:, 2])
    f, slots = f[valid], slots[valid]
    mesh = bpy.data.meshes.new("Kia Soul EV")
    mesh.vertices.add(len(v))
    mesh.vertices.foreach_set("co", v.astype("f4").ravel())
    mesh.loops.add(f.size)
    mesh.loops.foreach_set("vertex_index", f.astype("i4").ravel())
    mesh.polygons.add(len(f))
    mesh.polygons.foreach_set("loop_start", np.arange(0, f.size, 3, dtype="i4"))
    for key in palette:
        mesh.materials.append(mats[key])
    mesh.polygons.foreach_set("material_index", slots)
    mesh.polygons.foreach_set("use_smooth", np.ones(len(f), dtype=bool))
    mesh.update()
    mesh.set_sharp_from_angle(angle=math.radians(43))
    bpy.context.collection.objects.link(bpy.data.objects.new(mesh.name, mesh))


def solid(name, mat, pos, dims, angle=0, bevel=0.003, cylinder=False, side=False):
    x, y, z = pos
    if cylinder:
        bpy.ops.mesh.primitive_cylinder_add(
            vertices=56, radius=dims[0], depth=dims[1], location=(x, y, z)
        )
    else:
        bpy.ops.mesh.primitive_cube_add(size=1, location=(x, y, z))
    ob = bpy.context.object
    ob.name = name
    if not cylinder:
        ob.data.transform(Matrix.Diagonal((*dims, 1)))
    ob.rotation_euler = (0, math.pi / 2 if side else 0, angle)
    ob.data.materials.append(mat)
    if bevel:
        mod = ob.modifiers.new("Rounded edges", "BEVEL")
        mod.width = bevel
        mod.segments = 3
        mod.harden_normals = True
    return ob


def sensors(m):
    def box(name, k, p, d, angle=0, bevel=0.003):
        return solid(name, m[k], p, d, angle, bevel)

    def cyl(name, k, p, r, height, angle=0, side=False):
        return solid(name, m[k], p, (r, height), angle, min(height * 0.16, 0.002), True, side)

    for x in [-0.795, 0.18]:
        for y in [-0.575, 0.575]:
            box("Clamp", "rubber", (x, y, 1.589), (0.19, 0.098, 0.129), bevel=0.024)
            box("Clamp bracket", "rail", (x, y, 1.639), (0.112, 0.102, 0.06), bevel=0.009)
        box("Crossbar", "rail", (x, 0, 1.676), (0.075, 1.458, 0.05), bevel=0.009)
        box("Rubber insert", "rubber", (x, 0, 1.701), (0.028, 1.454, 0.006), bevel=0.001)
    for y in [-0.339, 0.339, -0.298, 0.298]:
        box("Longitudinal rail", "alloy", (-0.32, y, 1.726), (1.194, 0.035, 0.044))
    box("Base plate", "rail", (-0.32, 0, 1.757), (1.184, 0.773, 0.02), bevel=0.008)
    box("Enclosure", "trim", (-0.49, 0, 1.819), (0.52, 0.54, 0.115), bevel=0.014)
    box("Controller", "rail", (-0.49, 0, 1.878), (0.53, 0.56, 0.018))
    for i in range(9):
        box("Cooling fins", "rail", (-0.49, (i - 4) * 0.055, 1.893), (0.49, 0.027, 0.016))
    for r, z, d, k in [
        (0.167, 1.82, 0.11, "alloy"),
        (0.265, 1.905, 0.062, "trim"),
        (0.29, 1.937, 0.011, "rail"),
        (0.29, 2.02, 0.014, "alloy"),
        (0.155, 2.034, 0.013, "rail"),
        (0.098, 2.051, 0.025, "alloy"),
        (0.10, 2.112, 0.102, "lens"),
        (0.10, 2.17, 0.023, "alloy"),
        (0.088, 2.183, 0.008, "trim"),
    ]:
        cyl("Roof tower", k, (0, 0, z), r, d)
    for i in range(8):
        a = math.pi * i / 4

        def loc(radius, angle=a):
            return radius * math.cos(angle), radius * math.sin(angle), 1.977

        box("Camera", "trim", loc(0.218), (0.093, 0.091, 0.074), a, 0.007)
        cyl("Barrel", "rail", loc(0.27), 0.034, 0.026, a, True)
        cyl("Lens hood", "rubber", loc(0.286), 0.029, 0.02, a, True)
        cyl("Optics", "lens", loc(0.298), 0.02, 0.006, a, True)
    for s in [-1, 1]:
        for k, z, d in [("trim", 1.813, 0.086), ("lens", 1.875, 0.05), ("alloy", 1.906, 0.013)]:
            cyl("Corner module", k, (-0.821, s * 0.314, z), 0.049, d)
        box("Side bracket", "trim", (0.95, s * 0.882, 1.154), (0.153, 0.108, 0.098), bevel=0.021)
        cyl("Mirror LiDAR", "lens", (0.95, s * 0.882, 1.231), 0.057, 0.079)
        cyl("Mirror cap", "alloy", (0.95, s * 0.882, 1.279), 0.057, 0.019)
    box("Plate rim", "trim", (-2.029, 0, 0.506), (0.019, 0.443, 0.141), bevel=0.008)
    box("Plate", "pearl", (-2.04, 0, 0.506), (0.007, 0.421, 0.125))
    bpy.ops.object.text_add(location=(-2.045, 0, 0.503), rotation=(math.pi / 2, 0, -math.pi / 2))
    text = bpy.context.object.data
    text.body = "WATO"
    text.size = 0.111
    text.space_character = 1.12
    text.align_x = "CENTER"
    text.align_y = "CENTER"
    text.extrude = 0.0005
    text.materials.append(m["ink"])
    # Place the team identifier on the tailgate, below the manufacturer badge.
    bpy.ops.object.text_add(
        location=(-1.977, 0, 0.809), rotation=(math.radians(73), 0, -math.pi / 2)
    )
    text = bpy.context.object.data
    text.body = "WATONOMOUS"
    text.size = 0.058
    text.space_character = 1.09
    text.align_x = "CENTER"
    text.align_y = "CENTER"
    text.extrude = 0.0006
    text.materials.append(m["trim"])


def setup(args):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = args.samples
    scene.cycles.max_bounces = 5
    scene.cycles.use_denoising = True
    scene.render.resolution_x = args.width
    scene.render.resolution_y = args.height
    scene.render.resolution_percentage = 100
    scene.render.film_transparent = True
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.threads_mode = "FIXED"
    scene.render.threads = 5
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.world = bpy.data.worlds.new("Overcast sky")
    scene.world.use_nodes = True
    world = scene.world.node_tree
    bg = world.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.65, 0.76, 0.92, 1)
    bg.inputs["Strength"].default_value = 0.76
    # Break up otherwise uniform glass reflections. A low angular band
    # resembles treetops and sky. Only glossy rays see it.
    lookup = world.nodes.new("ShaderNodeTexCoord")
    noise = world.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 4.1
    noise.inputs["Detail"].default_value = 6
    noise.inputs["Roughness"].default_value = 0.72
    world.links.new(lookup.outputs["Generated"], noise.inputs["Vector"])
    ramp = world.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.465
    ramp.color_ramp.elements[0].color = (0.018, 0.026, 0.018, 1)
    ramp.color_ramp.elements[1].position = 0.546
    ramp.color_ramp.elements[1].color = (1.45, 1.72, 2.23, 1)
    middle = ramp.color_ramp.elements.new(0.494)
    middle.color = (0.13, 0.16, 0.128, 1)
    world.links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    rays = world.nodes.new("ShaderNodeLightPath")
    mix = world.nodes.new("ShaderNodeMixRGB")
    mix.inputs[1].default_value = (0.65, 0.76, 0.92, 1)
    world.links.new(ramp.outputs["Color"], mix.inputs[2])
    world.links.new(rays.outputs["Is Glossy Ray"], mix.inputs[0])
    world.links.new(mix.outputs[0], bg.inputs["Color"])
    bpy.ops.object.light_add(type="SUN", location=(4, -4, 8))
    sun = bpy.context.object
    sun.rotation_euler = Vector((0.4, 0.38, -1)).to_track_quat("-Z", "Y").to_euler()
    sun.data.energy = 2.5
    sun.data.color = (1, 0.912, 0.78)
    sun.data.angle = math.radians(12)
    bpy.ops.object.camera_add(location=(-args.back, 0, args.up))
    cam = bpy.context.object
    cam.data.sensor_fit = "HORIZONTAL"
    cam.data.lens = cam.data.sensor_width * args.focal / args.width
    pitch = math.radians(args.pitch)
    cam.rotation_euler = (
        Vector((math.cos(pitch), 0, -math.sin(pitch))).to_track_quat("-Z", "Y").to_euler()
    )
    scene.camera = cam

    # Limit the ray budget to the receiver and car while retaining full-frame coordinates.
    def uv(x, y, z):
        a, h = x + args.back, args.up - z
        depth = a * math.cos(pitch) + h * math.sin(pitch)
        return (
            0.5 - y * args.focal / depth / args.width,
            0.5 - (h * math.cos(pitch) - a * math.sin(pitch)) * args.focal / depth / args.height,
        )

    corners = [uv(x, y, z) for x in (-3.1, 4.8) for y in (-2.45, 2.95) for z in (0, 2.32)]
    scene.render.use_border = True
    scene.render.use_crop_to_border = False
    scene.render.border_min_x = min(a for a, b in corners)
    scene.render.border_min_y = min(b for a, b in corners)
    scene.render.border_max_x = max(a for a, b in corners)
    scene.render.border_max_y = max(b for a, b in corners)
    return scene


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stl", type=Path)
    parser.add_argument("output", type=Path)
    for key, t, default in [
        ("width", int, 1600),
        ("height", int, 900),
        ("focal", float, 1140),
        ("pitch", float, 18),
        ("back", float, 8.1),
        ("up", float, 4.15),
        ("samples", int, 24),
    ]:
        parser.add_argument("--" + key, type=t, default=default)
    args = parser.parse_args()
    if not all(
        math.isfinite(value) and value > 0
        for value in (args.width, args.height, args.samples, args.focal, args.up, args.back)
    ):
        parser.error("Image dimensions, focal length, distances and samples must be positive.")
    if not (args.back > 3.1 and 0 <= args.pitch < 90 and args.up > 2.32):
        parser.error(
            "The elevated chase camera requires --back > 3.1, --up > 2.32 and pitch in [0,90)."
        )
    args.output.mkdir(parents=True, exist_ok=True)
    scene = setup(args)
    mats = finishes()
    body(args.stl, mats)
    sensors(mats)
    bpy.ops.mesh.primitive_plane_add(size=96, location=(0, 0, 0.007))
    ground = bpy.context.object
    ground.data.materials.append(mats["asphalt"])
    ground.visible_camera = False
    scene.render.filepath = str((args.output / "eve.png").resolve())
    bpy.ops.render.render(write_still=True)
    for ob in scene.objects:
        if ob.type in {"MESH", "FONT"}:
            ob.visible_camera = False
    ground.visible_camera = True
    ground.is_shadow_catcher = True
    # Clip faint Monte Carlo noise outside the car footprint before compositing.
    scene.use_nodes = True
    tree = scene.node_tree
    tree.nodes.clear()
    layer = tree.nodes.new("CompositorNodeRLayers")
    adjust = tree.nodes.new("CompositorNodeMath")
    adjust.operation = "MULTIPLY_ADD"
    adjust.use_clamp = True
    adjust.inputs[1].default_value = 1.045
    adjust.inputs[2].default_value = -0.071
    tree.links.new(layer.outputs["Alpha"], adjust.inputs[0])
    alpha = tree.nodes.new("CompositorNodeSetAlpha")
    alpha.inputs["Image"].default_value = (0, 0, 0, 1)
    tree.links.new(adjust.outputs[0], alpha.inputs["Alpha"])
    tree.links.new(alpha.outputs[0], tree.nodes.new("CompositorNodeComposite").inputs[0])
    scene.render.filepath = str((args.output / "shadow.png").resolve())
    bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
