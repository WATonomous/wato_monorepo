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
"""OpenUSD scene assembly, offline playback and live WATOSim pose updates.

Importing this module does not initialize USD or load any renderer. Inside Isaac
Sim, create SimulationApp before calling functions that use pxr.
"""

from __future__ import annotations

import argparse
import json
import math
import re
from collections import defaultdict
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from .dynamics import TICK_HZ, WHEELBASE
from .types import Body, Pose

if TYPE_CHECKING:
    from pxr import Usd

    from .scenario import Scenario

EGO_PATH = "/World/Ego"
TRAFFIC = "/World/Traffic"
ENV = "/World/Environment"
_VIEWS = ("front", "front_left", "front_right", "rear", "rear_left", "rear_right", "chase")


def camera_path(view: str) -> str:
    if view not in _VIEWS:
        raise ValueError(f"Unknown camera {view!r}")
    return f"{EGO_PATH}/Cameras/{view}"


def actor_path(actor_id: str) -> str:
    """Keep ordinary IDs readable and encode other IDs without path collisions."""
    if not re.fullmatch("[a-zA-Z_][a-zA-Z_0-9]*", actor_id) or actor_id.startswith("_hex_"):
        actor_id = "_hex_" + actor_id.encode().hex()
    return f"{TRAFFIC}/{actor_id}"


# sRGB paint chips. Author both linear display colors and portable Preview Surface shaders.
_COLORS = {
    "Asphalt": "51585c",
    "WhiteLine": "efece1",
    "YellowLine": "f4bb33",
    "Curb": "b2ada4",
    "Sidewalk": "cec5b5",
    "Grass": "84985f",
    "Verge": "98ac73",
    "Trunks": "695043",
    "Leaves": "4d793f",
    "LeafTips": "71954e",
    "Pine": "285c46",
    "Lamps": "576069",
    "Brick": "b37154",
    "Limestone": "d1c8af",
    "Concrete": "9a9285",
    "CampusGlass": "466578",
    "EvePaint": "f0f3f6",
    "CarPaint": "3b739a",
    "VanPaint": "e4ad56",
    "Window": "264455",
    "Livery": "125197",
    "Tires": "202329",
    "Trim": "323740",
    "Metal": "bbc7cf",
    "Sensors": "414a54",
    "TailLights": "e62929",
    "Headlights": "fffae2",
    "Rims": "dbe0df",
    "BikeFrame": "109f9b",
    "Jacket": "ed6439",
    "Reflective": "fbdd41",
    "Trousers": "263e54",
    "Skin": "ba7656",
    "Helmet": "f2ca31",
    "Shoes": "292c35",
}


def _linear(chip):
    c = np.frombuffer(bytes.fromhex(chip), dtype=np.uint8) / 255.0
    return tuple(np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4).tolist())


def _material(stage, name):
    from pxr import Sdf, UsdShade

    path = "/World/Looks/" + name
    material = UsdShade.Material.Get(stage, path)
    if material:
        return material
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    values = Sdf.ValueTypeNames
    color = _linear(_COLORS[name])
    metallic = name in {"Metal", "Rims", "Sensors"}
    smooth = metallic or name in {"EvePaint", "VanPaint", "CarPaint", "Window", "CampusGlass"}
    shader.CreateInput("diffuseColor", values.Color3f).Set(color)
    shader.CreateInput("roughness", values.Float).Set(0.27 if smooth else 0.83)
    shader.CreateInput("metallic", values.Float).Set(0.62 if metallic else 0.0)
    if name in {"Headlights", "TailLights"}:
        shader.CreateInput("emissiveColor", values.Color3f).Set(color)
    material.CreateSurfaceOutput().ConnectToSource(shader.CreateOutput("surface", values.Token))
    return material


class _Mesh:
    """Accumulate indexed faces locally, emitting one prim per material and object."""

    def __init__(self):
        self.points = []
        self.faces = []

    def add(self, points, faces):
        offset = len(self.points)
        self.points.extend(np.asarray(points).reshape(-1, 3).tolist())
        self.faces.extend([[offset + i for i in face] for face in faces])

    def loft(self, rings, closed=False):
        rings = np.asarray(rings)
        m, n, _ = rings.shape
        faces = []
        for i in range(m if closed else m - 1):
            start = i * n
            end = ((i + 1) % m) * n
            for j in range(n):
                nxt = (j + 1) % n
                faces.append((start + j, start + nxt, end + nxt, end + j))
        if not closed:
            faces.extend([range(n - 1, -1, -1), range((m - 1) * n, m * n)])
        self.add(rings, faces)

    def box(self, center, size, yaw=0.0):
        s, c = math.sin(yaw), math.cos(yaw)
        axes = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        corners = np.array(
            [[x, y, z] for z in (-1, 1) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        )
        self.loft(((corners * size * 0.5) @ axes + center).reshape(2, 4, 3))

    def tube(self, a, b, r, n=10):
        a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        d = b - a
        d /= np.linalg.norm(d)
        u = np.cross(d, (0, 0, 1) if abs(d[2]) < 0.98 else (1, 0, 0))
        u /= np.linalg.norm(u)
        v = np.cross(d, u)
        th = np.arange(n)[:, None] * (math.tau / n)
        ring = (np.cos(th) * u + np.sin(th) * v) * r
        self.loft([a + ring, b + ring])

    def oval(self, center, radii, n=12, levels=6):
        theta = np.arange(n) * (math.tau / n)
        a = np.linspace(-1.39, 1.39, levels)[:, None]
        sphere = np.stack(
            [np.cos(a) * np.cos(theta), np.cos(a) * np.sin(theta), np.sin(a) + theta * 0], axis=-1
        )
        self.loft(sphere * radii + center)

    def tire(self, center, radius, section, half_width):
        # Torus rotating about +Y, so the wheel rolls in the XZ plane.
        th = np.arange(28)[:, None] * (math.tau / 28)
        phi = np.arange(8) * (math.tau / 8)
        r = radius - section + section * np.cos(phi)
        torus = np.stack(
            [r * np.cos(th), np.sin(phi) * half_width + th * 0, r * np.sin(th)], axis=-1
        )
        self.loft(torus + center, closed=True)

    def publish(self, stage, path, name):
        from pxr import Gf, UsdGeom, UsdShade, Vt

        mesh = UsdGeom.Mesh.Define(stage, path + "/" + name)
        xyz = np.array(self.points, dtype=np.float32)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(xyz))
        mesh.CreateFaceVertexCountsAttr([len(f) for f in self.faces])
        mesh.CreateFaceVertexIndicesAttr([v for face in self.faces for v in face])
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateExtentAttr([Gf.Vec3f(*a.tolist()) for a in (xyz.min(axis=0), xyz.max(axis=0))])
        mesh.CreateDisplayColorAttr([_linear(_COLORS[name])])
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(_material(stage, name))


def _publish(stage, path, meshes):
    from pxr import UsdGeom

    UsdGeom.Xform.Define(stage, path)
    for name, mesh in meshes.items():
        if mesh.points:
            mesh.publish(stage, path, name)


def _vehicle(body, ego):
    parts = defaultdict(_Mesh)
    L, W, H = body.length, body.width, body.height
    van = body.kind == "van"
    paint = parts["EvePaint" if ego else ("VanPaint" if van else "CarPaint")]

    def shell(mesh, profile):
        # Beveled shoulders and varying deck height at each longitudinal station.
        rings = []
        for x, w, bottom, top in profile:
            rings.append(
                [
                    (x * L, y * W, z * H)
                    for y, z in (
                        (-w * 0.92, bottom),
                        (w * 0.92, bottom),
                        (w, bottom + 0.045),
                        (w, top - 0.05),
                        (w * 0.87, top),
                        (-w * 0.87, top),
                        (-w, top - 0.05),
                        (-w, bottom + 0.045),
                    )
                ]
            )
        mesh.loft(rings)

    shell(
        paint,
        [
            (-0.49, 0.44, 0.13, 0.58),
            (-0.44, 0.49, 0.13, 0.62),
            (0.2, 0.49, 0.13, 0.63),
            (0.43, 0.47, 0.13, 0.53),
            (0.49, 0.40, 0.14, 0.45),
        ],
    )
    rear = -0.44 if van else -0.34
    front = 0.23 if van else 0.105
    shell(
        parts["Window"],
        [
            (-0.465, 0.445, 0.53, 0.69),
            (rear, 0.43, 0.55, 0.975),
            (front, 0.43, 0.55, 0.975),
            (0.335, 0.44, 0.49, 0.69),
        ],
    )
    if van:
        paint.box((-0.164 * L, 0, 0.769 * H), (0.606 * L, 0.935 * W, 0.456 * H))
        for s in (-1, 1):
            parts["Window"].box(
                (-0.469 * L, s * 0.205 * W, 0.763 * H), (0.008 * L, 0.355 * W, 0.22 * H)
            )
    paint.box(
        ((rear + front) * L / 2, 0, 0.976 * H), ((front - rear + 0.04) * L, 0.784 * W, 0.048 * H)
    )
    parts["Trim"].box((-0.49 * L, 0, 0.19 * H), (0.02 * L, 0.91 * W, 0.093 * H))
    parts["Trim"].box((0.485 * L, 0, 0.27 * H), (0.025 * L, 0.60 * W, 0.19 * H))
    parts["Metal"].box((-0.494 * L, 0, 0.345 * H), (0.008 * L, 0.26 * W, 0.09 * H))
    radius = 0.36 if van else 0.325
    axle = WHEELBASE / 2 if ego else 0.307 * L
    for s in (-1, 1):
        parts["Headlights"].box(
            (0.486 * L, s * 0.30 * W, 0.396 * H), (0.018 * L, 0.19 * W, 0.073 * H)
        )
        parts["TailLights"].box(
            (-0.49 * L, s * 0.384 * W, 0.426 * H), (0.018 * L, 0.092 * W, 0.225 * H)
        )
        paint.box((-0.05 * L, s * 0.43 * W, 0.744 * H), (0.025 * L, 0.045 * W, 0.354 * H))
        parts["Trim"].box((0.186 * L, s * 0.49 * W, 0.658 * H), (0.14, 0.15, 0.106))
        if ego:
            parts["Livery"].box((-0.02 * L, s * 0.491 * W, 0.46 * H), (0.72 * L, 0.009, 0.055))
            for x in (-0.12, 0.01):
                parts["Livery"].box((x, s * 0.491 * W, 0.528 * H), (0.07, 0.009, 0.087))
        for x in (-axle, axle):
            r_y = s * (W * 0.5 - 0.08)
            parts["Tires"].tire((x, r_y, radius), radius, 0.075, 0.113)
            # A darker backing blocks the wheel opening; the outer disc picks up reflections.
            parts["Trim"].tube((x, r_y - 0.09, radius), (x, r_y + 0.09, radius), radius - 0.087, 24)
            parts["Rims"].tube((x, r_y, radius), (x, r_y + s * 0.098, radius), radius * 0.595, 24)
            parts["Metal"].tube((x, r_y, radius), (x, r_y + s * 0.106, radius), 0.069)
    if ego:
        parts["Sensors"].box((0, 0, 1.645), (0.56, 0.68, 0.09))
        parts["Metal"].tube((0, 0, 1.68), (0, 0, 1.82), 0.085, 20)
        parts["Sensors"].tube((0, 0, 1.82), (0, 0, 1.96), 0.094, 20)
    return parts


def _person(body):
    parts = defaultdict(_Mesh)
    bike = body.kind == "cyclist"
    if bike:
        # Wheels, spokes, triangular frame, fork and handlebars.
        for x in (-0.54, 0.54):
            parts["Tires"].tire((x, 0, 0.31), 0.31, 0.018, 0.023)
            for angle in np.arange(8) * (math.tau / 8):
                parts["Rims"].tube(
                    (x, 0, 0.31),
                    (x + 0.29 * math.cos(angle), 0, 0.31 + 0.29 * math.sin(angle)),
                    0.004,
                    5,
                )
        crank = (-0.035, 0, 0.29)
        post = (-0.15, 0, 0.84)
        head = (0.33, 0, 0.81)
        for a, b in (
            ((-0.54, 0, 0.31), post),
            ((-0.54, 0, 0.31), crank),
            (crank, post),
            (crank, head),
            (post, head),
            ((0.54, 0, 0.31), (0.305, 0, 0.99)),
        ):
            parts["BikeFrame"].tube(a, b, 0.024)
        parts["Trim"].tube((0.305, -0.27, 0.99), (0.305, 0.27, 0.99), 0.018)
        parts["Trim"].box((-0.16, 0, 0.865), (0.19, 0.15, 0.045))
    hip = (-0.15, 0, 0.95) if bike else (0, 0, 0.91)
    shoulder = (0.07, 0, 1.38) if bike else (0, 0, 1.41)
    head = (0.144, 0, 1.57) if bike else (0, 0, 1.60)
    parts["Jacket"].tube(hip, shoulder, 0.167, 14)
    parts["Skin"].tube(shoulder, head, 0.068)
    parts["Jacket"].oval(shoulder, (0.127, 0.174, 0.07))
    parts["Reflective"].tube(
        (0.012, 0, 1.26) if bike else (0, 0, 1.23),
        (0.03, 0, 1.30) if bike else (0, 0, 1.27),
        0.17,
        14,
    )
    parts["Skin"].oval(head, (0.114, 0.103, 0.145))
    parts["Helmet" if bike else "Trim"].oval(
        (head[0] - 0.016, 0, head[2] + 0.10), (0.148, 0.122, 0.09)
    )
    for s in (-1, 1):
        knee = (0.055 + s * 0.07, s * 0.11, 0.59 + s * 0.10) if bike else (s * 0.12, s * 0.11, 0.49)
        shoe = (-0.035, s * 0.11, 0.31 + s * 0.146) if bike else (s * 0.135, s * 0.11, 0.057)
        elbow = (0.133, s * 0.224, 1.105) if bike else (-s * 0.066, s * 0.21, 1.16)
        hand = (0.307, s * 0.214, 0.99) if bike else (-s * 0.204, s * 0.185, 0.94)
        parts["Trousers"].tube((hip[0], s * 0.087, hip[2]), knee, 0.082)
        parts["Trousers"].tube(knee, shoe, 0.059)
        parts["Shoes"].oval(shoe, (0.128, 0.056, 0.054))
        parts["Jacket"].tube((shoulder[0], s * 0.122, shoulder[2]), elbow, 0.062)
        parts["Skin"].tube(elbow, hand, 0.044)
        parts["Skin"].oval(hand, (0.051, 0.039, 0.049), 8, 4)
    scale = np.array([body.length / (1.7 if bike else 0.6), body.width / 0.67, body.height / 1.76])
    for part in parts.values():
        part.points = (np.asarray(part.points) * scale).tolist()
    return parts


def _road(stage, scenario):
    from .render import _strip

    road = defaultdict(_Mesh)
    route = scenario.route
    line = route.points
    # Locate transverse crossings and drop the curb through each crossing.
    crossings = []
    for actor in scenario.actors:
        if actor.body.kind not in ("cyclist", "pedestrian"):
            continue
        p = actor.body.pose
        s, lateral = route.project(p.x, p.y)
        yaw = route.pose(s).yaw
        if abs(math.sin(yaw - p.yaw)) < 0.7:
            continue
        s -= lateral / math.tan(p.yaw - yaw)
        if not any(abs(route.difference(s, t)) < 5 for t in crossings):
            crossings.append(s)
    samples = route.s
    for s in crossings:
        extra = s + np.array([-2.8, -1.8, 1.8, 2.8])
        if route.loop:
            extra %= route.length
        samples = np.union1d(samples, extra.clip(0, route.length))
    samples = samples[np.r_[True, np.diff(samples) > 1e-6]]
    walks = route.sample(samples)
    ramp = np.ones(len(samples))
    for s in crossings:
        ramp = np.minimum(ramp, np.maximum(0, abs(route.difference(samples, s)) - 1.8))

    def ribbon(material, left, right, z, dash=False, curb=False):
        # The helper returns clockwise quads. Reverse them for Z-up top faces.
        lowered = curb or material == "Sidewalk"
        for i, quad in enumerate(_strip(walks if lowered else line, left, right, dash)):
            top = quad[::-1].copy()
            top[:, 2] = z * ramp[[i, i + 1, i + 1, i]] if lowered else z
            # At a tight return the outer sidewalk may overlap another road
            # segment. Leave that junction open instead of blocking the lane.
            if lowered and any(abs(route.project(x, y)[1]) < 4.3 for x, y, _ in top):
                continue
            if curb:
                bottom = top.copy()
                bottom[:, 2] = -0.02
                road[material].loft([bottom, top])
            else:
                road[material].add(top, [(0, 1, 2, 3)])

    ribbon("Asphalt", 5.55, -4.65, 0.0)
    ribbon("YellowLine", 1.81, 1.69, 0.009, dash=True)
    ribbon("WhiteLine", -1.69, -1.81, 0.009)
    ribbon("WhiteLine", 5.23, 5.11, 0.009)
    for edge in (-4.65, 5.55):
        side = math.copysign(1, edge)

        def band(material, begin, end, z, curb=False, edge=edge, side=side):
            a, b = edge + side * begin, edge + side * end
            ribbon(material, max(a, b), min(a, b), z, curb=curb)

        band("Curb", 0.0, 0.16, 0.11, True)
        band("Sidewalk", 0.16, 1.98, 0.088)
        band("Verge", 1.98, 8.0, -0.012)

    for s in crossings:
        for lateral in np.arange(-4.12, 5.3, 0.85):
            point = route.pose(s, lateral)
            road["WhiteLine"].box((point.x, point.y, 0.014), (2.65, 0.44, 0.009), point.yaw)
    _publish(stage, ENV + "/Road", road)


def _surroundings(stage, scenario):
    """Repeatable visual context along the route, combined by material for rendering."""
    land = defaultdict(_Mesh)
    route = scenario.route
    rng = np.random.default_rng(scenario.seed)
    lo, hi = route.xy.min(axis=0), route.xy.max(axis=0)
    land["Grass"].box((*((lo + hi) * 0.5), -0.22), (*(hi - lo + 1600), 0.34))
    for side in (-1, 1):
        for i, s in enumerate(np.arange(8.0, route.length, 14.0)):
            p = route.pose(s, side * rng.uniform(9.6, 12.2))
            x, y = p.x, p.y
            h = rng.uniform(5.5, 9.0)
            pole = route.pose(s, side * 6.9)
            if i % 4 == 0 and abs(route.project(pole.x, pole.y)[1]) > 6.2:
                # A lamp at the curb and a canopy over the road edge.
                u, v = pole.x, pole.y
                q = route.pose(s, side * 5.1)
                land["Lamps"].tube((u, v, 0), (u, v, 6), 0.07, 8)
                land["Lamps"].tube((u, v, 5.6), (q.x, q.y, 6.1), 0.055, 8)
                land["Lamps"].box((q.x, q.y, 6.12), (0.32, 0.78, 0.10), pole.yaw)
                land["Headlights"].box((q.x, q.y, 6.059), (0.23, 0.66, 0.04), pole.yaw)
            if abs(route.project(x, y)[1]) < 8.6:
                continue
            land["Trunks"].tube((x, y, -0.06), (x, y, h * 0.72), 0.18, 8)
            if i % 3 == 0:
                for z in (0.53, 0.71, 0.86):
                    radius = (1.31 - z) * 2.9
                    land["Pine"].oval((x, y, h * z), (radius, radius, h * 0.225), 8, 4)
            else:
                land["Leaves"].oval((x, y, h * 0.69), (0.35 * h, 0.33 * h, 0.35 * h), 9, 5)
                land["LeafTips"].oval(
                    (x + 0.55, y + 0.22, h * 0.91), (0.245 * h, 0.24 * h, 0.225 * h), 9, 5
                )

        for i, s in enumerate(np.arange(25.0 + (side + 1) * 11.0, route.length, 57.0)):
            p = route.pose(s, side * rng.uniform(29.0, 46.0))
            length = float(rng.uniform(14.0, 33.0))
            depth = float(rng.uniform(10.0, 16.0))
            floors = int(rng.integers(2, 6))
            height = floors * 3.3 + 0.45
            if abs(route.project(p.x, p.y)[1]) < 7.5 + math.hypot(length, depth) / 2:
                continue
            finish = ("Brick", "Limestone", "Concrete")[i % 3]
            land[finish].box((p.x, p.y, height / 2 - 0.06), (length, depth, height), p.yaw)
            land["Concrete"].box((p.x, p.y, height), (length + 0.55, depth + 0.55, 0.28), p.yaw)
            # Facade ribbons are shallow solid panels, not transparent panes.
            for storey in range(floors):
                offset = np.array((-math.sin(p.yaw), math.cos(p.yaw))) * (-side * depth / 2)
                loc = np.array((p.x, p.y)) + offset
                land["CampusGlass"].box(
                    (*loc, 2.06 + 3.3 * storey), (length - 1.1, 0.12, 1.47), p.yaw
                )
    _publish(stage, ENV + "/Verge", land)


def _lighting(stage):
    from pxr import Gf, UsdLux

    sun = UsdLux.DistantLight.Define(stage, ENV + "/Sun")
    sun.CreateColorAttr((1.0, 0.935, 0.842))
    sun.CreateIntensityAttr(2500.0)
    sun.CreateAngleAttr(1.0)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(31.0, -32.0, -17.0))
    sky = UsdLux.DomeLight.Define(stage, ENV + "/Sky")
    sky.CreateIntensityAttr(120.0)
    sky.CreateColorAttr((0.67, 0.815, 1.0))


def _cameras(stage, width, height):
    from pxr import Gf, Sdf, UsdGeom

    from .render import CameraRig

    rig = CameraRig(width=width, height=height)
    UsdGeom.Xform.Define(stage, EGO_PATH + "/Cameras")
    for name in _VIEWS:
        calibration = rig.calibration(name)
        k = np.asarray(calibration["K"])
        optical = np.asarray(calibration["T_body_from_camera"])
        # USD looks down -Z with +Y up. Gf uses row-vector transforms.
        usd = optical @ np.diag([1.0, -1.0, -1.0, 1.0])
        camera = UsdGeom.Camera.Define(stage, camera_path(name))
        camera.AddTransformOp().Set(Gf.Matrix4d(*usd.T.ravel().tolist()))
        camera.CreateProjectionAttr(UsdGeom.Tokens.perspective)
        # 12 mm sensor, authored in tenths of the stage unit (metres).
        aperture = 0.12
        camera.CreateHorizontalApertureAttr(aperture)
        camera.CreateVerticalApertureAttr(aperture * height / width)
        camera.CreateFocalLengthAttr(float(k[0, 0]) * aperture / width)
        camera.CreateClippingRangeAttr((0.08, 1800.0))
        camera.CreateFStopAttr(0.0)
        camera.GetPrim().CreateAttribute("watosim:resolution", Sdf.ValueTypeNames.Int2).Set(
            Gf.Vec2i(width, height)
        )


def _new_actor(stage, body, ego=False):
    from pxr import Sdf, UsdGeom

    path = EGO_PATH if ego else actor_path(body.id)
    node = UsdGeom.Xform.Define(stage, path)
    node.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
    node.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
    node.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    for label, value in (("id", body.id), ("kind", body.kind)):
        node.GetPrim().CreateAttribute("watosim:" + label, Sdf.ValueTypeNames.String).Set(value)
    meshes = _person(body) if body.kind in ("pedestrian", "cyclist") else _vehicle(body, ego)
    _publish(stage, path + "/Model", meshes)
    return node.GetPrim()


def _place(prim, pose, time):
    from pxr import Gf, UsdGeom

    prim.GetAttribute("visibility").Set(
        UsdGeom.Tokens.inherited if pose is not None else UsdGeom.Tokens.invisible, time
    )
    if pose is None:
        return
    if not np.isfinite((pose.x, pose.y, pose.yaw)).all():
        raise ValueError(f"Non-finite pose for {prim.GetPath()}")
    angle = math.degrees(pose.yaw)
    attr = prim.GetAttribute("xformOp:rotateZ")
    if not time.IsDefault():
        last = attr.Get(time.GetValue() - 1)
        if last is not None:
            angle += 360 * round((last - angle) / 360)
    prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(float(pose.x), float(pose.y), 0.0), time)
    attr.Set(angle, time)


def set_poses(stage: Usd.Stage, ego: Pose, bodies: tuple[Body, ...], *, tick: int | None = None):
    """Update a live stage, or author one sample on the 60 Hz playback timeline."""
    from pxr import Usd, UsdGeom

    if tick is not None and (not isinstance(tick, int) or tick < 0):
        raise ValueError("tick must be a nonnegative integer")
    time = Usd.TimeCode.Default() if tick is None else Usd.TimeCode(tick)
    _place(stage.GetPrimAtPath(EGO_PATH), ego, time)
    seen = set()
    for body in bodies:
        path = actor_path(body.id)
        if path in seen:
            raise ValueError(f"Duplicate actor ID {body.id!r}")
        seen.add(path)
        prim = stage.GetPrimAtPath(path)
        if not prim:
            prim = _new_actor(stage, body)
            if tick:
                prim.GetAttribute("visibility").Set(UsdGeom.Tokens.invisible, 0.0)
        _place(prim, body.pose, time)
    for prim in stage.GetPrimAtPath(TRAFFIC).GetChildren():
        if str(prim.GetPath()) not in seen:
            _place(prim, None, time)


def _animate(stage, scenario, source):
    from dataclasses import replace

    actors = {a.body.id: a.body for a in scenario.actors}
    last = -1
    path = Path(source)
    if path.is_dir():
        path = path / "trace.jsonl"
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            tick = row["tick"]
            if tick != last + 1:
                raise ValueError("The playback trace must start at tick 0 and be contiguous")
            unknown = set(row["actors"]).difference(actors)
            if unknown:
                raise ValueError(
                    f"Trace contains actors absent from the scenario: {sorted(unknown)}"
                )
            bodies = tuple(replace(actors[key], pose=Pose(**p)) for key, p in row["actors"].items())
            set_poses(stage, Pose(**row["pose"]), bodies, tick=tick)
            last = tick
    if last < 0:
        raise ValueError("Empty playback trace")
    stage.SetEndTimeCode(last)


def build_stage(
    scenario: Scenario, output: str | Path | None = None, *, width=640, height=360, trace=None
) -> Usd.Stage:
    """Create a self-contained stage with mutable vehicle transforms and seven cameras."""
    from pxr import Sdf, Usd, UsdGeom

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(TICK_HZ)
    stage.SetFramesPerSecond(TICK_HZ)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(round(scenario.duration * TICK_HZ))
    root = UsdGeom.Xform.Define(stage, "/World").GetPrim()
    stage.SetDefaultPrim(root)
    root.CreateAttribute("watosim:originXY", Sdf.ValueTypeNames.Double2).Set(scenario.origin)
    root.CreateAttribute("watosim:scenario", Sdf.ValueTypeNames.String).Set(scenario.name)
    UsdGeom.Scope.Define(stage, "/World/Looks")
    UsdGeom.Xform.Define(stage, ENV)
    UsdGeom.Xform.Define(stage, TRAFFIC)
    _lighting(stage)
    _road(stage, scenario)
    _surroundings(stage, scenario)
    _new_actor(stage, Body("ego", "car", scenario.ego, 4.14, 1.80, 1.60), ego=True)
    _cameras(stage, width, height)
    set_poses(stage, scenario.ego, tuple(a.at(0.0) for a in scenario.actors))
    if trace is not None:
        _animate(stage, scenario, trace)
    if output is not None:
        dest = Path(output)
        if dest.suffix.lower() not in {".usd", ".usda", ".usdc"}:
            raise ValueError("Expected an OpenUSD .usd, .usda or .usdc output")
        dest.parent.mkdir(parents=True, exist_ok=True)
        if not stage.GetRootLayer().Export(str(dest.resolve())):
            raise OSError(f"Could not export {dest}")
    return stage


def main():
    from .scenario import Scenario

    parser = argparse.ArgumentParser(description="Build a self-contained WATOSim OpenUSD scene")
    parser.add_argument("scenario", help="Bundled scenario name or scenario JSON path")
    parser.add_argument("output", type=Path)
    parser.add_argument("--trace", type=Path, help="Optional episode directory or trace.jsonl")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    args = parser.parse_args()
    stage = build_stage(
        Scenario.load(args.scenario),
        args.output,
        width=args.width,
        height=args.height,
        trace=args.trace,
    )
    print(f"{args.output} · {sum(1 for _ in stage.Traverse())} prims · {len(_VIEWS)} cameras")


if __name__ == "__main__":
    main()
