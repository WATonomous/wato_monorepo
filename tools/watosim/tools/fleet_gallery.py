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
"""Render the catalogue and an optional matched pair of junction weather previews."""

import argparse
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from watosim.actor_render import _intersections, _pose, signal_actors
from watosim.drive_render import read_states
from watosim.fleet import FLEET
from watosim.traffic_cars import pose, unit


def render_model(name, width=500, height=263):
    k = np.array([[650, 0, width / 2], [0, 650, height / 2], [0, 0, 1]])
    if name == "signal":
        parts = []
        for i, phase in enumerate(("red", "yellow", "green")):
            instance = signal_actors(
                {"x": 0.0, "y": 1.55 * (1 - i), "z": 0.0, "yaw": 0.0, "phase": phase}
            )[0]
            parts.append(_pose(instance))
        xyz = np.vstack([x[0] for x in parts])
        faces = np.vstack([x[1] + i * len(x[0]) for i, x in enumerate(parts)])
        rgba = np.vstack([x[2] for x in parts])
        size = (0.65, 4.0, 4.0)
        eye = np.array([12.5, -3.0, 3.25])
    else:
        item = FLEET[name]
        size = item["size"]
        eye = np.array([0.94, -1.43, 0.55]) * max(size[0], size[2] * 2)
        actor = {
            "model": name,
            "kind": item["kind"],
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "length": size[0],
            "width": size[1],
            "height": size[2],
            "yaw": 0.0,
            "color": item["color"],
            "phase": 1.1,
            "cadence": 1.1,
            "vx": 3.0,
            "vy": 0.0,
            "steer": 0.12,
            "brake": True,
        }
        xyz, faces, rgba = pose(actor, eye) if item["kind"] == "car" else _pose(actor)
    forward = unit(np.array([0, 0, size[2] * 0.5]) - eye)
    right = unit(np.cross(forward, [0.0, 0.0, 1.0]))
    down = np.cross(forward, right)
    pts = (xyz - eye) @ np.stack([right, down, forward], 1)
    ids = _intersections(pts, faces, k, None, 0, 0, width, height, 3)
    rgba = rgba[ids]
    rgba[ids < 0] = [0, 0, 0, 0]
    alpha = rgba[:, :, 3:4].astype(float) / 255
    rgb = rgba[:, :, :3] * alpha + np.array([238, 241, 244]) * (1 - alpha)
    return Image.fromarray(rgb.astype("u1")).resize((width, height), Image.Resampling.LANCZOS)


def font(size, bold=False):
    for path in (
        "Arial Bold.ttf" if bold else "Arial.ttf",
        "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf",
    ):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            pass
    return ImageFont.load_default()


def catalogue(out):
    items = [
        ("bus", "City bus"),
        ("truck", "Box truck"),
        ("van", "Microbus"),
        ("sedan", "Sedan"),
        ("suv", "SUV"),
        ("cyclist", "Cyclist"),
        ("pedestrian", "Pedestrian"),
        ("commuter", "Commuter"),
        ("signal", "Traffic light"),
    ]
    sheet = Image.new("RGB", (1548, 1056), "white")
    draw = ImageDraw.Draw(sheet)
    large = font(22, True)
    small = font(18)
    for index, (name, label) in enumerate(items):
        x, y = 12 + (index % 3) * 512, 12 + (index // 3) * 348
        sheet.paste(render_model(name), (x, y))
        draw.text((x + 10, y + 282), label, font=large, fill="#182430")
        caption = (
            " × ".join(f"{dim:.2f}" for dim in FLEET[name]["size"]) + " m"
            if name in FLEET
            else "Signal phases"
        )
        draw.text((x + 490, y + 285), caption, font=small, fill="#546677", anchor="ra")
    sheet.save(out / "catalogue.png", optimize=True)


def weather_pair(out, path, tile):
    import torch
    from traffic_preview import Observer, PreviewScene, frame

    row = read_states(path)[458]
    torch.set_num_threads(1)
    with tempfile.TemporaryDirectory() as temp, torch.no_grad():
        scene = PreviewScene(tile / "scene.ply", Path(temp))
        cam = Observer(tile, tile / "scene.ply", tile / "lower", lower=True, scale=0.8, scene=scene)
        for name, env in (
            ("clear", {}),
            ("rain", {"rain": 0.84, "visibility": 105, "exposure": 0.1}),
        ):
            im = frame(cam, dict(row, environment=env), True, level=True)
            Image.fromarray(im).save(out / (name + ".jpg"), quality=95)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--trace", type=Path)
    parser.add_argument("--tile", type=Path, default=Path("ring-road"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    catalogue(args.output)
    if args.trace:
        weather_pair(args.output, args.trace, args.tile)
