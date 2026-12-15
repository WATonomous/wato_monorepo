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
"""Capture synchronized, calibrated EVE observations from a live TileDrive state."""

import argparse
import json
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from .eve_rig_calibration import LIDARS, ROOT, VIEWS, resolve, rigid
from .ros import RosBag, _header, _stamp, _tf
from .tile_lidar import MAX_RANGE, mesh_returns

CALIBRATION = Path(__file__).with_name("data") / "eve_rig.txt"
CLOUD = np.dtype(
    [(k, "<u2" if k == "ring" else "<f4") for k in ("x", "y", "z", "intensity", "ring", "time")]
)


def camera_info(rig, name, width):
    src = rig["cameras"][name]
    s = width / src["width"]
    if not 0 < s <= 1 or not (s * src["height"]).is_integer():
        raise ValueError("Use an integer 5:4 output size no larger than the source")
    info = dict(src, width=width, height=int(s * src["height"]))
    for key in ("k", "p"):
        info[key] = (np.diag([s, s, 1]) @ np.reshape(src[key], (3, -1))).ravel().tolist()
    return info


def _transform(ns, parent, child, m):
    a = np.asarray(m)
    q = Rotation.from_matrix(a[:3, :3]).as_quat().tolist()
    return _tf(ns, parent, child, a[:3, 3].tolist(), dict(zip("xyzw", q, strict=True)))


def _rays(laser):
    az = -np.arange(laser["rows"]) * 2 * np.pi / laser["rows"]
    el = np.deg2rad(laser["elevations_deg"])
    return np.stack(
        (
            np.outer(np.cos(az), np.cos(el)),
            np.outer(np.sin(az), np.cos(el)),
            np.broadcast_to(np.sin(el), (len(az), len(el))),
        ),
        axis=-1,
    ).astype("f4")


def _visibility(mount, rays):
    # Conservative body envelope for mirrors. Inward rays cannot see through the car.
    if mount[2, 3] > 1.8:
        return np.ones(rays.shape[:-1], bool)
    origin = mount[:3, 3]
    directions = rays @ mount[:3, :3].T
    low = np.array([-1.77, -0.85, 0.2])
    high = np.array([2.4, 0.85, 1.72])
    with np.errstate(divide="ignore"):
        a, b = (low - origin) / directions, (high - origin) / directions
    return np.maximum(np.minimum(a, b).max(axis=-1), 0) > np.maximum(a, b).min(axis=-1)


def cast(lidar, mount, body, rays, actors=()):
    """Return scanner-local ranges with NaN for all unsupported or occluded rays."""
    pose = body @ mount
    origin = pose[:3, 3]
    local = np.asarray(rays).reshape(-1, 3)
    dirs = np.ascontiguousarray(local @ pose[:3, :3].T, "f4")
    lengths = lidar.scene.run(np.full_like(dirs, origin), dirs, query="DISTANCE")
    if actors:
        mesh_returns(lengths, origin, dirs, actors)
    ok = (lengths > 0.12) & (lengths < MAX_RANGE) & _visibility(mount, local)
    return np.where(ok, lengths, np.nan).reshape(rays.shape[:-1])


def _cloud(name, ns, rays, ranges):
    h, w = ranges.shape
    points = np.zeros((h, w), dtype=CLOUD)
    points["ring"] = np.arange(w)
    for j, key in enumerate("xyz"):
        points[key] = rays[:, :, j] * ranges
    points["intensity"] = 1 / (1 + 0.04 * ranges)
    return {
        "header": _header(ns, name),
        "width": w,
        "height": h,
        "fields": [
            {
                "name": k,
                "offset": CLOUD.fields[k][1],
                "datatype": 4 if k == "ring" else 7,
                "count": 1,
            }
            for k in CLOUD.names
        ],
        "is_bigendian": False,
        "point_step": CLOUD.itemsize,
        "row_step": CLOUD.itemsize * w,
        "data": points.tobytes(),
        "is_dense": False,
    }


def supported(view, k, depth, alpha, frusta, crop):
    """Require opacity and geometric support in a nearby fitting camera's frustum."""
    h, w = depth.shape
    distances = np.linalg.norm(frusta[:, :3, 3] - view[:3, 3], axis=1)
    facing = frusta[:, :3, 2] @ view[:3, 2]
    ok = (distances <= 2.5) & (facing > np.cos(np.deg2rad(15)))
    if not ok.any():
        return np.zeros((h, w), bool)
    source = frusta[np.argmin(np.where(ok, distances, np.inf))]
    y, x = np.indices((h, w), dtype="f4") + 0.5
    u = (x - k[0, 2]) / k[0, 0]
    v = (y - k[1, 2]) / k[1, 1]
    # Transform expected splat depth to the nearest training camera.
    rel = source[:3, :3].T @ np.column_stack((view[:3, :3], view[:3, 3] - source[:3, 3]))
    proj = (k @ rel).astype("f4")
    a, b, z = [(m[0] * u + m[1] * v + m[2]) * depth + m[3] for m in proj]
    return (
        (alpha >= 0.9)
        & (depth > 0.6)
        & (z > 0.6)
        & (a >= 0)
        & (a < w * z)
        & (b >= 0)
        & (b < h * crop * z)
        & (y < h * crop)
    )


def _compressed(header, pixels):
    buf = BytesIO()
    Image.fromarray(pixels).save(buf, format="PNG", compress_level=2)
    fmt = "mono8; png compressed" if pixels.ndim == 2 else "rgb8; png compressed bgr8"
    return {"header": header, "format": fmt, "data": buf.getvalue()}


class EveRig:
    def __init__(self, lidar, renderer, width=320, calibration=CALIBRATION):
        self.rig = json.loads(Path(calibration).read_text())
        self.mounts = resolve(self.rig["edges"])
        self.info = {k: camera_info(self.rig, k, width) for k in VIEWS}
        self.support = {k: np.asarray(self.rig["support"][k]) for k in VIEWS}
        self.beams = {k: _rays(self.rig["lasers"][k]) for k in LIDARS}
        self.lidar = lidar
        self.renderer = renderer

    def image(self, name, view, state):
        from .actor_render import overlay_actors
        from .roadblock import overlay

        info = self.info[name]
        k = np.reshape(info["p"], (3, 4))[:, :3]
        rgb, a, z = self.renderer.render(view, k, info["width"], info["height"])
        depth = z.cpu().numpy()
        valid = supported(
            view,
            k,
            depth,
            a.cpu().numpy()[:, :, 0],
            self.support[name],
            0.921 if name.endswith("nn") else 0.847,
        )
        pixels = np.rint(rgb.cpu().numpy().clip(0, 1) * 255).astype("u1")
        if state.get("barrier"):
            pixels = overlay(pixels, view, k, state["barrier"], depth)
        pixels = overlay_actors(
            pixels, view, k, state.get("actors", []), depth, state.get("signal")
        )
        pixels[~valid] = 0
        return pixels, valid

    def messages(self, state, first=False):
        ns = state["time_ns"]
        body = rigid([state[k] for k in "xyz"], [state["roll"], -state["pitch"], state["yaw"]])
        yield "/clock", "rosgraph_msgs/Clock", {"clock": _stamp(ns)}
        if first:
            yield (
                "/tf_static",
                "tf2_msgs/TFMessage",
                {
                    "transforms": [
                        _transform(ns, p, c, m) for c, (p, m) in self.rig["edges"].items()
                    ]
                },
            )
        yield "/tf", "tf2_msgs/TFMessage", {"transforms": [_transform(ns, "map", ROOT, body)]}
        actors = state["actors"]
        if state.get("signal"):
            from .actor_render import signal_actors

            actors = [*actors, signal_actors(state["signal"])[0]]
        for name, rays in self.beams.items():
            ranges = cast(self.lidar, self.mounts[name], body, rays, actors)
            yield (
                f"/{name}/velodyne_points",
                "sensor_msgs/PointCloud2",
                _cloud(name, ns, rays, ranges),
            )
        for name, info in self.info.items():
            header = _header(ns, name)
            pixels, valid = self.image(name, body @ self.mounts[name], state)
            yield f"/{name}/camera_info", "sensor_msgs/CameraInfo", dict(info, header=header)
            yield (
                f"/{name}/image_rect_compressed",
                "sensor_msgs/CompressedImage",
                _compressed(header, pixels),
            )
            yield (
                f"/{name}/valid_compressed",
                "sensor_msgs/CompressedImage",
                _compressed(header, valid.astype("u1") * 255),
            )


def capture(out, tile=Path("ring-road"), frames=10, width=320, start=38, traffic="lead"):
    from .cpu_view import PreviewScene
    from .drive import TileDrive

    if frames < 1 or out.exists():
        raise ValueError("Provide a new output file and a positive frame count")
    sim = TileDrive(tile, start=start, initial_speed=6, traffic=traffic, mesh_lidar=True)
    with TemporaryDirectory() as tmp:
        rig = EveRig(sim.lidar, PreviewScene(tile / "scene.ply", Path(tmp)), width)
        bag = RosBag(str(out))
        try:
            for i in range(frames):
                state = sim.state()
                frame = SimpleNamespace(time_ns=state["time_ns"], tick=state["tick"])
                for row in rig.messages(state, first=i == 0):
                    bag._append(frame, *row)
                if sim.finished or i == frames - 1:
                    return i + 1
                for _ in range(6):
                    sim.control()
                    sim.advance()
                    if sim.finished:
                        break
        finally:
            bag.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--tile", type=Path, default=Path("ring-road"))
    p.add_argument("--frames", type=int, default=10)
    p.add_argument("--width", type=int, default=320)
    p.add_argument("--start", type=float, default=38.0)
    p.add_argument("--traffic", default="lead")
    print("Captured frames", capture(**vars(p.parse_args())))
