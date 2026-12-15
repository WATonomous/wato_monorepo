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
"""Render calibrated novel views and an observer-only EVE chase pass from a learned tile."""

from __future__ import annotations

import argparse
import subprocess
from pathlib import Path

import numpy as np

from .splats import _FIELDS, SH_DC, _read_vertices
from .terrain import Terrain


def chase_pose(ego, heading, pitch, back, up, grade=0.0):
    """OpenCV optical-to-world transform. Ego frame uses X forward, Y left, Z up."""
    c, s = np.cos(heading), np.sin(heading)
    a = np.deg2rad(pitch) - grade
    ca, sa = np.cos(a), np.sin(a)
    R = np.array([[s, -c * sa, c * ca], [-c, -s * sa, s * ca], [0.0, -ca, -sa]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(ego) + np.array([-back * c, -back * s, up - back * np.tan(grade)])
    return T


class RecordedRoute:
    def __init__(self, tile):
        from scipy.interpolate import CubicSpline
        from scipy.ndimage import gaussian_filter1d

        raw = np.load(tile / "path.npz")
        pts = raw["points"]
        self.time = raw["times"]
        if len(pts) < 6 or np.any(np.diff(self.time) <= 0) or np.any(np.diff(pts[:, 0]) <= 0):
            raise ValueError("This local tile requires a monotonic drive along +X")
        # Smooth across chassis vibration without changing the endpoints.
        trend = np.linspace(pts[0], pts[-1], len(pts))
        self.points = trend + gaussian_filter1d(pts - trend, 3.0, axis=0, mode="nearest")
        self.spline = CubicSpline(self.time, self.points)

    def at(self, t):
        pos = self.spline(t)
        d = self.spline(t + 0.27) - self.spline(t - 0.27)
        return pos, np.arctan2(d[1], d[0]), np.arctan2(d[2], np.hypot(*d[:2]))


class LearnedScene:
    def __init__(self, ply):
        import torch
        from gsplat import rasterization

        self.rasterize = rasterization
        values = _read_vertices(ply)
        arr = torch.as_tensor(
            np.stack([values[n] for n in _FIELDS], axis=1), dtype=torch.float32, device="cuda"
        )
        self.params = (
            arr[:, :3].contiguous(),
            arr[:, 10:14].contiguous(),
            arr[:, 7:10].exp(),
            arr[:, 6].sigmoid(),
            arr[:, 3:6] * SH_DC + 0.5,
        )

    def render(self, c2w, K, width, height):
        """Raw RGB, alpha and expected depth in the requested optical frame. No annotations."""
        import torch

        T = torch.as_tensor(np.linalg.inv(c2w), device="cuda", dtype=torch.float32)
        cam = torch.as_tensor(K, device="cuda", dtype=torch.float32)
        img, alpha, _ = self.rasterize(
            *self.params,
            T[None],
            cam[None],
            width,
            height,
            packed=True,
            render_mode="RGB+ED",
            near_plane=0.6,
            far_plane=480.0,
        )
        return img[0, :, :, :3], alpha[0], img[0, :, :, 3]


class Observer:
    def __init__(self, tile, ply, plates, *, lower=False, scale=1.0, surface=True, scene=None):
        import cv2
        import torch

        self.torch = torch
        self.route = RecordedRoute(tile)
        self.scene = LearnedScene(ply) if scene is None else scene
        self.device = getattr(self.scene, "device", "cuda")
        self.width, self.height = round(1600 * scale), round(900 * scale)
        self.pitch, self.back, self.up = (13.5, 8.1, 3.4) if lower else (18.0, 8.1, 4.15)
        f = 1140 * scale
        w, h = self.width, self.height
        self.K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        yy, xx = torch.meshgrid(
            torch.arange(h, device=self.device), torch.arange(w, device=self.device), indexing="ij"
        )
        self.rays = torch.stack(
            [(xx + 0.5 - w / 2) / f, (yy + 0.5 - h / 2) / f, torch.ones_like(yy)], 2
        )
        self.sky = self.tensor([0.48, 0.70, 0.95])
        terrain = Terrain.load(tile / "terrain.npz")
        self.grid = self.tensor(terrain.z.T.copy())[None, None]
        self.origin = terrain.origin
        self.spacing = terrain.spacing
        self.surface = None
        if surface:
            a = np.load(tile / "surface.npz")
            self.surface_origin = a["origin"]
            self.surface_spacing = float(a["resolution"])
            bgr = cv2.imread(str(tile / "surface.jpg"))
            self.surface = (
                self.tensor(np.dstack([bgr[:, :, ::-1], a["confidence"]]))
                .permute(2, 0, 1)[None]
                .contiguous()
                / 255.0
            )

        def plate(file):
            image = cv2.imread(str(plates / file), cv2.IMREAD_UNCHANGED)
            if image is None or image.shape != (900, 1600, 4):
                raise ValueError(f"Expected 1600 x 900 RGBA layer in {plates / file}")
            return (
                self.tensor(
                    cv2.resize(image, (w, h), interpolation=cv2.INTER_AREA)[:, :, [2, 1, 0, 3]]
                )
                / 255.0
            )

        self.car = plate("eve.png")
        self.shadow = plate("shadow.png")[:, :, 3:]
        # Distance to the recorded centreline. The local strip is single-valued in X.
        ps = self.route.points
        x = np.arange(self.origin[0], terrain.bounds[2] + 0.05, 0.05)
        self.centre = self.tensor(np.interp(x, ps[:, 0], ps[:, 1]))[None, None, None, :]

    def tensor(self, a):
        return self.torch.as_tensor(a, device=self.device, dtype=self.torch.float32)

    def sample(self, field, x, y, origin, spacing):
        torch = self.torch
        v, u = field.shape[-2:]
        xy = torch.stack(
            [
                (x - origin[0]) * (2 / (spacing * (u - 1))) - 1,
                (y - origin[1]) * (2 / (spacing * max(1, v - 1))) - 1,
            ],
            2,
        )
        return torch.nn.functional.grid_sample(
            field, xy[None], align_corners=True, padding_mode="border"
        )[0].permute(1, 2, 0)

    def frame(self, t, raw=False, *, state=None):
        torch = self.torch
        if state is None:
            ego, yaw, grade = self.route.at(t)
        else:
            ego = np.array([state["x"], state["y"], state["z"]])
            yaw, grade = state["yaw"], state["pitch"]
        m = chase_pose(ego, yaw, self.pitch, self.back, self.up, grade)
        rgb, alpha, depth = self.scene.render(m, self.K, self.width, self.height)
        rgb = rgb + self.sky * (1 - alpha)
        if state is not None:
            self.last_camera = m
            self.last_depth = depth
        if raw:
            return rgb
        origin = self.tensor(m[:3, 3])
        rays = self.rays @ self.tensor(m[:3, :3].T)
        dz = rays[:, :, 2].clamp(max=-0.035)
        dist = (float(ego[2]) - origin[2]) / dz
        for _ in range(3):
            x = origin[0] + rays[:, :, 0] * dist
            y = origin[1] + rays[:, :, 1] * dist
            ground = self.sample(self.grid, x, y, self.origin, self.spacing)[:, :, 0]
            dist = (ground - origin[2]) / dz
        x = origin[0] + rays[:, :, 0] * dist
        y = origin[1] + rays[:, :, 1] * dist
        centre = self.sample(self.centre, x, y * 0.0, [self.origin[0], 0.0], 0.05)[:, :, 0]
        lateral = (y - centre).abs()
        visible = ((depth / dist - 0.79) * 8.0).clamp(0, 1)
        if self.surface is not None:
            detail = self.sample(self.surface, x, y, self.surface_origin, self.surface_spacing)
            weight = (
                ((12.85 - lateral) * 0.34).clamp(0, 1)
                * ((36 - dist) * 0.077).clamp(0, 1)
                * detail[:, :, 3]
            )
            weight = weight * visible
            rgb = torch.lerp(rgb, detail[:, :, :3], weight[:, :, None])
        # Plan overlay is only drawn in observer mode. The demonstration follows the recording.
        ahead = x - float(ego[0])
        path_end = min(28.0, float(self.route.points[-1, 0] - ego[0]))
        if state is not None:
            line = np.array(state["path"])
            planned = self.tensor(line[:, 1])[None, None, None, :]
            lateral = (
                y
                - self.sample(planned, x, y * 0.0, [line[0, 0], 0.0], line[1, 0] - line[0, 0])[
                    :, :, 0
                ]
            ).abs()
            if state["obstacle"] is not None:
                path_end = min(path_end, max(0.0, state["obstacle"] - 0.9))
        fade = ((path_end - ahead) / 5.0).clamp(0, 1) * (ahead > 0.2)
        band = ((0.78 - lateral) * 55).clamp(0, 1)
        edge = ((lateral - 0.694) * 50).clamp(0, 1)
        opacity = (0.54 + 0.29 * edge) * fade * band * visible
        color = (
            [0.016, 0.389, 0.997]
            if state is None or state["target"] > 0.01
            else [0.97, 0.28, 0.035]
        )
        rgb = torch.lerp(rgb, self.tensor(color), opacity[:, :, None])
        light = 1.0
        if self.surface is not None:
            # Use local road brightness as a low-frequency proxy for passing shade.
            # This affects only the observer's car, never camera sensor outputs.
            patch = self.sample(
                self.surface, x[::6, ::6], y[::6, ::6], self.surface_origin, self.surface_spacing
            )
            window = (
                torch.exp(-0.5 * ((ahead[::6, ::6] / 1.45) ** 2 + (lateral[::6, ::6] / 0.73) ** 2))
                * patch[:, :, 3]
            )
            level = (patch[:, :, 1] * window).sum() / window.sum().clamp_min(1.0)
            light = 0.74 + 0.26 * ((level - 0.19) * 3.0).clamp(0, 1)
        rgb = rgb * (1.0 - 0.79 * light * self.shadow)
        return torch.lerp(rgb, self.car[:, :, :3] * light, self.car[:, :, 3:])


def render(
    tile,
    ply,
    plates,
    output,
    start=2.85,
    end=12.85,
    fps=30,
    lower=False,
    scale=1.0,
    raw=False,
    surface=True,
):
    import cv2
    import torch

    if not (0.05 <= scale <= 2 and 1 <= fps <= 120):
        raise ValueError("Invalid render options")
    still = output.suffix.lower() in (".jpg", ".jpeg", ".png")
    if not still and output.suffix.lower() != ".mp4":
        raise ValueError("Choose .mp4, .jpg or .png")
    if not still and (
        round(1600 * scale) % 2 or round(900 * scale) % 2 or round((end - start) * fps) < 1
    ):
        raise ValueError("Movies require even pixel dimensions and at least one frame")
    if not torch.cuda.is_available():
        raise RuntimeError(
            "Install the CUDA viewer on a GPU host as described in docs/integrations.md"
        )
    view = Observer(tile, ply, plates, lower=lower, scale=scale, surface=surface)
    if not view.route.time[0] <= start < view.route.time[-1] or (
        not still and (end > view.route.time[-1] or end <= start)
    ):
        raise ValueError("Render outside the recorded drive")

    def frame(t):
        with torch.no_grad():
            return (view.frame(t, raw).clamp(0, 1) * 255 + 0.5).byte().cpu().numpy()

    if still:
        if not cv2.imwrite(str(output), frame(start)[:, :, ::-1]):
            raise OSError(output)
        return
    args = [
        "ffmpeg",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{view.width}x{view.height}",
        "-r",
        str(fps),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "6",
        "-preset",
        "fast",
        "-crf",
        "16",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(output),
    ]
    with subprocess.Popen(args, stdin=subprocess.PIPE) as encoder:
        for j in range(round((end - start) * fps)):
            encoder.stdin.write(frame(start + j / fps).tobytes())
            if j % fps == 0:
                print(j, flush=True)
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("ffmpeg failed")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for name in ["tile", "ply", "plates", "output"]:
        p.add_argument(name, type=Path)
    p.add_argument("--start", type=float, default=2.85)
    p.add_argument("--end", type=float, default=12.85)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--scale", type=float, default=1.0)
    p.add_argument("--lower", action="store_true")
    p.add_argument("--raw", action="store_true")
    p.add_argument("--no-surface", dest="surface", action="store_false")
    render(**vars(p.parse_args()))
