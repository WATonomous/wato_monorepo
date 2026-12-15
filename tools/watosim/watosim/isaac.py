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
"""Synchronous bridge to a separate Isaac Sim process. Physics stays in WATOSim."""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
import tempfile
import time
import uuid
from pathlib import Path

import numpy as np

from .sensing import HEIGHT, MAX_RANGE
from .types import Scan

IMAGE = "nvcr.io/nvidia/isaac-sim:6.0.0"
DEPTH_SIZE = (720, 480)
FACES = (
    "/World/Ego/Range/Front",
    "/World/Ego/Range/Left",
    "/World/Ego/Range/Back",
    "/World/Ego/Range/Right",
)


def depth_rig(stage):
    from pxr import Gf, UsdGeom

    UsdGeom.Xform.Define(stage, "/World/Ego/Range")
    for i, path in enumerate(FACES):
        yaw = i * math.pi / 2
        c, s = math.cos(yaw), math.sin(yaw)
        # USD camera axes are right, up and backwards in a row-vector transform.
        pose = Gf.Matrix4d(s, -c, 0, 0, 0, 0, 1, 0, -c, -s, 0, 0, 0, 0, HEIGHT, 1)
        camera = UsdGeom.Camera.Define(stage, path)
        camera.AddTransformOp().Set(pose)
        camera.CreateHorizontalApertureAttr(0.12)
        camera.CreateVerticalApertureAttr(0.08)
        camera.CreateFocalLengthAttr(0.06)
        camera.CreateClippingRangeAttr((0.15, MAX_RANGE))
        camera.CreateFStopAttr(0.0)


def scan_depth(lidar, depths, ns):
    """Sample calibrated depth faces along roof rays. This is an instantaneous scan."""
    w, h = DEPTH_SIZE
    if depths.shape != (4, h, w):
        raise ValueError("Expected four depth faces")
    x, y, z = lidar.rays.T
    face = np.floor(np.arctan2(y, x) / (math.pi / 2) + 0.5).astype(int) % 4
    c = np.array([1, 0, -1, 0])[face]
    s = np.array([0, 1, 0, -1])[face]
    forward = x * c + y * s
    u = np.floor(w / 2 + (s * x - c * y) * (w / 2) / forward).astype(int)
    v = np.floor(h / 2 - z * (w / 2) / forward).astype(int)
    # The 3:2 vertical coverage includes the lowest beam at face corners.
    in_frame = (u >= -1) & (u <= w) & (v >= 0) & (v < h)
    d = depths[face, np.clip(v, 0, h - 1), np.clip(u, 0, w - 1)] / forward
    valid = in_frame & np.isfinite(d) & (d > 0.1) & (d < MAX_RANGE)
    # Discard first hits inside the rendered car, including the rear hatch.
    # A large near clip alone would also remove adjacent traffic on the sides.
    distance = np.where(valid, d, 0.0)
    self_hit = (np.abs(x * distance) <= 2.10) & (np.abs(y * distance) <= 0.93)
    valid &= ~self_hit
    points = np.empty((np.count_nonzero(valid), 4), np.float32)
    points[:, :3] = (
        lidar.rays[valid] * (d[valid] + lidar.rng.normal(0, lidar.noise, len(points)))[:, None]
    )
    points[:, 3] = 1 / (1 + 0.04 * d[valid])
    if len(points) == 0:
        raise RuntimeError("Isaac returned no usable roof rays")
    return Scan(ns, points)


def _pose(pose):
    return [float(pose.x), float(pose.y), math.degrees(pose.yaw)]


def _send(folder, name, data):
    temp = folder / (name + ".partial")
    temp.write_text(json.dumps(data, allow_nan=False))
    temp.replace(folder / name)


class IsaacWorker:
    """One outstanding frame. Bulk arrays stay on a private local mount."""

    def __init__(self, scenario, options):
        self.scenario = scenario
        self.options = options
        self.views = options.cameras if options.renderer == "isaac" else ()
        self.process = None
        self.last = -1
        self.tmp = None
        self.name = "watosim-" + uuid.uuid4().hex[:12]
        self.local = os.getenv("WATOSIM_ISAAC_PYTHON")

    def __enter__(self):
        if os.getenv("ACCEPT_EULA") != "Y":
            raise RuntimeError("Review the NVIDIA Omniverse license before setting ACCEPT_EULA=Y")
        from .usd_scene import actor_path, build_stage, camera_path

        self.tmp = tempfile.TemporaryDirectory(prefix="watosim-isaac-")
        self.folder = Path(self.tmp.name)
        try:
            w, h = self.options.size
            stage = build_stage(self.scenario, width=w, height=h)
            lidar = self.options.lidar == "isaac-depth"
            if lidar:
                depth_rig(stage)
            stage.GetRootLayer().Export(str(self.folder / "scene.usdc"))
            config = {
                "views": {v: camera_path(v) for v in self.views},
                "bodies": {a.body.id: actor_path(a.body.id) for a in self.scenario.actors},
                "size": [w, h],
                "depth_size": DEPTH_SIZE,
                "depth": list(FACES) if lidar else [],
            }
            _send(self.folder, "config.json", config)
            shutil.copyfile(Path(__file__).with_name("isaac_worker.py"), self.folder / "worker.py")
            self.log = (self.folder / "log.txt").open("w")
            self.output = self.folder / "out"
            self.output.mkdir()
            if self.local:
                args = [self.local, str(self.folder / "worker.py"), str(self.folder)]
            else:
                # The parent directory is 0700. Only this job's output mount is writable.
                self.output.chmod(0o777)
                inputs = self.folder / "in"
                inputs.mkdir()
                (inputs / "out").mkdir()
                for name in ("worker.py", "config.json", "scene.usdc"):
                    (self.folder / name).replace(inputs / name)
                    (inputs / name).chmod(0o644)
                inputs.chmod(0o755)
                args = [
                    "docker",
                    "run",
                    "--rm",
                    "--name",
                    self.name,
                    "--gpus",
                    "all",
                    "--network",
                    "none",
                    "--entrypoint",
                    "/isaac-sim/python.sh",
                    "-e",
                    "ACCEPT_EULA=Y",
                    "-e",
                    "NVIDIA_DRIVER_CAPABILITIES=all",
                    "--shm-size=2g",
                    "-v",
                    f"{inputs}:/job:ro",
                    "-v",
                    f"{self.output}:/job/out:rw",
                    IMAGE,
                    "/job/worker.py",
                    "/job",
                ]
            self.process = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT)
            self._wait("ready", 600)
            return self
        except BaseException:
            self.close()
            raise

    def _wait(self, name, seconds):
        deadline = time.monotonic() + seconds
        while not (self.output / name).exists():
            if (
                self.process.poll() is not None
                or (self.output / "error").exists()
                or time.monotonic() > deadline
            ):
                detail = self.output / "error"
                if not detail.exists():
                    detail = self.folder / "log.txt"
                raise RuntimeError(
                    f"Isaac failed waiting for {name}. "
                    + detail.read_text(errors="replace")[-2400:]
                )
            time.sleep(0.004)

    def capture(self, tick, ego, bodies, rgb, depth):
        if tick <= self.last:
            raise ValueError("Sensor requests must be in tick order")
        self.last = tick
        _send(
            self.output,
            "request.json",
            {
                "tick": tick,
                "ego": _pose(ego),
                "actors": {a.id: _pose(a.pose) for a in bodies},
                "rgb": rgb,
                "depth": depth,
            },
        )
        self._wait("result.npz", 180)
        result = self.output / "result.npz"
        with np.load(result, allow_pickle=False) as data:
            if int(data["tick"]) != tick:
                raise RuntimeError("Out-of-order RTX sensor result")
            images = {v: data[v] for v in self.views} if rgb else {}
            cube = data["depth"] if depth else None
        result.unlink()
        for image in images.values():
            if image.shape != (*self.options.size[::-1], 3) or image.dtype != np.uint8:
                raise RuntimeError("Invalid RGB frame from RTX")
        return images, cube

    def close(self):
        if self.process is not None and self.process.poll() is None:
            (self.output / "quit").touch()
            try:
                self.process.wait(timeout=25)
            except subprocess.TimeoutExpired:
                if not self.local:
                    subprocess.run(
                        ["docker", "rm", "-f", self.name], stdout=subprocess.DEVNULL, check=False
                    )
                self.process.kill()
                self.process.wait()
        if hasattr(self, "log"):
            self.log.close()
            if log_path := os.getenv("WATOSIM_ISAAC_LOG"):
                shutil.copyfile(self.folder / "log.txt", log_path)
        if self.tmp:
            self.tmp.cleanup()

    def __exit__(self, *exc):
        self.close()
