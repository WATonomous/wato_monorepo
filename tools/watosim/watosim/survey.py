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
"""Stream registered, trained scenes for the browser's forward-only observer."""

from __future__ import annotations

import json
import re
import threading
from functools import lru_cache
from pathlib import Path

import numpy as np

from .ring_scenes import SceneSet, trajectory
from .web_scene import _pack_splats


def directed_strips(root):
    """Separate drives keep independent clocks. Never interpolate through missing road."""
    root = Path(root).resolve()
    spec = json.loads((root / "scenes.json").read_text())
    yield "main", "Main drive", root, 1
    seen = {"main"}
    for item in spec.get("strips", []):
        key = item["path"]
        if not re.fullmatch("[a-z][a-z0-9_-]{0,32}", key) or key in seen:
            raise ValueError("Invalid observer strip")
        folder = (root / key).resolve()
        if not folder.is_relative_to(root):
            raise ValueError("Observer strip outside tile")
        seen.add(key)
        direction = item.get("direction", 1)
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError("Invalid observer travel direction")
        yield key, item["label"], folder, direction


def strips(root):
    """Legacy iterator for callers which only need registered folders."""
    for key, label, folder, _ in directed_strips(root):
        yield key, label, folder


class Survey:
    def __init__(self, root, assets):
        self.root = Path(root)
        self.assets = assets
        self.lock = threading.Lock()
        self._track = lru_cache(maxsize=1)(self._sample)
        self._cloud = lru_cache(maxsize=1)(self._pack)

    def _sample(self, sequence):
        offset = 0
        tracks = []
        for key, label, folder, direction in directed_strips(self.root):
            current = self._route(sequence, folder, offset)
            current.update(key=key, label=label, direction=direction)
            tracks.append(current)
            offset += len(current["windows"])
        tracks[0]["strips"] = tracks[1:]
        return tracks[0]

    def _route(self, sequence, folder, offset):
        scene = SceneSet(folder)
        fps = 30
        clock, poses = trajectory(scene, fps)
        times = [float(tile[-1][0]) for tile in scene.tiles]
        order = (np.argsort(times) + offset).tolist()
        stations = np.r_[
            0, np.cumsum(np.linalg.norm(np.diff(np.stack(poses)[:, :3, 3], axis=0), axis=1))
        ]
        spec = json.loads((folder / "scenes.json").read_text())["scenes"]
        covered = [0] * len(scene.tiles)
        frames = []
        for s, pose in zip(stations, poses, strict=True):
            layers = []
            for i, weight in scene.blend(pose):
                covered[i] += 1
                camera = scene.tiles[i][1] @ pose
                camera[:3, 3] /= scene.scales[i]
                layers.append(
                    {
                        "tile": i + offset,
                        "weight": round(weight, 7),
                        "basis": camera[:3].T.round(7).tolist(),
                    }
                )
            frames.append({"m": round(float(s), 3), "layers": layers})
        return {
            "fps": fps,
            "frames": frames,
            "track_m": float(stations[-1]),
            "windows": [
                {
                    "tile": i + offset,
                    "name": "origin" if row["path"] == "." else row["path"],
                    "frames": covered[i],
                    "alignment": row.get("method", "origin" if i == 0 else "shared_images"),
                    "centre_rmse_m": row.get("centre_rmse_m"),
                }
                for i, row in enumerate(spec)
            ],
            "order": order,
            "seconds": len(clock) / fps,
            "sequence": sequence,
        }

    def track(self):
        with self.lock:
            return self._track((self.root / "scenes.json").stat().st_mtime_ns // 1000)

    def _pack(self, index, sequence):
        folders = []
        for _, _, folder in strips(self.root):
            spec = json.loads((folder / "scenes.json").read_text())["scenes"]
            folders.extend(folder / entry["path"] for entry in spec)
        if index < 0 or index >= len(folders):
            raise ValueError("Missing scene")
        directory = folders[index].resolve()
        if not directory.is_relative_to(self.root.resolve()):
            raise ValueError("Scene outside tile")
        if directory == self.root.resolve():
            return self.assets.get("/scene")
        return _pack_splats(directory / "scene.ply")[1]

    def data(self, index):
        with self.lock:
            return self._cloud(index, (self.root / "scenes.json").stat().st_mtime_ns // 1000)
