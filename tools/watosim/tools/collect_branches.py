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
"""Reproduce the short CPU Ring Road action forecast and compare its trace with a control run."""

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import torch
from PIL import Image
from traffic_preview import PreviewScene

from watosim.drive import TileDrive, record_drive
from watosim.drive_render import Front


class PreviewFront(Front):
    """Use the sensor camera's optics, sky, occlusion and overlays with the CPU splat renderer."""

    def __init__(self, tile, temp):
        self.scene = PreviewScene(tile / "scene.ply", temp)
        self.capture = None

    def __call__(self, sim):
        images = super().__call__(sim)
        if sim.tick == 24:
            self.capture = images["front"].copy()
        return images


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tile", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(2)
    settings = {
        "start": 45.0,
        "initial_speed": 5.0,
        "seed": 41,
        "traffic": "reactive",
        "mesh_lidar": True,
        "sensors": {"camera_hz": 5, "lidar_hz": 10},
    }
    seconds = 4.0
    with TemporaryDirectory() as tmp:
        cam = PreviewFront(args.tile, Path(tmp))
        sim = TileDrive(args.tile, **settings)
        start = perf_counter()
        result = record_drive(sim, args.out, seconds, imagine=True, images=cam)
        elapsed = perf_counter() - start
        Image.fromarray(cam.capture).save(args.out / "front_0400ms.png")
        baseline = Path(tmp) / "reference"
        control = record_drive(TileDrive(args.tile, **settings), baseline, seconds)
        states = (args.out / "states.jsonl").read_bytes()
        checks = {
            "matches_control_states": states == (baseline / "states.jsonl").read_bytes(),
            "matches_control_scans": result["scan_sha256"] == control["scan_sha256"],
        }
        report = {
            "torch": str(torch.__version__),
            "scene_sha256": hashlib.sha256((args.tile / "scene.ply").read_bytes()).hexdigest(),
            "renderer": "CPU DC splats with sensor optics and depth-tested actors",
            "seconds": seconds,
            "wall_s_excluding_setup": elapsed,
            "states_sha256": hashlib.sha256(states).hexdigest(),
            **checks,
        }
        (args.out / "cpu_run.json").write_text(json.dumps(report, indent=2))
        print(json.dumps({**report, **result}, indent=2))
        return int(not all(checks.values()))


if __name__ == "__main__":
    raise SystemExit(main())
