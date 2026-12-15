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
"""Render a reproducible mixed-traffic camera replay with optional FFmpeg output."""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np
import torch
from PIL import Image

from .drive_render import Front, read_states
from .synthesis import SynthesisFront


def run(tile, trace, out, video):
    torch.set_num_threads(2)
    out.mkdir(exist_ok=True, parents=True)
    rows = read_states(trace)
    snapshots = [320, 368, 424]
    ticks = range(280, 460, 4) if video else snapshots
    report = {
        "fps": 15,
        "trace_sha256": hashlib.sha256(trace.read_bytes()).hexdigest(),
        "frames": [],
    }
    with TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        camera = SynthesisFront(tile, tmp)
        original = Front.__new__(Front)
        original.scene = camera.scene
        for i, t in enumerate(ticks):
            start = perf_counter()
            image = camera.frame(rows[t])
            elapsed = perf_counter() - start
            detail = {"tick": t, "wall_s": elapsed, **camera.last}
            report["frames"].append(detail)
            print(i, detail, flush=True)
            Image.fromarray(image).save(tmp / f"frame{i:03d}.png")
            if t in snapshots:
                before = original.frame(rows[t])
                Image.fromarray(image).save(out / f"camera-{t}.png")
                Image.fromarray(np.hstack((before, image))).save(out / f"comparison-{t}.png")
        if video:
            args = [
                "ffmpeg",
                "-loglevel",
                "error",
                "-n",
                "-framerate",
                "15",
                "-i",
                str(tmp / "frame%03d.png"),
                "-an",
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                "-crf",
                "15",
                "-movflags",
                "+faststart",
                str(out / "crossing.mp4"),
            ]
            subprocess.run(args, check=True)
    report["summary"] = {
        k: int(sum(d[k] for d in report["frames"]))
        for k in ("mesh_rays", "partial_rays", "occluded_rays", "atlas_rays", "shadow_pixels")
    }
    report["median_wall_s"] = float(np.median([d["wall_s"] for d in report["frames"]]))
    (out / "camera.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("tile", "trace", "out"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--video", action="store_true")
    run(**vars(parser.parse_args()))
