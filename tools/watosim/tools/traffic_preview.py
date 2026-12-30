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
"""Offline Ring Road traffic reel. Uses observer cameras only, without CUDA."""

import argparse
import subprocess
import tempfile
from pathlib import Path

import torch
from scipy.ndimage import gaussian_filter1d

from watosim.actor_render import overlay_actors
from watosim.cpu_view import PreviewScene
from watosim.drive_render import read_states
from watosim.reality_view import Observer, chase_pose
from watosim.weather import active, apply_camera


def frame(cam, row, forward, *, level=False):
    if forward:
        m = chase_pose(
            [row["x"], row["y"], row["z"]], row["yaw"], 0.0 if level else 5.3, -0.241, 1.977
        )
        K = cam.K.copy()
        K[0, 0] = K[1, 1] = 945.0 if level else 1120.0
        rgb, a, d = cam.scene.render(m, K, cam.width, cam.height)
        rgb = rgb + cam.sky * (1 - a)
        depth = d.numpy()
    else:
        rgb = cam.frame(0, state=row)
        m, K = cam.last_camera, cam.K
        depth = cam.last_depth.numpy()
    im = (rgb.clamp(0.0, 1.0) * 255 + 0.5).byte().numpy()
    # Splat depth is a weighted average. Allow some error near the pavement
    # for contact shadows in this preview. Do not apply to the sensor camera.
    effects = depth.copy() if active(row.get("environment")) else None
    alpha = None
    out = overlay_actors(
        im,
        m,
        K,
        row["actors"],
        depth * 1.14,
        signal=row.get("signal"),
        output_depth=effects,
        samples=2 if level else None,
    )
    if not forward:
        alpha = cam.car[:, :, 3:].numpy()
        out = (out * (1 - alpha) + im * alpha + 0.5).astype("u1")
    return apply_camera(out, effects, row, m, K, alpha)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--tile", type=Path, default=Path("ring-road"))
    parser.add_argument("--trace", type=Path, default=Path("reports/assets/states.jsonl"))
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--frames", type=int, default=360)
    parser.add_argument(
        "--junction",
        action="store_true",
        help="Reproduce the junction camera cuts and antialiasing from the v1.3 clip",
    )
    args = parser.parse_args()
    if args.output.exists() or args.output.suffix.lower() != ".mp4":
        parser.error("Choose a new .mp4 file")
    rows = read_states(args.trace)
    end = args.start + args.frames
    first_tick = 228 if args.junction else 24
    if args.start < 0 or args.frames < 1 or (end - 1) * 2 + first_tick >= len(rows):
        parser.error("Frame range outside this trace")
    for row in rows:
        row["pitch"] = 0.0
    for key, sigma in [("z", 9.0), ("yaw", 5.0)]:
        values = gaussian_filter1d([r[key] for r in rows], sigma, mode="nearest")
        for row, v in zip(rows, values, strict=True):
            row[key] = v
    torch.set_num_threads(1)
    tile = args.tile
    with tempfile.TemporaryDirectory() as temp, torch.no_grad():
        scene = PreviewScene(tile / "scene.ply", Path(temp))
        cam = Observer(tile, tile / "scene.ply", tile / "lower", lower=True, scale=0.8, scene=scene)
        command = [
            "ffmpeg",
            "-v",
            "error",
            "-n",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "1280x720",
            "-r",
            "30",
            "-i",
            "-",
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            "fast",
            "-crf",
            "16",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(args.output),
        ]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
            for f in range(args.start, end):
                forward = 57 <= f < 249 if args.junction else 129 <= f < 230
                rgb = frame(cam, rows[2 * f + first_tick], forward, level=args.junction)
                process.stdin.write(rgb.tobytes())
        if process.returncode:
            raise RuntimeError(f"FFmpeg exited with {process.returncode}")


if __name__ == "__main__":
    main()
