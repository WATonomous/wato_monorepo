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
"""Render one continuous observer trajectory through registered Ring Road scenes."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np

from watosim.ring_scenes import SceneSet, trajectory


def diagnose(scene, cameras, fps):
    """Observer support and camera motion measured on the actual rendered poses."""
    cameras = np.asarray(cameras)
    if len(cameras) < 2:
        raise ValueError("Need at least two rendered frames")
    weights = np.zeros((len(cameras), len(scene.tiles)))
    for i, cam in enumerate(cameras):
        for j, w in scene.blend(cam):
            weights[i, j] = w
    if not np.allclose(weights.sum(1), 1):
        raise ValueError("Observer track crosses a gap in the registered scenes")
    length = np.linalg.norm(np.diff(cameras[:, :3, 3], axis=0), axis=1)
    yaw = np.degrees(np.unwrap(np.arctan2(cameras[:, 1, 2], cameras[:, 0, 2])))
    return {
        "frames": len(cameras),
        "fps": fps,
        "duration_s": len(cameras) / fps,
        "camera_track_m": float(length.sum()),
        "max_camera_step_m": float(length.max()),
        "max_heading_step_deg": float(abs(np.diff(yaw)).max()),
        "scene_frame_counts": (weights > 0).sum(0).tolist(),
        "blended_frames": int(((weights > 0).sum(1) > 1).sum()),
        "max_scene_weight_step": float(abs(np.diff(weights, axis=0)).max()),
    }


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def compact(source, output, seconds, limit):
    """Make an upload-size derivative while leaving the original untouched."""
    if output.exists() or output.suffix.lower() != ".mp4":
        raise ValueError("Choose a fresh MP4 path")
    if limit < 100000 or seconds <= 0:
        raise ValueError("Choose a positive duration and at least 100 kB")
    # Keep six percent of the byte budget for muxing and rate variation.
    kbps = int(0.94 * 8 * limit / (1000 * seconds))
    with tempfile.TemporaryDirectory(dir=output.parent) as work:
        dest = Path(work) / "video.mp4"
        for _ in range(3):
            if kbps < 50:
                raise ValueError("Requested byte limit is too small")
            cmd = [
                "ffmpeg",
                "-loglevel",
                "error",
                "-nostdin",
                "-y",
                "-i",
                str(source),
                "-an",
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                "-preset",
                "medium",
                "-b:v",
                str(kbps) + "k",
                "-passlogfile",
                str(Path(work) / "pass"),
            ]
            subprocess.run([*cmd, "-pass", "1", "-f", "null", os.devnull], check=True)
            subprocess.run([*cmd, "-pass", "2", "-movflags", "+faststart", str(dest)], check=True)
            size = dest.stat().st_size
            if size < limit:
                dest.rename(output)
                return {
                    "movie_bytes": size,
                    "movie_sha256": digest(output),
                    "two_pass_kbps": kbps,
                    "max_bytes": limit,
                }
            kbps = int(kbps * (limit / size) * 0.9)
    raise ValueError("Could not satisfy requested byte limit")


def render(scene, output, width, fps, report=None, max_bytes=None):
    if max_bytes is None:
        return _render(scene, output, width, fps, report)
    if report is not None and (report.exists() or report.suffix.lower() != ".json"):
        raise ValueError("Choose a fresh JSON report path")
    if output.exists() or output.suffix.lower() != ".mp4":
        raise ValueError("Choose a fresh MP4 path")
    with tempfile.TemporaryDirectory() as tmp:
        raw = Path(tmp) / "source.mp4"
        metadata = Path(tmp) / "metrics.json"
        _render(scene, raw, width, fps, metadata)
        metrics = json.loads(metadata.read_text())
        metrics.update(compact(raw, output, metrics["duration_s"], max_bytes))
        if report is not None:
            report.write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")


def _render(scene, output, width, fps, report=None):
    import torch

    if width % 32 or not 320 <= width <= 1920 or not 5 <= fps <= 60:
        raise ValueError("Use a width of 320–1920 divisible by 32 and a rate of 5–60 fps")
    if output.exists() or output.suffix.lower() != ".mp4":
        raise ValueError("Choose a fresh MP4 path")
    height = width * 9 // 16
    K = np.array([[0.80 * width, 0, width / 2], [0, 0.80 * width, height / 2], [0.0, 0.0, 1.0]])
    _, cameras = trajectory(scene, fps)
    metrics = diagnose(scene, cameras, fps)
    if report is not None and (report.exists() or report.suffix.lower() != ".json"):
        raise ValueError("Choose a fresh JSON report path")
    coverage = []
    args = [
        "ffmpeg",
        "-loglevel",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{width}x{height}",
        "-r",
        str(fps),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-crf",
        "17",
        "-preset",
        "fast",
        "-movflags",
        "+faststart",
        str(output),
    ]
    with torch.no_grad(), subprocess.Popen(args, stdin=subprocess.PIPE) as ff:
        for m in cameras:
            rgb, a, _ = scene.render(m, K, width, height)
            if report is not None:
                coverage.append(float((a > 0.5).float().mean()))
            rgb = rgb + torch.tensor([0.49, 0.69, 0.91], device=rgb.device) * (1 - a)
            image = (rgb.clamp(0, 1) * 255 + 0.5).byte().cpu().numpy()
            ff.stdin.write(image.tobytes())
    if ff.returncode:
        raise RuntimeError("Video encoding failed")
    if report is not None:
        metrics.update(
            width=width,
            height=height,
            scene_sha256=[digest(v[0]) for v in scene.tiles],
            movie_sha256=digest(output),
            mean_alpha_over_half=float(np.mean(coverage)),
            minimum_alpha_over_half=float(np.min(coverage)),
        )
        report.write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("tile", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--report", type=Path)
    p.add_argument("--max-bytes", type=int)
    p.add_argument("--cpu", action="store_true")
    p.add_argument("--width", type=int, default=960)
    p.add_argument("--fps", type=int, default=20)
    args = p.parse_args()
    if args.cpu:
        import torch
        from traffic_preview import PreviewScene

        torch.set_num_threads(1)
        with tempfile.TemporaryDirectory() as tmp:

            def load(ply):
                # A separate library path for each cloud avoids replacing
                # a dynamic library while another tile still has it mapped.
                directory = Path(tempfile.mkdtemp(dir=tmp))
                return PreviewScene(ply, directory)

            render(
                SceneSet(args.tile, load),
                args.output,
                args.width,
                args.fps,
                args.report,
                args.max_bytes,
            )
    else:
        render(SceneSet(args.tile), args.output, args.width, args.fps, args.report, args.max_bytes)


if __name__ == "__main__":
    main()
