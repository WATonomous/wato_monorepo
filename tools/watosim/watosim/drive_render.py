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
"""Render physical states from drive.py. No timestamp lookup on the recorded path."""

import json
import logging
import socket
import subprocess
import sys
from pathlib import Path

import numpy as np

from .actor_render import overlay_actors
from .drive_ros import intrinsics
from .reality_view import LearnedScene, Observer, chase_pose
from .roadblock import overlay
from .weather import active, apply_camera


def camera_pose(state):
    # The roof-mounted frame shares the level ego XY convention of the LiDAR and TF.
    return chase_pose([state["x"], state["y"], state["z"]], state["yaw"], 0.0, -0.241, 1.977)


class Front:
    def __init__(self, tile):
        self.scene = LearnedScene(Path(tile) / "scene.ply")

    def frame(self, state):
        from .cpu_view import PreviewScene

        w, h = 640, 512
        c2w = camera_pose(state)
        K = intrinsics(w, h)
        sky = [0.49, 0.69, 0.91]
        if isinstance(self.scene, PreviewScene):
            raster = self.scene.raster(c2w, K, w, h)
            raw = raster[:, :, :3] + np.asarray(sky, dtype="f") * (1 - raster[:, :, 3:4])
            image = (raw.clip(0, 1) * 255 + 0.5).astype(np.uint8)
            z = raster[:, :, 4]
        else:
            import torch

            with torch.no_grad():
                raw, a, depth = self.scene.render(c2w, K, w, h)
                raw = raw + torch.tensor(sky, device=raw.device) * (1 - a)
                image = (raw.clamp(0.0, 1.0) * 255 + 0.5).byte().cpu().numpy()
                z = (
                    depth.cpu().numpy()
                    if state.get("barrier")
                    or state.get("actors")
                    or state.get("signal")
                    or active(state.get("environment"))
                    else None
                )
        effects = z.copy() if active(state.get("environment")) else None
        if state.get("barrier"):
            image = overlay(image, c2w, K, state["barrier"], z)
        if state.get("actors") or state.get("signal"):
            image = overlay_actors(
                image,
                c2w,
                K,
                state.get("actors", []),
                z,
                signal=state.get("signal"),
                output_depth=effects,
            )
        return apply_camera(image, effects, state, c2w, K)

    def __call__(self, sim):
        return {"front": self.frame(sim.state())}


def serve_sensor(tile, filename):
    """Optional same-host RPC for isolated Jazzy and CUDA Python environments."""
    import os

    cam = Front(tile)
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
        server.bind(str(filename))
        try:
            os.chmod(filename, 0o600)
            server.listen(2)
            print("ready", flush=True)
            while True:
                conn, _ = server.accept()
                try:
                    with conn, conn.makefile("rb") as stream:
                        conn.settimeout(10)
                        req = stream.readline(65536)
                        if not req:
                            continue
                        state = json.loads(req)
                        image = cam.frame(state)
                        conn.sendall(image.tobytes())
                except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
                    logging.getLogger(__name__).warning("Camera request failed: %s", exc)
        finally:
            Path(filename).unlink(missing_ok=True)


def socket_camera(filename):
    def camera(sim):
        state = sim.state()
        req = {
            k: state.get(k)
            for k in ("x", "y", "z", "yaw", "barrier", "actors", "signal", "tick", "environment")
        }
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(10)
            client.connect(str(filename))
            client.sendall(json.dumps(req, allow_nan=False).encode() + b"\n")
            pixels = client.makefile("rb").read(640 * 512 * 3)
        return {"front": np.frombuffer(pixels, dtype=np.uint8).reshape(512, 640, 3)}

    return camera


def read_states(file):
    with Path(file).open() as stream:
        rows = [json.loads(row) for row in stream]
    if not rows or any(r["tick"] != i for i, r in enumerate(rows)):
        raise ValueError("Trace must have consecutive 60 Hz drive ticks starting at zero")
    return rows


def movie(tile, drive, output, view="chase", fps=30, scale=1.0, hud=True):
    import torch
    from PIL import Image, ImageDraw, ImageFont
    from scipy.ndimage import gaussian_filter1d

    if fps not in (10, 15, 20, 30, 60) or scale not in (1.0, 0.5):
        raise ValueError("Unsupported output rate or resolution")
    tile, drive, output = Path(tile), Path(drive), Path(output)
    if output.exists() or output.suffix.lower() != ".mp4":
        raise ValueError("Choose a fresh MP4 path")
    output.parent.mkdir(exist_ok=True, parents=True)
    rows = read_states(drive / "states.jsonl")
    lower = view == "lower"
    if view == "front":
        cam = Front(tile)
        width, height = 640, 512
    else:
        cam = Observer(
            tile,
            tile / "scene.ply",
            tile / ("lower" if lower else "chase"),
            lower=lower,
            scale=scale,
        )
        width, height = cam.width, cam.height
        # An observer looks over the local grade. Keep road-normal noise out
        # of the horizon. This branch never touches camera measurements.
        for row in rows:
            row["pitch"] = 0.0
        for key, sigma in {"z": 9.0, "yaw": 5.0}.items():
            series = gaussian_filter1d([r[key] for r in rows], sigma, mode="nearest")
            for row, v in zip(rows, series, strict=True):
                row[key] = v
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
        "-threads",
        "5",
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
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", round(22 * scale))
    except OSError:
        font = ImageFont.load_default(size=round(22 * scale))
    with subprocess.Popen(args, stdin=subprocess.PIPE) as proc, torch.no_grad():
        for row in rows[:: 60 // fps]:
            if view == "front":
                image = cam.frame(row)
            else:
                rgb = cam.frame(0, state=row)
                image = (rgb.clamp(0.0, 1.0) * 255 + 0.5).byte().cpu().numpy()
                effects = (
                    cam.last_depth.cpu().numpy().copy() if active(row.get("environment")) else None
                )
                alpha = None
                if row["barrier"]:
                    image = overlay(
                        image, cam.last_camera, cam.K, row["barrier"], cam.last_depth.cpu().numpy()
                    )
                if row.get("actors") or row.get("signal"):
                    image = overlay_actors(
                        image,
                        cam.last_camera,
                        cam.K,
                        row.get("actors", []),
                        cam.last_depth.cpu().numpy(),
                        signal=row.get("signal"),
                        output_depth=effects,
                    )
                    alpha = cam.car[:, :, 3:].cpu().numpy()
                    image = (
                        (
                            image * (1.0 - alpha)
                            + (rgb.clamp(0.0, 1.0) * 255 + 0.5).cpu().numpy() * alpha
                        )
                        .clip(0, 255)
                        .astype(np.uint8)
                    )
                if effects is not None:
                    if alpha is None:
                        alpha = cam.car[:, :, 3:].cpu().numpy()
                    image = apply_camera(image, effects, row, cam.last_camera, cam.K, alpha)
                if hud:
                    picture = Image.fromarray(image)
                    brush = ImageDraw.Draw(picture, "RGBA")
                    state = "Manual" if row["reason"].startswith("manual") else "Lane tracking"
                    if row["target"] < 0.05:
                        state = "Braking" if row["speed"] > 0.08 else "Stopped"
                    if row["reason"] == "yielding":
                        state = "Yielding"
                    if row["reason"] == "following":
                        state = "Following car"
                    label = f"{state}    {3.6 * row['speed']:.0f} km/h"
                    if row["obstacle"] is not None:
                        label += f"    {row['obstacle']:.1f} m ahead"
                    x, y = round(34 * scale), height - round(55 * scale)
                    length = brush.textlength(label, font=font)
                    brush.rounded_rectangle(
                        (x - 14 * scale, y - 11 * scale, x + length + 14 * scale, y + 38 * scale),
                        radius=10 * scale,
                        fill=(5, 13, 24, 184),
                    )
                    brush.text((x, y), label, fill=(255, 255, 255), font=font)
                    image = np.asarray(picture)
            proc.stdin.write(np.ascontiguousarray(image).tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("Video encoder failed")
    return {"view": view, "output": str(output), "frames": len(rows[:: 60 // fps]), "fps": fps}


if __name__ == "__main__":
    serve_sensor(sys.argv[1], sys.argv[2])
