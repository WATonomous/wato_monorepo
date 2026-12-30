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
"""Build an untrained static Gaussian PLY from calibrated, posed RGB-D or RGB + LiDAR."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

from .render import CameraRig
from .splats import SH_DC
from .types import Body, Pose


def _transform(value):
    t = np.asarray(value, dtype=float)
    if (
        t.shape != (4, 4)
        or not np.isfinite(t).all()
        or not np.allclose(t[3], (0, 0, 0, 1))
        or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-4)
        or np.linalg.det(t[:3, :3]) < 0
    ):
        raise ValueError("Expected a rigid 4x4 transform")
    return t


def _intrinsics(value):
    k = np.asarray(value, dtype=float)
    if (
        k.shape != (3, 3)
        or not np.isfinite(k).all()
        or not np.allclose(k[2], (0, 0, 1))
        or abs(k[1, 0]) > 1e-7
        or k[0, 0] <= 0
        or k[1, 1] <= 0
    ):
        raise ValueError("Expected a valid 3x3 K with positive focal lengths")
    return k


def _read_array(path):
    if path.suffix.lower() == ".npy":
        return np.load(path, allow_pickle=False)
    with Image.open(path) as image:
        return np.array(image)


def _project_lidar(points, transform, k, h, w):
    """Keep the closest return to each pixel, preserving its original 3D position."""
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError("LiDAR file must be an N x 3 or N x 4 array in metres")
    xyz = points[:, :3]
    xyz = xyz[np.isfinite(xyz).all(axis=1)] @ transform[:3, :3].T + transform[:3, 3]
    xyz = xyz[xyz[:, 2] > 0.001]
    uv = (xyz @ k[:2].T) / xyz[:, 2, None]
    inside = ((uv >= -0.5) & (uv < (w - 0.5, h - 0.5))).all(axis=1)
    xyz = xyz[inside]
    u, v = np.floor(uv[inside] + 0.5).astype(int).T
    order = np.argsort(xyz[:, 2], kind="stable")
    _, first = np.unique((v * w + u)[order], return_index=True)
    i = order[first]
    return xyz[i], u[i], v[i]


def _samples(folder, record, max_depth):
    k = _intrinsics(record["K"])
    t = _transform(record["T_world_from_camera"])
    with Image.open(folder / record["rgb"]) as frame:
        rgb = np.array(frame.convert("RGB"))
    h, w = rgb.shape[:2]
    if ("depth" in record) == ("lidar" in record):
        raise ValueError("Provide exactly one depth or lidar file")
    if "depth" in record:
        depth = _read_array(folder / record["depth"])
        if depth.shape != (h, w):
            raise ValueError("Depth must be a single channel aligned to the RGB image")
        if np.issubdtype(depth.dtype, np.integer) and "depth_scale" not in record:
            raise ValueError("Specify depth_scale in metres per integer depth unit")
        factor = float(record.get("depth_scale", 1.0))
        if not np.isfinite(factor) or factor <= 0:
            raise ValueError("depth_scale must be positive and finite")
        depth = depth.astype(float) * factor
        v, u = np.where((depth > 0) & (depth <= max_depth))
        xyz = np.column_stack((u, v, np.ones_like(u))) @ np.linalg.inv(k).T
        xyz *= depth[v, u, None]
    else:
        xyz, u, v = _project_lidar(
            _read_array(folder / record["lidar"]),
            _transform(record["T_camera_from_lidar"]),
            k,
            h,
            w,
        )
    keep = xyz[:, 2] <= max_depth
    if record.get("mask"):
        mask = _read_array(folder / record["mask"])
        if mask.shape != (h, w):
            raise ValueError("Mask must be a single channel aligned to the RGB image")
        keep &= mask[v, u] == 0
    positions = xyz[keep] @ t[:3, :3].T + t[:3, 3]
    return np.column_stack((positions, rgb[v[keep], u[keep]]))


def _write_gaussians(output, cloud, voxel):
    # Double position precision preserves centimetres with projected map origins.
    channels = [
        "x",
        "y",
        "z",
        "f_dc_0",
        "f_dc_1",
        "f_dc_2",
        "opacity",
        "scale_0",
        "scale_1",
        "scale_2",
        "rot_0",
        "rot_1",
        "rot_2",
        "rot_3",
    ]
    data = np.zeros(
        len(cloud), dtype=[(n, "<f8" if i < 3 else "<f4") for i, n in enumerate(channels)]
    )
    for j in range(3):
        data[channels[j]] = cloud[:, j]
        data[f"f_dc_{j}"] = (cloud[:, j + 3] / 255.0 - 0.5) / SH_DC
        data[f"scale_{j}"] = np.log(voxel * 0.6)
    data["opacity"] = np.log(0.85 / 0.15)
    data["rot_0"] = 1.0
    props = "".join(
        f"property {'double' if i < 3 else 'float'} {name}\n" for i, name in enumerate(channels)
    )
    header = (
        f"ply\nformat binary_little_endian 1.0\nelement vertex {len(cloud)}\n{props}end_header\n"
    )
    output.parent.mkdir(exist_ok=True, parents=True)
    with output.open("wb") as stream:
        stream.write(header.encode("ascii"))
        data.tofile(stream)


def reconstruct(manifest: str | Path, output: str | Path, voxel=0.12, max_depth=50.0) -> int:
    """Fuse world-space positions and sRGB values by voxel. Return Gaussian count."""
    if not np.isfinite([voxel, max_depth]).all() or min(voxel, max_depth) <= 0:
        raise ValueError("voxel and max_depth must be finite and positive")
    source = Path(manifest)
    spec = json.loads(source.read_text(encoding="utf-8"))
    frames = spec.get("frames")
    if not isinstance(frames, list) or not frames:
        raise ValueError("Expected a nonempty frames array")
    defaults = {k: spec[k] for k in ("K", "depth_scale", "T_camera_from_lidar") if k in spec}
    sums = {}
    for i, frame in enumerate(frames):
        try:
            samples = _samples(source.parent, {**defaults, **frame}, max_depth)
        except (KeyError, OSError, ValueError, TypeError) as error:
            raise ValueError(f"Frame {i}: {error}") from error
        if not len(samples):
            continue
        keys = np.floor(samples[:, :3] / voxel).astype(np.int64)
        voxels, inv, n = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
        reduced = np.column_stack(
            [np.bincount(inv.ravel(), weights=axis) for axis in samples.T] + [n]
        )
        for key, values in zip(map(tuple, voxels.tolist()), reduced, strict=False):
            if key in sums:
                sums[key] += values
            else:
                sums[key] = values.copy()
    if not sums:
        raise ValueError("No valid static samples in range after masking")
    totals = np.stack(list(sums.values()))
    _write_gaussians(Path(output), totals[:, :6] / totals[:, 6, None], voxel)
    return len(sums)


def write_example(folder: str | Path) -> Path:
    """Capture two synthetic RGB-D frames and exclude a moving cyclist."""
    base = Path(folder)
    base.mkdir(parents=True, exist_ok=True)
    rig = CameraRig(width=160, height=90)
    calibration = rig.calibration("front")
    road = ((-20.0, 0.0), (60.0, 0.0))
    parked = Body("parked", "van", Pose(11, -2.4, 0), 4.5, 2.0, 2.6)
    frames = []
    for i in range(2):
        ego = Pose(i * 1.5, 0.0, 0.0)
        moving = Body("cyclist", "cyclist", Pose(7, i - 0.5, np.pi / 2), 1.8, 0.6, 1.7)
        rgb, depth = rig.capture_rgbd(ego, (parked, moving), road)
        _, static_depth = rig.capture_rgbd(ego, (parked,), road)
        exclusion = ((depth != static_depth) * 255).astype(np.uint8)
        t = np.array(calibration["T_body_from_camera"])
        t[0, 3] += ego.x
        record = {
            "rgb": f"rgb{i}.png",
            "depth": f"depth{i}.npy",
            "mask": f"exclude{i}.png",
            "T_world_from_camera": t.tolist(),
        }
        Image.fromarray(rgb).save(base / record["rgb"])
        np.save(base / record["depth"], depth)
        Image.fromarray(exclusion).save(base / record["mask"])
        frames.append(record)
    manifest = base / "manifest.json"
    manifest.write_text(
        json.dumps({"K": calibration["K"], "frames": frames}, indent=2) + "\n", encoding="utf-8"
    )
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", nargs="?", type=Path)
    parser.add_argument("output", nargs="?", type=Path)
    parser.add_argument(
        "--example", type=Path, metavar="DIR", help="Write a tiny synthetic dataset and exit"
    )
    parser.add_argument("--voxel", type=float, default=0.12, help="Voxel side length in metres")
    parser.add_argument("--max-depth", type=float, default=50.0, help="Maximum optical Z in metres")
    args = parser.parse_args()
    try:
        if args.example is not None:
            if args.manifest or args.output:
                parser.error("Use --example DIR separately")
            print(write_example(args.example))
        elif not args.manifest or not args.output:
            parser.error("Provide a manifest and output PLY")
        else:
            count = reconstruct(args.manifest, args.output, args.voxel, args.max_depth)
            print(f"Wrote {count} static Gaussians to {args.output}")
    except (ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
