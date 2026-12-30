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
"""Optimize a small, static anisotropic Gaussian scene from a posed WATOSim manifest."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

from .reconstruct import _intrinsics, _read_array, _transform, reconstruct
from .splats import _FIELDS, SH_DC, _read_vertices

try:
    import torch
except ImportError as error:
    raise ImportError(
        "Gaussian training needs PyTorch. Install WATOSim with the forecast extra."
    ) from error


def _seed(manifest, data, frames, voxel, max_depth, limit):
    # Bootstrap with training views only. Resolve the source paths before writing
    # an ephemeral manifest so held-out views never contribute positions or RGB.
    seed = {**data, "frames": []}
    for row in frames:
        record = dict(row)
        for k in ("rgb", "depth", "mask", "lidar"):
            if k in row and row[k]:
                record[k] = str((manifest.parent / row[k]).resolve())
        seed["frames"].append(record)
    with TemporaryDirectory() as tmp:
        source = Path(tmp) / "seed.json"
        source.write_text(json.dumps(seed))
        ply = source.with_suffix(".ply")
        reconstruct(source, ply, voxel=voxel, max_depth=max_depth)
        points = _read_vertices(ply)
        ids = np.arange(len(points))
        if len(points) > limit:
            ids = np.sort(np.random.default_rng(42).choice(len(points), limit, replace=False))
        seed_values = np.stack([points[name][ids] for name in _FIELDS], axis=1)
        del points
        return seed_values


def _view(row, folder, width, origin, device):
    k = _intrinsics(row["K"])
    transform = _transform(row["T_world_from_camera"])
    with Image.open(folder / row["rgb"]) as image:
        w, h = image.size
        size = min(width, w), max(1, round(h * min(width, w) / w))
        rgb = np.array(image.convert("RGB").resize(size, Image.Resampling.LANCZOS))
    mask = np.ones(rgb.shape[:2], dtype=bool)
    if row.get("mask"):
        values = _read_array(folder / row["mask"])
        if values.shape != (h, w):
            raise ValueError("Mask must be a single channel aligned to the RGB image")
        # A resized pixel touching any excluded area is ineligible.
        excluded = Image.fromarray((values != 0).astype(np.uint8) * 255)
        mask &= np.array(excluded.resize(size, Image.Resampling.BOX)) == 0
    sx, sy = size[0] / w, size[1] / h
    shift = np.array([[sx, 0, (sx - 1) / 2], [0, sy, (sy - 1) / 2], [0, 0, 1]])
    projection = shift @ k @ transform[:3, :3].T
    center = transform[:3, 3] - origin
    return (
        torch.as_tensor(rgb, device=device).float() / 255,
        torch.as_tensor(mask, device=device),
        torch.as_tensor(projection, dtype=torch.float32, device=device),
        torch.as_tensor(center, dtype=torch.float32, device=device),
    )


def _basis(q):
    w, x, y, z = torch.nn.functional.normalize(q, dim=1).unbind(1)
    return torch.stack(
        (
            1 - 2 * (y * y + z * z),
            2 * (x * y - w * z),
            2 * (x * z + w * y),
            2 * (x * y + w * z),
            1 - 2 * (x * x + z * z),
            2 * (y * z - w * x),
            2 * (x * z - w * y),
            2 * (y * z + w * x),
            1 - 2 * (x * x + y * y),
        ),
        dim=1,
    ).reshape(-1, 3, 3)


def _render(params, view):
    """Project covariance, bin finite footprints, composite front to back per pixel."""
    means, colors, opacity, scales, rotations = params
    image, _, p, center = view
    h, w = image.shape[:2]
    projected = (means - center) @ p.T
    valid = torch.where(projected[:, 2] > 0.08)[0]
    ids = valid[projected[valid, 2].argsort(stable=True)]
    z = projected[ids, 2]
    uv = projected[ids, :2] / z[:, None]
    jac = (p[:2] - uv[:, :, None] * p[2]) / z[:, None, None]
    basis = _basis(rotations[ids]) * scales[ids, None, :]
    ellipse = jac @ basis
    cov = ellipse @ ellipse.transpose(1, 2)
    a, b, c = cov[:, 0, 0] + 0.30, cov[:, 0, 1], cov[:, 1, 1] + 0.30
    # Binning and ordering are discrete. Keep gradients through all contributions
    # inside the current ellipses, with bounded support for very close points.
    with torch.no_grad():
        radii = (3 * torch.stack((a, c), dim=1).sqrt()).clamp_max(24)
        lo = (uv - radii).ceil().long().clamp_min(0)
        hi = torch.minimum((uv + radii).floor().long() + 1, lo.new_tensor([w, h]))
        dims = (hi - lo).clamp_min(0)
        counts = dims[:, 0] * dims[:, 1]
        owner = torch.repeat_interleave(counts)
        local = torch.arange(len(owner), device=owner.device) - (counts.cumsum(0) - counts)[owner]
        x = lo[owner, 0] + local % dims[owner, 0]
        y = lo[owner, 1] + local // dims[owner, 0]
    dx = x - uv[owner, 0]
    dy = y - uv[owner, 1]
    d2 = (c[owner] * dx.square() - 2 * b[owner] * dx * dy + a[owner] * dy.square()) / (
        a * c - b.square()
    )[owner].clamp_min(1e-6)
    keep = torch.where(d2 <= 9)[0]
    if not len(keep):
        return torch.zeros_like(image), torch.zeros_like(image[:, :, 0])
    pixels = y * w + x
    order = keep[pixels[keep].argsort(stable=True)]
    pixel = pixels[order]
    source = ids[owner[order]]
    alpha = opacity[source] * torch.exp(-0.5 * d2[order])
    # Stable pixel sorting preserves increasing depth. Subtract the log prefix
    # at the start of each pixel to avoid transmittance across unrelated rays.
    _, counts = torch.unique_consecutive(pixel, return_counts=True)
    starts = counts.cumsum(0) - counts
    logt = torch.log1p(-alpha.double())
    prefix = torch.cat((logt.new_zeros(1), logt.cumsum(0)))[:-1]
    transmission = torch.exp(prefix - torch.repeat_interleave(prefix[starts], counts)).float()
    weight = transmission * alpha
    rgba = torch.cat((colors[source] * weight[:, None], weight[:, None]), dim=1)
    result = image.new_zeros((h * w, 4)).index_add(0, pixel, rgba).reshape(h, w, 4)
    return result[:, :, :3], result[:, :, 3]


def _export(path, params, origin):
    means, colors, opacity, scales, rotations = (v.detach().cpu().numpy() for v in params)
    rotation = rotations / np.linalg.norm(rotations, axis=1, keepdims=True)
    data = np.column_stack(
        (
            means + origin,
            (colors - 0.5) / SH_DC,
            np.log(opacity / (1 - opacity)),
            np.log(scales),
            rotation,
        )
    )
    if not np.isfinite(data).all():
        raise ValueError("Non-finite optimized parameters")
    dtype = np.dtype([(name, "<f8" if i < 3 else "<f4") for i, name in enumerate(_FIELDS)])
    points = np.empty(len(data), dtype=dtype)
    header = f"ply\nformat binary_little_endian 1.0\nelement vertex {len(points)}\n"
    for i, name in enumerate(_FIELDS):
        points[name] = data[:, i]
        header += f"property {'double' if i < 3 else 'float'} {name}\n"
    with path.open("wb") as stream:
        stream.write((header + "end_header\n").encode("ascii"))
        points.tofile(stream)


def fit(
    manifest: str | Path,
    output: str | Path,
    *,
    steps=80,
    voxel=0.25,
    max_depth=45.0,
    max_points=4096,
    width=160,
    holdout=0,
    device="cpu",
    preview=None,
):
    """Fit a fixed number of anisotropic, degree-zero Gaussians and return diagnostics."""
    source, out = Path(manifest), Path(output)
    if out.suffix.lower() != ".ply":
        raise ValueError("Expected .ply output")
    if preview and Path(preview).suffix.lower() != ".png":
        raise ValueError("Expected a .png preview")
    data = json.loads(source.read_text())
    rows = data["frames"]
    split = len(rows) - holdout
    if min(steps, max_points, width, split) < 1 or holdout < 0:
        raise ValueError(
            "Expected positive steps, max_points, width and at least one training frame"
        )
    if device == "cuda" and not torch.cuda.is_available():
        raise ValueError("CUDA is unavailable. Select --device cpu.")
    seed = _seed(source, data, rows[:split], voxel, max_depth, max_points)
    # Subtract a local origin in float64 before optimizing in float32. This
    # preserves centimetre-scale detail with large projected map coordinates.
    origin = seed[:, :3].mean(0)
    views = [
        _view({"K": data.get("K"), **row}, source.parent, width, origin, device) for row in rows
    ]
    initial = torch.tensor(seed[:, :3] - origin, dtype=torch.float32, device=device)
    values = torch.tensor(seed[:, 3:], dtype=torch.float32, device=device)
    offset = torch.zeros_like(initial, requires_grad=True)
    color = torch.logit((0.5 + SH_DC * values[:, :3]).clamp(0.01, 0.99)).requires_grad_()
    opacity = values[:, 3].clone().requires_grad_()
    scale = values[:, 4:7].clone().requires_grad_()
    rotation = values[:, 7:11].clone().requires_grad_()
    optimizer = torch.optim.Adam(
        [
            {"params": [color, opacity], "lr": 0.08},
            {"params": [offset, scale], "lr": 0.035},
            {"params": [rotation], "lr": 0.015},
        ]
    )

    def parameters():
        return (
            initial + voxel * torch.tanh(offset),
            color.sigmoid(),
            opacity.clamp(-8, 8).sigmoid(),
            scale.exp().clamp(voxel * 0.12, voxel * 2.0),
            rotation,
        )

    # Compare exactly the same static, initially observed pixels before and
    # after training. Black is the fixed background for this fitting objective.
    masks = []

    @torch.no_grad()
    def evaluate():
        scores = []
        for i, view in enumerate(views):
            rgb, alpha = _render(parameters(), view)
            if len(masks) <= i:
                masks.append(view[1] & (alpha > 0.1))
            if not masks[i].any():
                raise ValueError(f"Frame {i} has no visible unmasked seed pixels")
            scores.append(float((rgb[masks[i]] - view[0][masks[i]]).abs().mean()))
        result = {"train_mae": float(np.mean(scores[:split]))}
        if holdout:
            result["heldout_mae"] = float(np.mean(scores[split:]))
        return result

    before = evaluate()
    order = np.random.default_rng(13)
    for step in range(steps):
        if step % split == 0:
            batch = order.permutation(split)
        index = batch[step % split]
        view = views[index]
        optimizer.zero_grad(set_to_none=True)
        rgb, _ = _render(parameters(), view)
        mask = masks[index]
        photo = (rgb[mask] - view[0][mask]).abs().mean()
        penalty = 0.003 * offset.square().mean() + 0.002 * (scale - values[:, 4:7]).square().mean()
        loss = photo + penalty
        if not torch.isfinite(loss):
            raise ValueError(f"Divergent loss at step {step}")
        loss.backward()
        optimizer.step()
    result = {
        "points": len(seed),
        "steps": steps,
        "width": width,
        "voxel": voxel,
        "max_depth": max_depth,
        "world_frame": data.get("world_frame"),
        "device": device,
        "train_frames": split,
        "heldout_frames": holdout,
        "pixels_per_frame": [int(mask.sum()) for mask in masks],
        "coverage_per_frame": [float(mask.float().mean()) for mask in masks],
        "before": before,
        "after": evaluate(),
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    _export(out, parameters(), origin)
    if preview:
        # Render the final pose from the learned scene alone. Encode straight
        # alpha, leaving areas unsupported by any Gaussian transparent.
        with torch.no_grad():
            rgb, alpha = _render(parameters(), views[-1])
            rgba = torch.cat((rgb / alpha[:, :, None].clamp_min(1e-8), alpha[:, :, None]), dim=2)
            pixels = (rgba.clamp(0, 1) * 255).round().byte().cpu().numpy()
            Path(preview).parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(pixels).save(preview)
    out.with_suffix(".fit.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--steps", type=int, default=80)
    parser.add_argument("--voxel", type=float, default=0.25)
    parser.add_argument("--max-depth", type=float, default=45.0)
    parser.add_argument("--max-points", type=int, default=4096)
    parser.add_argument("--width", type=int, default=160)
    parser.add_argument(
        "--holdout", type=int, default=0, help="Reserve last N views before seeding"
    )
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument(
        "--preview", type=Path, help="Render the final camera pose to a transparent PNG"
    )
    try:
        result = fit(**vars(parser.parse_args()))
        print(json.dumps(result, indent=2))
    except (ValueError, KeyError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
