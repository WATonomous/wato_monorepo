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
"""Fit a static, metric Gaussian scene on CUDA. Training needs only the staged tile."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from .splats import _FIELDS, SH_DC, _read_vertices


def write_cloud(path, means, logits, log_scales, rotations, rgb):
    """Write binary 3DGS PLY compatible with GaussianCloud.read and external viewers."""
    values = np.column_stack([means, (rgb - 0.5) / SH_DC, logits, log_scales, rotations])
    if values.shape[1] != len(_FIELDS) or not len(values) or not np.isfinite(values).all():
        raise ValueError("Invalid Gaussian parameters")
    out = Path(path)
    tmp = out.with_suffix(".tmp")
    with tmp.open("wb") as f:
        f.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(values)}\n".encode())
        for field in _FIELDS:
            f.write(f"property float {field}\n".encode())
        f.write(b"end_header\n")
        values.astype("<f4").tofile(f)
    tmp.replace(out)


def photometric(a, b):
    import torch
    import torch.nn.functional as fn

    # Local SSIM with a uniform window. All inputs are in linear [0,1] code values.
    def avg(x):
        return fn.avg_pool2d(x, 7, 1, 3, count_include_pad=False)

    l1 = (a - b).abs().mean()
    x, y = a.permute(0, 3, 1, 2), b.permute(0, 3, 1, 2)
    mx, my, xx, yy, xy = avg(torch.cat([x, y, x * x, y * y, x * y], 1)).chunk(5, 1)
    score = ((2 * mx * my + 0.0001) * (2 * (xy - mx * my) + 0.0009)) / (
        (mx * mx + my * my + 0.0001) * (xx + yy - mx * mx - my * my + 0.0009)
    )
    return 0.8 * l1 + 0.2 * (1 - score.mean())


def refine_cloud(path, frames, views, ks, indices, ends, background, budget):
    """Allocate detail along high residual image gradients in a fitted PLY."""
    import gsplat
    import torch
    from gsplat.utils import normalized_quat_to_rotmat

    values = _read_vertices(path)
    a = torch.tensor(np.column_stack([values[k] for k in _FIELDS]), device="cuda")
    xyz = a[:, :3].contiguous().requires_grad_()
    op = a[:, 6].sigmoid()
    sc = a[:, 7:10].exp()
    rot = a[:, 10:14].contiguous()
    col = a[:, 3:6] * SH_DC + 0.5
    scores = torch.zeros_like(op)
    seen = torch.zeros_like(op)
    h, w = frames[0].shape[:2]
    for i in indices:
        image, alpha, meta = gsplat.rasterization(
            xyz,
            rot,
            sc,
            op,
            col,
            views[i : i + 1],
            ks[i : i + 1],
            w,
            h,
            packed=True,
            absgrad=True,
            near_plane=1.2,
            far_plane=480.0,
            radius_clip=0.3,
        )
        err = (image + (1 - alpha) * background)[:, : ends[i]] - frames[i][
            None, : ends[i]
        ].float() / 255
        err.square().mean().backward()
        idx = meta["gaussian_ids"].long()
        scores.index_add_(0, idx, meta["means2d"].absgrad.norm(dim=-1))
        seen.index_add_(0, idx, torch.ones_like(idx, dtype=torch.float))
        xyz.grad = None
    score = scores / (seen + 5.0) ** 0.65
    # Keep the original surface as support and add displaced kernels along its major axes.
    select = torch.topk(score, min(budget, int((score > 0).sum()))).indices
    axis = normalized_quat_to_rotmat(torch.nn.functional.normalize(rot[select], dim=1))
    delta = torch.randn_like(sc[select]) * sc[select] * 0.72
    child = xyz.detach()[select] + (axis @ delta.unsqueeze(-1)).squeeze(-1)

    def dup(x):
        return torch.cat((x, x[select]))

    return [
        torch.cat((xyz.detach(), child)),
        torch.cat((a[:, 6], a[select, 6].clamp(-2.0, -0.45))),
        torch.cat((a[:, 7:10], a[select, 7:10] - 0.48)),
        dup(rot),
        dup(col),
    ]


def train(tile, run, steps=11000, seed=33, width=800, refine=None, budget=310000, polish=False):
    import cv2
    import gsplat
    import torch

    if polish and (refine is None or budget < 0):
        raise ValueError("Polish requires a starting cloud and a nonnegative split budget")
    torch.manual_seed(seed)
    if not torch.cuda.is_available():
        raise RuntimeError("A CUDA GPU is required for reality_train")
    run.mkdir(exist_ok=True, parents=True)
    device = "cuda"
    data = np.load(tile / "scene.npz")

    def gpu(a):
        return torch.as_tensor(a, dtype=torch.float32, device=device)

    rng = np.random.default_rng(seed)
    geom = gpu(data["xyz"])
    scale0 = gpu(data["scale"]).log()
    initial = gpu(data["rgb"]) / 255.0
    count = len(geom)
    kind = gpu(data["kind"])
    move_limit = torch.where(kind == 0, 0.1, torch.where(kind == 3, 3.0, 0.48)).unsqueeze(1)
    heights = np.array(data["K"]).copy()
    frames = []
    for i, n in enumerate(data["names"]):
        img = cv2.imread(str(tile / n))
        if img is None:
            raise FileNotFoundError(str(tile / n))
        height = round(width * img.shape[0] / img.shape[1])
        heights[i, 0] *= width / img.shape[1]
        heights[i, 1] *= height / img.shape[0]
        img = cv2.resize(img, (width, height), interpolation=cv2.INTER_AREA)
        frames.append(torch.from_numpy(img[:, :, ::-1].copy()).to(device))
    views = gpu(np.linalg.inv(data["poses"]))
    Ks = gpu(heights)
    test = np.where(data["holdout"])[0].tolist()
    samples = np.where(~data["holdout"])[0]
    if not len(test) or not len(samples):
        raise ValueError("Empty training or evaluation split")
    print(
        torch.cuda.get_device_name(),
        torch.__version__,
        gsplat.__version__,
        count,
        "splats",
        len(samples),
        "training",
        len(test),
        "held out",
        flush=True,
    )
    q = torch.zeros((count, 4), device=device)
    q[:, 0] = 1.0
    params = [
        geom.clone(),
        torch.full((count,), -0.55, device=device),
        scale0.clone(),
        q,
        initial.clone(),
    ]
    if refine:
        params = refine_cloud(
            refine,
            frames,
            views,
            Ks,
            samples,
            ends=[
                int(height * (0.927 if str(n).startswith("images/nn") else 0.854))
                for n in data["names"]
            ],
            background=gpu([[0.49, 0.69, 0.91]]),
            budget=budget,
        )
        geom = params[0].clone()
        scale0 = params[2].clone()
        count = len(geom)
        move_limit = 0.18
        print("Refined count", count, flush=True)
    calibration = refine is not None and budget == 0 and not polish
    if polish:
        move_limit = 0.032
    for i, p in enumerate(params):
        p.requires_grad_(not calibration or i == 4)
    xyz, op, sc, rot, col = params
    rates = [0.0022, 0.035, 0.007, 0.003, 0.007]
    if refine:
        rates = [0.00073, 0.018, 0.004, 0.0014, 0.0048]
    if calibration:
        rates = [0.0, 0.0, 0.0, 0.0, 0.011]
    if polish:
        # A short second pass keeps measured surfaces close to the input.
        rates = [0.000081, 0.004, 0.0013, 0.00022, 0.0037]
    optim = torch.optim.Adam(
        [{"params": [p], "lr": lr} for p, lr in zip(params, rates, strict=True)],
        eps=1e-12,
        fused=True,
    )
    bg = gpu([[0.49, 0.69, 0.91]])
    ends = [
        int(height * (0.927 if str(n).startswith("images/nn") else 0.854)) for n in data["names"]
    ]

    def render(idx):
        rendered, alpha, _ = gsplat.rasterization(
            xyz,
            rot,
            sc.exp(),
            op.sigmoid(),
            col,
            views[idx : idx + 1],
            Ks[idx : idx + 1],
            width,
            height,
            packed=True,
            near_plane=1.2,
            far_plane=480.0,
            radius_clip=0.3,
        )
        return rendered + (1 - alpha) * bg, alpha

    def measure():
        scores = []
        coverage = []
        for i in test:
            pred, alpha = render(i)
            pred = pred[0, : ends[i]].clamp(0, 1)
            truth = frames[i][: ends[i]].float() / 255
            error = torch.mean((pred - truth) ** 2)
            scores.append(float(-10 * torch.log10(error.clamp_min(1e-9))))
            coverage.append(float((alpha[0, : ends[i]] > 0.5).float().mean()))
            if i == test[len(test) // 2]:
                pair = torch.cat([truth, pred], dim=1).mul(255).byte().cpu().numpy()
                cv2.imwrite(str(run / "validation.jpg"), pair[:, :, ::-1])
        return float(np.mean(scores)), float(np.mean(coverage))

    log = []
    start = time.monotonic()
    deck = []
    for step in range(steps + 1):
        if step in {0, 1000, 3000, 6000, 10000, steps}:
            with torch.no_grad():
                psnr, coverage = measure()
                row = {
                    "step": step,
                    "psnr_db": round(psnr, 3),
                    "alpha_over_half": round(coverage, 5),
                    "elapsed_s": round(time.monotonic() - start, 2),
                }
                print(row, flush=True)
                log.append(row)
                if polish:
                    row["polish"] = True
                if step and (not polish or row["psnr_db"] >= max(x["psnr_db"] for x in log[1:])):
                    keep = op.sigmoid() > 0.018
                    write_cloud(
                        run / "scene.ply", *(p[keep].detach().cpu().numpy() for p in params)
                    )
                metrics = {
                    "history": log,
                    "initial_count": count,
                    "held_out": test,
                    "width": width,
                    "height": height,
                    "gpu": torch.cuda.get_device_name(),
                    "torch": str(torch.__version__),
                    "gsplat": gsplat.__version__,
                    "training": len(samples),
                    "seed": seed,
                    "kept": int((op.sigmoid() > 0.018).sum()),
                }
                if polish and step:
                    metrics["best_saved_step"] = max(log[1:], key=lambda x: x["psnr_db"])["step"]
                (run / "fit.json").write_text(json.dumps(metrics, indent=2))
        if step == steps:
            break
        if not deck:
            deck = list(rng.permutation(samples))
        i = deck.pop()
        optim.zero_grad(set_to_none=True)
        pred, _ = render(i)
        end = ends[i]
        target = frames[i][None, :end].float() / 255.0
        if calibration or polish:
            loss = (pred[:, :end] - target).square().mean()
        else:
            loss = photometric(pred[:, :end], target)
        loss.backward()
        if step % 100 == 0:
            for k, (g, lr) in enumerate(zip(optim.param_groups, rates, strict=True)):
                g["lr"] = lr * (0.06 if k == 0 else 0.22) ** (step / steps)
        optim.step()
        with torch.no_grad():
            # Keep the thin ground splats close to measured surfaces. Avoid large floaters.
            xyz.copy_(torch.clamp(xyz, geom - move_limit, geom + move_limit))
            sc.copy_(torch.clamp(sc, scale0 - 2.7, scale0 + 1.15))
            op.clamp_(-8.0, 7.0)
            col.clamp_(-0.08, 1.08)
        if (step + 1) % 500 == 0:
            print(step + 1, round(loss.item(), 4), round(time.monotonic() - start, 1), flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("tile", type=Path)
    p.add_argument("run", type=Path)
    p.add_argument("--steps", type=int, default=11000)
    p.add_argument("--width", type=int, default=800)
    p.add_argument("--seed", type=int, default=33)
    p.add_argument("--refine", type=Path)
    p.add_argument("--budget", type=int, default=310000)
    p.add_argument(
        "--polish",
        action="store_true",
        help="Bound refinement displacement to 3.2 cm, train with image MSE",
    )
    a = p.parse_args()
    if a.steps < 1 or a.width < 64:
        p.error("Expected positive steps and width >=64")
    train(**vars(a))
