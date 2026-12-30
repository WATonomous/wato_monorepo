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
"""Fit a small appearance correction to calibrated EVE views without publishing them."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import torch

from .cpu_view import PreviewScene

W, H = 640, 512
END = int(H * 0.927)


def capture(tile, source, out):
    import cv2

    torch.set_num_threads(2)
    out.mkdir(parents=True, exist_ok=True)
    with np.load(source / "scene.npz") as d, TemporaryDirectory() as tmp:
        scene = PreviewScene(tile / "scene.ply", Path(tmp))
        names = d["names"]
        front = np.char.startswith(names, "images/nn/")
        test = np.flatnonzero(front & d["holdout"])
        regular = np.flatnonzero(front & ~d["holdout"])[::3]
        train = regular[np.arange(len(regular)) % 7 != 2]
        val = regular[np.arange(len(regular)) % 7 == 2]
        sets = {
            "train": train.tolist(),
            "validation": val.tolist(),
            "appearance_check": test.tolist(),
        }
        if not all(sets.values()):
            raise ValueError("Need training, validation and appearance-check views")
        print({k: len(v) for k, v in sets.items()}, flush=True)
        for i in np.concatenate([regular, test]):
            truth = cv2.imread(str(source / names[i]))
            k = d["K"][i].copy()
            k[:2] *= np.array([[W / truth.shape[1]], [H / truth.shape[0]]])
            truth = cv2.resize(truth, (W, H), interpolation=cv2.INTER_AREA)[:, :, ::-1]
            rgb, alpha, z = scene.render(d["poses"][i], k, W, H)
            sky = np.array([0.49, 0.69, 0.91], dtype="f")
            a = alpha.numpy()
            im = (rgb.numpy() + sky * (1 - a)).clip(0, 1)
            x = np.concatenate([im, a, 1 / (1 + z.numpy()[..., None] / 8)], axis=-1)
            np.savez(out / f"{i}.npz", x=x.astype("f2"), y=truth)
        meta = {
            "scene_sha256": hashlib.sha256((tile / "scene.ply").read_bytes()).hexdigest(),
            "sets": sets,
        }
        (out / "capture.json").write_text(json.dumps(meta, indent=2))


def fit(folder, out):
    from .synthesis_appearance import Appearance

    torch.set_num_threads(2)
    torch.manual_seed(73)
    rng = np.random.default_rng(73)
    report = json.loads((folder / "capture.json").read_text())
    splits = report["sets"]
    ids = sum(splits.values(), [])
    if len(ids) != len(set(ids)):
        raise ValueError("Overlapping view IDs")
    out.mkdir(exist_ok=True, parents=True)
    train = []
    for i in splits["train"]:
        with np.load(folder / f"{i}.npz") as d:
            train.append((d["x"][:END], d["y"][:END]))
    net = Appearance()
    optimizer = torch.optim.AdamW(net.parameters(), lr=0.0025)

    @torch.inference_mode()
    def score(split):
        base, enhanced = [], []
        for i in splits[split]:
            with np.load(folder / f"{i}.npz") as d:
                x = torch.as_tensor(d["x"], dtype=torch.float32).permute(2, 0, 1)[None]
                y = torch.tensor(d["y"]).permute(2, 0, 1)[None] / 255

            def metrics(pred, truth):
                err = (pred - truth)[:, :, :END]
                return [
                    float(-10 * torch.log10(err.square().mean())),
                    float(err.abs().mean() * 255),
                ]

            base.append(metrics(x[:, :3], y))
            enhanced.append(metrics(net(x), y))
        return {
            "columns": ["PSNR_dB", "mae_codes"],
            "baseline": np.mean(base, axis=0).tolist(),
            "refined": np.mean(enhanced, axis=0).tolist(),
            "per_image_baseline": base,
            "per_image_refined": enhanced,
        }

    highest = -1
    report["validation"] = []
    for step in range(1, 601):
        patches = []
        for _ in range(12):
            x, y = train[rng.integers(len(train))]
            i, j = rng.integers([END - 48 + 1, W - 48 + 1])
            patches.append((x[i : i + 48, j : j + 48], y[i : i + 48, j : j + 48]))
        a, b = [
            torch.tensor(np.stack(p), dtype=torch.float32).permute(0, 3, 1, 2)
            for p in zip(*patches, strict=True)
        ]
        loss = (net(a) - b / 255).square().mean()
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        optimizer.step()
        if step % 100 == 0:
            row = score("validation")
            report["validation"].append({"step": step, "metrics": row})
            print(step, row["baseline"], row["refined"], flush=True)
            if row["refined"][0] > highest:
                highest = row["refined"][0]
                report["selected_step"] = step
                np.savez_compressed(
                    out / "appearance.npz",
                    **{k: v.detach().numpy() for k, v in net.state_dict().items()},
                )
    with np.load(out / "appearance.npz") as d:
        net.load_state_dict({k: torch.from_numpy(d[k]) for k in d.files})
    report["weights_sha256"] = hashlib.sha256((out / "appearance.npz").read_bytes()).hexdigest()
    report["appearance_check"] = score("appearance_check")
    report["resolution"] = [W, H]
    report["scored_rows"] = END
    report["seed"] = 73
    report["parameters"] = sum(p.numel() for p in net.parameters())
    (out / "appearance.json").write_text(json.dumps(report, indent=2))
    print("Appearance check", report["appearance_check"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("tile", "source", "out"):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    with TemporaryDirectory() as folder:
        capture(args.tile, args.source, Path(folder))
        fit(Path(folder), args.out)
