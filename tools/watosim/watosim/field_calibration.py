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
"""Select a model mixture and decision cut using validation sources only."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import torch

from .branch_data import sample
from .field_model import _tensors, load, split_check

SEEDS = range(10100, 10124)
CUTS = np.array([0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6], np.float32)


def _validation(net, x, u, y):
    if u.ndim == 4:
        x = x.repeat_interleave(4, dim=0)
        u = u.flatten(0, 1)
        y = y.flatten(0, 1)
    with torch.inference_mode():
        predictions = [net.experts(a, b)[:4] for a, b in zip(x.split(16), u.split(16), strict=True)]
    p = [torch.cat(b).numpy() for b in zip(*predictions, strict=True)]
    y = y.numpy().astype(bool)
    # Background values below the smallest candidate threshold in *all*
    # experts cannot affect the thresholded prediction, including blends.
    mask = np.maximum.reduce(p) >= CUTS[0] - 1e-6
    return np.stack([a[mask] for a in p]), y[mask], int(y.sum())


def _quality(data, w):
    p, y, n = data
    z = np.einsum("i,ij->j", np.asarray(w, np.float32), p)
    return np.array([2 * int(((z >= t) & y).sum()) / max(1, int((z >= t).sum()) + n) for t in CUTS])


def calibrate(private, raw, out, val=None):
    torch.set_num_threads(2)
    net = load(raw, raw=True)
    with np.load(private, allow_pickle=False) as d:
        split_check(d)
        real = _validation(net, *_tensors(d, ["validation_x", "validation_u", "validation_y"]))
    if val is None:
        data = map(np.stack, zip(*(sample(seed) for seed in SEEDS), strict=True))
        artificial = _validation(net, *(torch.as_tensor(v, dtype=torch.float32) for v in data))
    else:
        with np.load(val, allow_pickle=False) as d:
            np.testing.assert_array_equal(d["seeds"], list(SEEDS))
            artificial = _validation(net, *_tensors(d, ["x", "u", "y"]))

    def best(candidates):
        def trial(w):
            r, s = _quality(real, w), _quality(artificial, w)
            # Give real sensor transfer twice the weight of the synthetic check.
            v = (2 * r + s) / 3
            i = int(v.argmax())
            return {
                "weights": w,
                "cut": float(CUTS[i]),
                "objective": float(v[i]),
                "real": float(r[i]),
                "synthetic": float(s[i]),
            }

        return max(map(trial, candidates), key=lambda z: z["objective"])

    choice = best(
        [(a / 10, b / 10, (10 - a - b) / 10, 0.0) for a in range(2, 11) for b in range(11 - a)]
    )
    baseline = best([(0, 0, 0, 1)])
    history = best([(0, 0, 1, 0)])
    net.blend.copy_(torch.tensor([*choice["weights"][:3], choice["cut"]]))
    out.mkdir(exist_ok=True, parents=True)
    np.savez_compressed(
        out / "field.npz", **{k: v.detach().numpy() for k, v in net.state_dict().items()}
    )
    report = {
        "weights_order": ["adapted", "synthetic_prior", "three_scan_union", "rigid"],
        "criterion": "2/3 real + 1/3 synthetic validation micro F1, pooled horizons",
        "real_validation_interval_s": [13, 18],
        "synthetic_validation_seeds": [SEEDS.start, SEEDS.stop - 1],
        "fixed_after_selection": choice,
        "matched_rigid": baseline,
        "matched_history": history,
        "checkpoint_sha256": hashlib.sha256((out / "field.npz").read_bytes()).hexdigest(),
    }
    (out / "calibration.json").write_text(json.dumps(report, indent=2))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("private", "raw", "out"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--val", type=Path)
    print(json.dumps(calibrate(**vars(parser.parse_args())), indent=2))
