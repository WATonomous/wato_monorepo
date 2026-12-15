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
"""Tie a sequence of calibrated windows to one road without assuming constant scale.

Each tile has a rigid pose and one isotropic metric scale. Shared exposures
constrain neighbouring reconstructions. GNSS-corrected camera positions constrain
long-range drift. Pose rows use seconds relative to the first roof sweep.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.distance import pdist
from scipy.spatial.transform import Rotation

from .ring_scenes import fit_pose_pairs
from .survey_extension import _motion_reference


def _source_poses(path, epoch):
    result = {}
    with np.load(path, allow_pickle=False) as data:
        for t, name, m in zip(data["times"], data["names"], data["poses"], strict=True):
            key = (Path(str(name)).parent.name, int(epoch) + round(t * 1.0e9))
            if key in result:
                raise ValueError("Ambiguous exposure in reconstruction")
            result[key] = m
    return result


def _errors(first, second):
    x, r = first
    y, q = second
    norm = np.linalg.norm(x - y, axis=1)
    degrees = np.degrees(Rotation.from_matrix(r @ q.transpose(0, 2, 1)).magnitude())
    return {
        "centre_rmse_m": float(np.sqrt(np.mean(norm**2))),
        "max_centre_error_m": float(norm.max()),
        "angle_p90_deg": float(np.percentile(degrees, 90)),
    }


def fit_chain(windows, cache, *, check_fold=0):
    """Fit ordered (folder name, poses NPZ, epoch ns) triples from one source.

    Every fifth exposure of each camera is withheld globally. Duplicates in
    adjacent windows stay on the same side of the split. Run only on forward
    motion in the actual recording, regardless of the circuit station convention.
    """
    if type(check_fold) is not int or not 0 <= check_fold < 5:
        raise ValueError("Check fold must be 0 through 4")
    if len(windows) < 2 or len({name for name, _, _ in windows}) != len(windows):
        raise ValueError("Expected distinct neighbouring windows")
    epochs = [int(e) for _, _, e in windows]
    if any(b <= a for a, b in zip(epochs, epochs[1:], strict=False)):
        raise ValueError("Expected increasing capture clocks")
    tables = [_source_poses(path, e) for _, path, e in windows]
    with np.load(cache, allow_pickle=False) as data:
        source = json.loads(data["metadata"].item())["sha256"]
        logged = {
            ("nn", int(t)): m
            for t, name, m in zip(
                data["camera_ns"], data["names"], data["camera_to_tile"], strict=True
            )
            if name.startswith("nn/")
        }
    union = set().union(*(table.keys() for table in tables))
    withheld = set()
    for camera in {key[0] for key in union}:
        exposure = sorted(k for k in union if k[0] == camera and (camera != "nn" or k in logged))
        withheld.update(exposure[check_fold::5])
    keys = sorted(union.intersection(logged))
    if len(keys) < 40:
        raise ValueError("Insufficient joint camera positions")
    times = np.array([t - epochs[0] for _, t in keys]) * 1.0e-9
    keep = np.array([key not in withheld for key in keys])
    poses = np.stack([logged[k] for k in keys])
    references = dict(zip(keys, _motion_reference(times, poses, keep), strict=True))
    priors = []
    edges = []
    seed = []

    def rows(a, b, ids):
        return np.stack([a[k] for k in ids]), np.stack([b[k] for k in ids])

    for i, table in enumerate(tables):
        common = sorted(set(table).intersection(references))
        fit = [k for k in common if k not in withheld]
        check = [k for k in common if k in withheld]
        if len(fit) < 25 or len(check) < 5:
            raise ValueError("Insufficient registered front exposures")

        x, y = rows(table, references, fit)
        priors.append(((x, y), rows(table, references, check)))
        # Only non-check exposures enter initialization as well as the solver.
        local = pdist(x[:, :3, 3])
        world = pdist(y[:, :3, 3])
        good = local > 15
        if good.sum() < 10:
            raise ValueError("Insufficient baseline for scale")
        factor = float(np.median(world[good] / local[good]))
        xx = x.copy()
        xx[:, :3, 3] *= factor
        transform, _ = fit_pose_pairs(xx, y)
        seed.extend(
            [*Rotation.from_matrix(transform[:3, :3]).as_rotvec(), *transform[:3, 3], factor]
        )
        if i:
            match = sorted(set(tables[i - 1]).intersection(table))
            first = [k for k in match if k not in withheld]
            second = [k for k in match if k in withheld]
            if len(first) < 15 or len(second) < 4:
                raise ValueError("Insufficient shared camera exposures")
            edges.append((rows(tables[i - 1], table, first), rows(tables[i - 1], table, second)))

    def unpack(v):
        p = v.reshape(-1, 7)
        return Rotation.from_rotvec(p[:, :3]).as_matrix(), p[:, 3:6], p[:, 6]

    def place(model, i, data):
        rotation, translation, scale = model
        return (data[:, :3, 3] @ rotation[i].T) * scale[i] + translation[i], rotation[i] @ data[
            :, :3, :3
        ]

    def extract(data):
        return data[:, :3, 3], data[:, :3, :3]

    def cost(v, weight):
        model = unpack(v)
        terms = []

        def add(left, right, weight, lever):
            a, r = left
            b, q = right
            terms.extend([(a - b).ravel() * weight, (r - q).ravel() * (weight * lever)])

        for i, ((x, y), _) in enumerate(priors):
            # Balance window-level error. Squaring each window's mean
            # squared error discourages a long chain from concentrating
            # most of its drift in a single end window.
            projected = place(model, i, x)
            target = extract(y)
            rms = np.sqrt(np.mean(np.sum((projected[0] - target[0]) ** 2, axis=1)))
            normalizer = np.sqrt(len(priors[0][0][0]) / len(x))
            add(projected, target, normalizer * rms, 1.0)
        for i, ((a, b), _) in enumerate(edges):
            # A ten-metre lever arm makes rotation errors visible while
            # preserving camera roll on a straight road.
            add(place(model, i, a), place(model, i + 1, b), weight, 10.0)
        return np.concatenate(terms)

    # Constrain all training joins first. Use the smallest integer weight
    # that keeps a 20% margin against the held-out seam budgets. No check
    # exposure participates in this search.
    low, high = 0, 32
    accepted = None
    while high > low:
        weight = (high + low) // 2
        result = least_squares(cost, np.array(seed), args=(weight,), x_scale="jac", max_nfev=60)
        if not result.success:
            raise ValueError("Joint position fit did not converge")
        proposal = unpack(result.x)
        residuals = [
            _errors(place(proposal, i, a), place(proposal, i + 1, b))
            for i, ((a, b), _) in enumerate(edges)
        ]
        if all(r["centre_rmse_m"] <= 0.12 and r["angle_p90_deg"] <= 0.8 for r in residuals):
            accepted = (proposal, weight, residuals)
            high = weight
        else:
            low = weight + 1
    if accepted is None:
        raise ValueError("Unable to satisfy the training seam constraints")
    model, weight, residuals = accepted
    output = []
    for i, (name, _, epoch) in enumerate(windows):
        rotation, translation, scale = model
        train, (x, y) = priors[i]
        error = _errors(place(model, i, x), extract(y))
        if (
            not 0.90 <= scale[i] <= 1.10
            or error["centre_rmse_m"] > 0.85
            or error["angle_p90_deg"] > 8
        ):
            raise ValueError(f"Poor agreement with road at {name}: {error}")
        transform = np.eye(4)
        transform[:3, :3] = rotation[i]
        transform[:3, 3] = translation[i]
        entry = {
            "path": name,
            "tile_to_root": transform.tolist(),
            "metres_per_unit": float(scale[i]),
            "epoch_ns": int(epoch),
            "source_sha256": source,
            "time_offset_s": (epoch - epochs[0]) * 1.0e-9,
            "method": "joint_camera_gnss_fit",
            "overlap_weight": weight,
            "shared": len(x) + len(train[0]),
            "held_out": len(x),
            **error,
        }
        if i:
            fit, (x, y) = edges[i - 1]
            seam = _errors(place(model, i - 1, x), place(model, i, y))
            if seam["centre_rmse_m"] > 0.15 or seam["angle_p90_deg"] > 1.0:
                raise ValueError(f"Poor common pose agreement at {name}: {seam}")
            entry["overlap"] = {
                "matched_to": windows[i - 1][0],
                "training_centre_rmse_m": residuals[i - 1]["centre_rmse_m"],
                "shared": len(x) + len(fit[0]),
                "held_out": len(x),
                **seam,
            }
        output.append(entry)
    return output
