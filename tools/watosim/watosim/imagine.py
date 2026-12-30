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
"""Advisory action-conditioned forecasts on synchronous Ring Road sensor packets."""

from __future__ import annotations

import hashlib
import json
from collections import deque
from pathlib import Path
from time import perf_counter

import numpy as np

from .branch_data import CELL, HEIGHT_CELLS, HORIZONS, POLICIES, WIDTH
from .branch_model import forecast, load
from .drive_ros import intrinsics
from .dynamics import TICK_HZ
from .radar import Radar
from .reality_view import chase_pose

FREQUENCY = 5
PERIOD = TICK_HZ // FREQUENCY
THRESHOLD = 0.5
CORRIDOR = (2.5, 15.0, 1.5)  # x min, x max, half width in each future ego frame
COLUMNS = ("x_m", "y_m", "yaw_rad", "speed_mps", "speed_request_mps", "steer_request_rad")


def calibration():
    width, height = 640, 512
    return {
        "width": width,
        "height": height,
        "K": intrinsics(width, height),
        "T_body_from_camera": chase_pose([0, 0, 0], 0, 0, -0.241, 1.977),
    }


def _metrics(scores, moves):
    """Per policy and horizon. All comparisons use the same saved score precision."""
    hits = scores >= THRESHOLD
    x0, x1, half = (round(x / CELL) for x in CORRIDOR)
    middle = HEIGHT_CELLS // 2
    window = hits[..., middle - half : middle + half, x0:x1]
    axes = (2, 3, 4)
    p = scores.astype(np.float32)
    return {
        "corridor_hits": window.sum(axes).tolist(),
        "grid_hits": hits.sum(axes).tolist(),
        "changed_vs_maintain": (hits != hits[:1]).sum(axes).tolist(),
        "mean_abs_delta": np.abs(p - p[:1]).mean(axes).tolist(),
        "separation_m": np.linalg.norm(moves[..., :2] - moves[:1, ..., :2], axis=-1).tolist(),
    }


class BranchRecorder:
    """Consume one matched optical image, scan and simulated radar sweep every 200 ms."""

    period = PERIOD

    def __init__(self, sim, ticks):
        path = Path(sim.tile) / "field.npz"
        if path.is_file():
            from .field_model import load as load_field

            self.net = load_field(path)
        else:
            path = Path(sim.tile) / "action.npz"
            self.net = load(path)
        self.model = path.stem
        self.advisory = None
        self.alternates = []
        self.history_hits = []
        self.changed = 0
        if self.model == "field" and (path.parent / "evidence.json").is_file():
            from .evidence import Advisory

            self.advisory = Advisory(path.parent)
            if self.advisory.active:
                self.model = "evidence"
        self.flow = []
        self.digest = hashlib.sha256(path.read_bytes()).hexdigest()
        self.cal = calibration()
        self.radar = Radar(sim.seed)
        self.history = deque(maxlen=3)
        self.frames = []
        self.timings = []
        self.observations = 0
        # A single buffer avoids doubling RAM to stack the 1,798 anchors of a six-minute log.
        n = max(0, (ticks + PERIOD - 1) // PERIOD - 2)
        shape = (n, len(POLICIES), len(HORIZONS))
        self.scores = np.empty((*shape, 3, HEIGHT_CELLS, WIDTH), np.float16)
        self.moves = np.empty((*shape, len(COLUMNS)), np.float32)

    def update(self, sim, cameras):
        frame = sim.frame(cameras)
        ns = frame.time_ns
        if frame.scan is None or frame.scan.time_ns != ns or sim.last_scan.time_ns != ns:
            raise ValueError("Branch forecast requires a co-timed LiDAR scan")
        if self.history and ns - self.history[-1][0] != 200_000_000:
            raise ValueError("Expected consecutive 5 Hz observations")
        image = frame.images.get("front")
        if image is None or image.shape != (512, 640, 3) or image.dtype != np.uint8:
            raise ValueError("Branch forecast requires a 640x512 uint8 RGB front camera")
        xyz = sim.last_scan.points[:, :3].copy()
        xyz[:, 2] = sim.scan_heights
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        # Bodies stop at the radar simulator. Only measured returns enter the model.
        radar = self.radar.capture(frame.ego, frame.bodies, ns)
        self.history.append((ns, frame.ego, xyz, image.copy(), radar))
        self.observations += 1
        if len(self.history) < 3:
            return
        start = perf_counter()
        scores, moves = forecast(
            self.net, tuple(self.history), self.cal, steering=sim.vehicle.steering
        )
        if self.advisory is not None:
            candidate = self.advisory.forecast(tuple(self.history), moves, scores)
            alternate = scores if self.advisory.active else candidate
            # Compare at archive precision. Save only packed alternate hit masks to
            # avoid another large dense 6D tensor during long recordings.
            original_hits = scores.astype("f2") >= THRESHOLD
            candidate_hits = candidate.astype("f2") >= THRESHOLD
            self.changed += int(np.count_nonzero(candidate_hits != original_hits))
            self.alternates.append(np.packbits(alternate.astype("f2") >= THRESHOLD, axis=-1))
            self.history_hits.append(np.packbits(self.advisory.history >= THRESHOLD, axis=-1))
            if self.advisory.active:
                scores = candidate
        self.timings.append(1000 * (perf_counter() - start))
        if not (np.isfinite(scores).all() and np.isfinite(moves).all()):
            raise ValueError("Non-finite branch forecast")
        i = len(self.frames)
        self.scores[i], self.moves[i] = scores, moves
        if (scores < 0).any() or (scores > 1).any():
            raise ValueError("Invalid branch scores")
        flow = getattr(self.net, "last_flow", None)
        if flow is not None:
            field = flow.cpu().numpy()
            if not np.isfinite(field).all() or np.abs(field).max() > 10.001:
                raise ValueError("Invalid learned flow field")
            # Store only occupied columns to bound typical memory for long logs.
            a, h, r, c = np.nonzero(self.scores[i].max(axis=2) >= THRESHOLD)
            self.flow.append(
                np.column_stack((np.full(len(a), i), a, h, r, c, field[a, h, :, r, c])).astype("f")
            )
        self.frames.append(
            {
                "time_ns": ns,
                "lidar_returns": len(xyz),
                "radar_returns": len(radar),
                **_metrics(self.scores[i], self.moves[i]),
            }
        )

    def save(self, out):
        out = Path(out)
        n = len(self.frames)
        np.savez_compressed(
            out / "futures.npz",
            time_ns=np.asarray([f["time_ns"] for f in self.frames], dtype=np.int64),
            scores=self.scores[:n],
            relative_ego=self.moves[:n],
            columns=COLUMNS,
            policies=POLICIES,
            horizons_s=HORIZONS,
            cell_m=CELL,
        )
        if self.flow:
            np.savez_compressed(
                out / "flow.npz",
                rows=np.concatenate(self.flow),
                columns=["window", "action", "horizon", "row", "column", "forward_mps", "left_mps"],
            )
        averages = {}
        if n:
            for key in (
                "grid_hits",
                "corridor_hits",
                "changed_vs_maintain",
                "mean_abs_delta",
                "separation_m",
            ):
                averages[key] = np.mean([f[key] for f in self.frames], axis=0).tolist()
        summary = {
            "mode": "advisory",
            "model": self.model,
            "actuation_enabled": False,
            "flow_columns_saved": sum(len(rows) for rows in self.flow),
            "target": "future LiDAR returns in each branch's own ego frame",
            "checkpoint_sha256": self.digest,
            "sample_hz": FREQUENCY,
            "observations": self.observations,
            "forecasts": n,
            "branches": n * len(POLICIES),
            "policies": list(POLICIES),
            "horizons_s": list(HORIZONS),
            "threshold": THRESHOLD,
            "corridor_x_m": list(CORRIDOR[:2]),
            "corridor_half_width_m": CORRIDOR[2],
            "forecast_ms_median": float(np.median(self.timings)) if n else None,
            "forecast_ms_p95": float(np.percentile(self.timings, 95)) if n else None,
            "mean_by_policy_horizon": averages,
        }
        if self.advisory is not None:
            alternate = "field" if self.advisory.active else "evidence"
            summary["expert_comparison"] = {
                "alternate": alternate,
                "evidence_sha256": self.advisory.digest,
                "field_sha256": self.digest,
                "flow_source": "field",
                "changed_voxels": self.changed,
                "default_changed": self.advisory.active,
            }
            if self.advisory.active:
                summary["checkpoint_sha256"] = self.advisory.digest
            if self.alternates:
                np.savez_compressed(
                    out / "alternate.npz",
                    hits=np.stack(self.alternates),
                    model=alternate,
                    width=WIDTH,
                    point_latest=np.stack(self.history_hits),
                    time_ns=np.asarray([f["time_ns"] for f in self.frames], dtype=np.int64),
                )
        detail = {
            **summary,
            "calibration": {k: np.asarray(v).tolist() for k, v in self.cal.items()},
            "frames": self.frames,
        }
        (out / "imagination.json").write_text(json.dumps(detail, indent=2, allow_nan=False))
        return summary
