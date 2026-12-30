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
"""Accelerated, matched car-following experiments for the measured Ring Road tile.

Only the 10 Hz screen uses longitudinal proxies. Confirmations run the 60 Hz
TileDrive controller, with a fresh reactive traffic instance for each branch.
"""

from __future__ import annotations

import hashlib
import json
import math
import random
from collections import deque
from pathlib import Path

import numpy as np

from .fleet import FLEET
from .reactive import _Agent, validate

MODEL = Path(__file__).with_name("data") / "gap_response.txt"
BRANCHES = ("learned", "lower_cruise", "rule_only")
NAMES = ("rear", "eve", "lead", "van", "pace")
MODELS = ("sedan", None, "sedan", "van", "sedan")
LENGTH = tuple(FLEET[m]["size"][0] if m else 4.12 for m in MODELS)
EGO = 1
HZ = 10
FIELDS = (
    "rear_x",
    "lead_x",
    "van_x",
    "pace_x",
    "rear_v",
    "ego_v",
    "lead_v",
    "van_v",
    "pace_v",
    "rear_cruise",
    "ego_cruise",
    "lead_cruise",
    "van_cruise",
    "pace_cruise",
)


def fit(log):
    """Fit one second of pair spacing change. Retain aggregate values only."""
    from .traffic_model import _rate, read_pairs, split_windows

    pairs, meta = read_pairs(log)
    train, test = split_windows(pairs, meta["duration_s"])

    def features(rows):
        h = np.stack([w.history for w in rows])
        rate = _rate(h)
        recent = (h[:, -1] - h[:, -3]) / 0.4
        x = np.column_stack([np.ones(len(rows)), rate, recent - rate])
        return x, np.asarray([w.future[-1] for w in rows]) - h[:, -1]

    x, y = features(train)
    weights = np.linalg.solve(x.T @ x + np.eye(x.shape[1]), x.T @ y)
    z, future = features(test)
    return {
        "schema": "watosim.gap_response.v1",
        "coefficients": weights.tolist(),
        "features": ["constant", "gap_rate_1s", "gap_rate_0.4s_minus_gap_rate_1s"],
        "fit": {
            **meta,
            "fit_windows": len(train),
            "evaluation_windows": len(test),
            "fit_pairs": len({w.pair for w in train}),
            "evaluation_pairs": len({w.pair for w in test}),
            "mae_at_1s_m": {
                "hold": float(np.mean(abs(future))),
                "linear_trend": float(np.mean(abs(future - z[:, 1]))),
                "ridge": float(np.mean(abs(future - z @ weights))),
            },
        },
    }


def load_model(path=MODEL):
    raw = Path(path).read_bytes()
    obj = json.loads(raw)
    weights = obj.get("coefficients")
    if (
        obj.get("schema") != "watosim.gap_response.v1"
        or not isinstance(weights, list)
        or len(weights) != 3
        or not all(type(w) in (int, float) and math.isfinite(w) and abs(w) < 10 for w in weights)
    ):
        raise ValueError("Invalid gap response coefficients")
    return tuple(weights), hashlib.sha256(raw).hexdigest()


def generate(case_id, seed):
    """The same stream generates each global ID regardless of shard or batch size."""
    if not 0 <= case_id < 2**32 or not 0 <= seed < 2**32:
        raise ValueError("Expected an unsigned global ID and seed")
    rng = random.Random((seed << 32) | case_id)

    def draw(lo, hi):
        return round(rng.uniform(lo, hi), 4)

    # Increasing x order. Minimum initial bumper separation exceeds 3 m.
    return (
        draw(10, 18),
        draw(35, 58),
        draw(68, 80),
        draw(94, 104),
        draw(2, 12),
        draw(3, 12),
        draw(0, 10),
        draw(1, 8),
        draw(0, 5),
        draw(6, 12),
        draw(7, 12),
        draw(5, 11),
        draw(4, 9),
        0.0 if rng.random() < 0.35 else draw(2, 7),
    )


def scene(params, branch, seed):
    if branch not in BRANCHES or len(params) != len(FIELDS):
        raise ValueError("Unknown counterfactual or invalid scene")
    x = [params[0], 27.0, *params[1:4]]
    actors = [
        {
            "id": name,
            "model": MODELS[i],
            "x": x[i],
            "speed": params[i + 4],
            "desired": params[i + 9],
        }
        for i, name in enumerate(NAMES)
        if i != EGO
    ]
    return {
        "initial_speed": params[4 + EGO],
        "speed": params[9 + EGO] * (0.65 if branch == "lower_cruise" else 1.0),
        "traffic": validate({"seed": seed, "actors": actors}),
        "seed": seed,
    }


def residual(history, weights):
    # OLS slope for the six anchors [-1.0, -0.8, ..., 0]. Works for tensors and scalars.
    rate = (
        (history[5] - history[0]) * 5 + (history[4] - history[1]) * 3 + history[3] - history[2]
    ) / 7
    recent = (history[5] - history[3]) / 0.4
    b, trend, change = weights
    predicted = b + trend * rate + change * (recent - rate)
    # A one-second quadratic gap change under a locally constant lead speed:
    # delta gap = current gap rate - 0.5 * follower acceleration.
    return 2 * (recent - predicted)


def rollout(cases, seconds, weights, device="cpu"):
    """Return [case, branch, metric] on CPU. Only one device transfer after the loop."""
    import torch

    if not len(cases) or not (1 <= seconds <= 8) or not float(seconds * HZ).is_integer():
        raise ValueError("Expected cases and 1–8 s at 100 ms resolution")
    data = torch.as_tensor(cases, device=device, dtype=torch.float32)
    if data.ndim != 2 or data.shape[1] != len(FIELDS):
        raise ValueError("Invalid parameter tensor")

    def constant(values):
        return torch.tensor(values, dtype=data.dtype, device=device)

    # Simulate all branches together, sharing initial states but no mutable tensors.
    data = data[:, None, :].expand(-1, len(BRANCHES), -1)
    x = torch.cat((data[..., :1], torch.full_like(data[..., :1], 27), data[..., 1:4]), -1)
    v = data[..., 4:9]
    target = data[..., 9:] * constant([[1, 1, 1, 1, 1], [1, 0.65, 1, 1, 1], [1, 1, 1, 1, 1]])
    learned = constant([[1], [1], [0]])
    ego = constant([0, 1, 0, 0, 0]).bool()
    jerk = constant([11, 30, 11, 11, 11])
    dims = constant([(a + b) / 2.0 for a, b in zip(LENGTH[:-1], LENGTH[1:], strict=True)])
    a = torch.zeros_like(v)
    rear0 = x[..., 0]
    best = torch.full_like(x[..., :-1], 1e4)
    first = torch.full_like(v[..., 0], -1.0)
    peak = torch.zeros_like(first)
    history = deque(maxlen=6)
    correction = torch.zeros_like(best)
    valid = torch.zeros_like(best)
    dt = 1 / HZ
    steps = int(seconds * HZ)
    for i in range(steps + 1):
        spacing = x[..., 1:] - x[..., :-1]
        gap = spacing - dims
        alive = first < 0
        on_tile = x[..., 1:] <= 134.0
        best = torch.where(alive.unsqueeze(-1) & on_tile, torch.minimum(gap, best), best)
        impact = ((gap <= 0) & on_tile).any(-1)
        first = torch.where(alive & impact, i * dt, first)
        if i == steps:
            break
        if i % 2 == 0:
            history.append(spacing)
            valid = torch.where((spacing >= 5) & (spacing <= 55) & on_tile, valid + 1, 0.0)
            if len(history) == 6:
                correction = residual(history, weights).clamp(-2.0, 1.0) * learned
        # Every driver reacts to the same pre-update snapshot. The known vehicle
        # order is valid until the first overlap, where the entire branch freezes.
        follow = v[..., :-1]
        delta = follow - v[..., 1:]
        desired = 2.3 + (1.25 * follow + follow * delta / (2 * math.sqrt(6))).clamp_min(0)
        interaction = -2.0 * (desired / gap.clamp_min(0.1)).square()
        use = (valid >= 6) & on_tile
        interaction = torch.where(on_tile, interaction, 0.0)
        free = 2 * (1 - (v / target.clamp_min(0.1)).pow(4))
        demand = free + torch.cat([interaction, torch.zeros_like(v[..., -1:])], -1)
        demand = torch.where(target == 0, -3.5, demand).clamp(-6, 2)
        correction_term = torch.where(use, correction * 0.5, 0.0)
        adjustment = torch.cat([correction_term, torch.zeros_like(v[..., -1:])], -1)
        demand = (demand + adjustment).clamp(-6, 2)
        # EVE uses a reduced longitudinal servo and braking envelope. It has no
        # access to fitted weights. The full verifier uses actual scan returns.
        speed = v[..., EGO]
        near = gap[..., EGO] + 2.06
        closing = delta[..., EGO].clamp_min(0)
        brake = (near < (6.1 + 0.32 * speed + closing.square() / 8.8)) & on_tile[..., EGO]
        lead = v[..., EGO + 1]
        request = torch.minimum(
            target[..., EGO], (lead + 0.65 * (near - 6.8 - 1.5 * speed)).clamp_min(0)
        )
        request = torch.where(on_tile[..., EGO] & (near < 31), request, target[..., EGO])
        servo = torch.where(brake, -6.0, (request - speed) * 3.0).clamp(-6.0, 2.3)
        demand = torch.where(ego, servo.unsqueeze(-1), demand)
        # Midpoint position under the jerk-limited speed increment.
        a = a + torch.clamp(demand - a, min=-dt * jerk, max=dt * jerk)
        running = (first < 0).unsqueeze(-1)
        updated = torch.where(running, (v + dt * a).clamp_min(0), v)
        x = torch.where(running, x + 0.5 * dt * (v + updated), x)
        peak = torch.maximum(peak, (speed - updated[..., EGO]) / dt)
        a = torch.where(updated == 0, 0.0, a)
        v = updated
    metrics = torch.cat(
        [best, torch.stack([first, peak, x[..., EGO] - 27, x[..., 0] - rear0], -1)], -1
    )
    result = metrics.cpu().numpy()
    if not np.isfinite(result).all():
        raise ValueError("Non-finite batched state")
    return result


class LearnedFollower(_Agent):
    """Same residual on top of the full simulator's reactive actor model."""

    def __init__(self, spec, weights):
        super().__init__(spec)
        self.weights = weights
        self.history = deque(maxlen=6)
        self.leader = None
        self.correction = 0.0

    def decide(self, t, traffic, signal):
        rule = super().decide(t, traffic, signal)
        if round(t * 60) % 12 == 0:
            leaders = [
                (x - self.x, "eve" if driver is None else driver.spec["id"])
                for driver, x, d, _, _, _ in traffic
                if driver is not self and x > self.x and abs(d - self.d) < 1.5
            ]
            spacing, leader = min(leaders, default=(math.inf, None))
            if leader != self.leader or not 5 <= spacing <= 55:
                self.history.clear()
                self.correction = 0.0
                self.leader = leader
            if 5 <= spacing <= 55:
                self.history.append(spacing)
                if len(self.history) == 6:
                    self.correction = 0.5 * min(
                        1.0, max(-2.0, residual(self.history, self.weights))
                    )
        if self.desired == 0:
            return rule
        return max(-6.0, min(2.0, rule + self.correction))


def vehicle_world(tile, params, branch, seed, weights):
    from .drive import TileDrive

    sim = TileDrive(tile, **scene(params, branch, seed), mesh_lidar=True)
    if branch != "rule_only":
        world = sim.traffic.world
        if world.pending or world.tick != 0:
            raise ValueError("The fit assumes all vehicles are present at startup")
        world.agents = [LearnedFollower(a.spec, weights) for a in world.agents]
    return sim
