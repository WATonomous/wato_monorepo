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
"""Collect future mesh-LiDAR targets offline, after completing a Ring Road branch recording."""

import argparse
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import torch

from watosim.branch_data import HORIZONS, POLICIES, actions, returns
from watosim.branch_model import grids, scores, warp
from watosim.conditions import measured
from watosim.drive import TileDrive
from watosim.dynamics import TICK_HZ, Vehicle, stamp
from watosim.sensing import rotation
from watosim.types import Command


def _hits(scan, heights):
    xyz = scan.points[:, :3].copy()
    xyz[:, 2] = heights
    return returns(xyz[np.isfinite(xyz).all(axis=1)])


def _targets(sim, moves):
    """Fork traffic for each command. Match the model's kinematics, including its zero initial accel."""
    deadlines = [round(horizon * TICK_HZ) for horizon in HORIZONS]
    origin, steering = sim.vehicle.pose, sim.vehicle.steering
    branches = []
    for command, path in zip(actions(origin.speed, steering), moves, strict=True):
        traffic = copy.deepcopy(sim.traffic)
        ego = Vehicle(origin, full_stop=True)
        ego.steering = steering
        targets = []
        for k in range(1, deadlines[-1] + 1):
            ego.submit(command, stamp(k - 1))
            ego.step()
            p = ego.pose
            tick = sim.tick + k
            bodies = traffic.at(tick / TICK_HZ, ego=p)
            if k not in deadlines:
                continue
            x, y = np.array([p.x - origin.x, p.y - origin.y]) @ rotation(origin.yaw)
            observed = [x, y, p.yaw - origin.yaw, p.speed, command.speed, command.steer]
            np.testing.assert_allclose(observed, path[len(targets)], atol=1e-5, rtol=0)
            if traffic.signal and sim.lidar.mesh_actors:
                from watosim.actor_render import signal_actors

                bodies = [*bodies, signal_actors(traffic.signal)[0]]
            raw = sim.lidar.capture(p, stamp(tick), bodies)
            scan = measured(raw, sim.sensors, sim.environment, sim.seed, tick)
            targets.append(_hits(scan, sim.lidar.above_ground(p, scan)))
        branches.append(targets)
    return np.asarray(branches, np.uint8)


def evaluate(tile, run):
    config = json.loads((run / "config.json").read_text())
    sim = TileDrive(tile, **config)
    with np.load(run / "futures.npz", allow_pickle=False) as data:
        times = data["time_ns"]
        preds, moves = data["scores"].astype("f"), data["relative_ego"]
        np.testing.assert_array_equal(data["policies"], POLICIES)
        np.testing.assert_allclose(data["horizons_s"], HORIZONS)
    if not len(times):
        raise ValueError("Requires forecasts after the three-packet warm-up")
    labels, current = [], []
    with (run / "states.jsonl").open() as trace:
        for line in trace:
            state = json.loads(line)
            if sim.tick != state["tick"] or stamp(sim.tick) != state["time_ns"]:
                raise ValueError("Trace clock mismatch")
            if state["time_ns"] == times[len(labels)]:
                digest = hashlib.sha256(sim.last_scan.points.tobytes()).hexdigest()
                if digest != state["scan_sha256"]:
                    raise ValueError("Replayed LiDAR differs from the recording")
                current.append(_hits(sim.last_scan, sim.scan_heights))
                labels.append(_targets(sim, moves[len(labels)]))
                if len(labels) == len(times):
                    break
            sim.control(external=Command(*state["command"]))
            sim.advance()
    if len(labels) != len(times):
        raise ValueError("Missing forecast anchor in trace")
    # Use the same inverse warp and threshold as the model's training evaluation.
    shape = (-1, *preds.shape[2:])
    now = torch.from_numpy(np.stack(current)).repeat_interleave(len(POLICIES), dim=0)
    motion = torch.from_numpy(moves).flatten(0, 1)
    baseline = warp(now, grids(motion)).reshape(shape)
    truth = torch.from_numpy(np.stack(labels)).float().reshape(shape)
    p = torch.from_numpy(preds).reshape(shape)
    same = torch.from_numpy(preds[:, 0]).repeat_interleave(len(POLICIES), dim=0)
    metrics = {
        "source": "post-hoc simulated LiDAR at the forecast poses with forked reactive traffic",
        "anchors": len(times),
        "branches": len(p),
        "target_scans": len(p) * len(HORIZONS),
        "horizons_s": HORIZONS,
        "actions": POLICIES,
        "target_hit_cells": truth.sum((0, 2, 3, 4)).int().tolist(),
        "model": scores(p, truth),
        "rigid_persistence": scores(baseline, truth),
        "always_maintain": scores(same, truth),
    }
    np.savez_compressed(
        run / "tile_targets.npz",
        time_ns=times,
        hits=np.stack(labels),
        current_hits=np.stack(current).astype(np.uint8),
    )
    (run / "tile_scores.json").write_text(json.dumps(metrics, indent=2, allow_nan=False))
    return metrics


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tile", type=Path)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(2)
    print(json.dumps(evaluate(args.tile, args.run), indent=2))
