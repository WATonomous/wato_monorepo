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
"""Collect disjoint simulated validation and test branches for the measured expert."""

import argparse
from collections import deque
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import torch
from collect_branches import PreviewFront
from score_branches import _targets

from watosim.branch_data import features, rollouts
from watosim.drive import TileDrive
from watosim.evidence_data import project_history
from watosim.imagine import calibration
from watosim.radar import Radar

TRIALS = {
    "validation": [
        ("reactive", 12001, 39.0, 6.0),
        ("cycle", 12002, 42.0, 5.0),
        ("merge", 12003, 35.0, 5.0),
    ],
    "test": [
        ("reactive", 12011, 44.0, 5.5),
        ("cycle", 12012, 45.0, 5.0),
        ("merge", 12013, 40.0, 5.5),
        ("junction", 12014, 43.0, 5.0),
        ("fleet", 12015, 30.0, 5.0),
    ],
}


def collect(tile, out, role):
    torch.set_num_threads(2)
    out.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory() as temp:
        cam = PreviewFront(tile, Path(temp))
        for traffic, seed, start, speed in TRIALS[role]:
            sim = TileDrive(
                tile,
                traffic=traffic,
                seed=seed,
                start=start,
                initial_speed=speed,
                mesh_lidar=True,
                sensors={"camera_hz": 5, "lidar_hz": 10},
            )
            radar = Radar(sim.seed)
            history = deque(maxlen=3)
            rows = []
            for tick in range(240):
                if sim.finished:
                    break
                if tick % 12 == 0:
                    frame = sim.frame(cam(sim))
                    xyz = sim.last_scan.points[:, :3].copy()
                    xyz[:, 2] = sim.scan_heights
                    xyz = xyz[np.isfinite(xyz).all(axis=1)]
                    history.append(
                        (
                            frame.time_ns,
                            frame.ego,
                            xyz,
                            frame.images["front"],
                            radar.capture(frame.ego, frame.bodies, frame.time_ns),
                        )
                    )
                    if len(history) == 3:
                        x = features(tuple(history), calibration())
                        u = rollouts(frame.ego.speed, sim.vehicle.steering)
                        p = project_history(tuple(history), u)
                        rows.append((x, p, u, _targets(sim, u), tick))
                sim.control()
                sim.advance()
            x, p, u, y, t = map(np.stack, zip(*rows, strict=True))
            np.savez_compressed(
                out / f"{seed}.npz", x=x, p=p, u=u, y=y, ticks=t, seed=seed, traffic=traffic
            )
            print(traffic, seed, len(x), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for k in ("tile", "out"):
        parser.add_argument(k, type=Path)
    parser.add_argument("--role", choices=TRIALS, required=True)
    collect(**vars(parser.parse_args()))
