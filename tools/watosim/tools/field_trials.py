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
"""Generate independently simulated evaluation episodes. Never used for fitting."""

import argparse
import hashlib
import json
from collections import deque
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import torch
from collect_branches import PreviewFront
from score_branches import _targets

from watosim.branch_data import features, rollouts
from watosim.drive import TileDrive
from watosim.imagine import calibration
from watosim.radar import Radar

TRIALS = [
    ("reactive", 41, 45.0, 5.0),
    ("cycle", 4101, 46.0, 5.5),
    ("merge", 4102, 39.0, 6.0),
    ("junction", 4103, 45.0, 6.0),
    ("fleet", 4104, 31.0, 4.5),
]


def collect(tile, out):
    out.mkdir(exist_ok=True, parents=True)
    torch.set_num_threads(2)
    with TemporaryDirectory() as tmp:
        cam = PreviewFront(tile, Path(tmp))
        for traffic, seed, start, speed in TRIALS:
            print("Simulating", traffic, flush=True)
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
            trials = []
            for t in range(240):
                if sim.finished:
                    break
                if t % 12 == 0:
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
                        # Branch labels are freshly raycast on copied traffic, separately from x.
                        trials.append(
                            (
                                x,
                                u,
                                _targets(sim, u),
                                t,
                                hashlib.sha256(sim.last_scan.points.tobytes()).hexdigest(),
                            )
                        )
                sim.control()
                sim.advance()
            x, u, y, t, d = map(np.stack, zip(*trials, strict=True))
            np.savez_compressed(
                out / (traffic + ".npz"), x=x.astype("f2"), u=u, y=y, ticks=t, sha=d, seed=seed
            )
            print("Saved", len(x), "windows", flush=True)
            if traffic == "reactive":
                root = tile.parent / "reports/branches/ring-road"
                with (
                    np.load(root / "tile_targets.npz") as labels,
                    np.load(root / "futures.npz") as motion,
                ):
                    np.testing.assert_array_equal(labels["hits"], y)
                    np.testing.assert_array_equal(labels["current_hits"], x[:, -9:-6])
                    np.testing.assert_array_equal(motion["relative_ego"], u)
                digests = {
                    s["tick"]: s["scan_sha256"]
                    for s in map(json.loads, (root / "states.jsonl").read_text().splitlines())
                    if "scan_sha256" in s
                }
                assert all(digests[i] == s for i, s in zip(t, d, strict=True))
                print("Matched archived branch labels, query poses and scans", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tile", type=Path)
    parser.add_argument("out", type=Path)
    collect(**vars(parser.parse_args()))
