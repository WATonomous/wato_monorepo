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
"""Branching sensor examples. Only future LiDAR returns supervise the network."""

from __future__ import annotations

import math
import os
from dataclasses import replace

import numpy as np

from .dynamics import Vehicle, stamp
from .radar import Radar
from .render import CameraRig
from .sensing import HEIGHT, Lidar, rotation
from .types import Body, Command, Pose

HORIZONS = (0.4, 0.8, 1.2)
POLICIES = ("maintain", "brake", "left", "right")
WIDTH = 72
HEIGHT_CELLS = 36
CELL = 0.5
CHANNELS = 9


def actions(speed, steering=0.0):
    return (
        Command(speed, steering),
        Command(0, steering),
        Command(speed, steering + 0.105),
        Command(speed, steering - 0.105),
    )


def rollouts(speed, steering=0.0, commands=None):
    """Predict relative motion with the same actuated bicycle model used in the simulator."""
    moves = []
    for cmd in commands or actions(speed, steering):
        car = Vehicle(Pose(0.0, 0.0, 0.0, speed), full_stop=True)
        car.steering = steering
        poses = []
        for k in range(72):
            car.submit(cmd, stamp(k))
            car.step()
            if (k + 1) % 24 == 0:
                p = car.pose
                poses.append((p.x, p.y, p.yaw, p.speed, cmd.speed, cmd.steer))
        moves.append(poses)
    return np.asarray(moves, np.float32)


def cells(points):
    ix = np.floor(points[:, 0] / CELL).astype(int)
    iy = np.floor(points[:, 1] / CELL + HEIGHT_CELLS / 2).astype(int)
    iz = np.floor((points[:, 2] - 0.18) / 0.8).astype(int)
    keep = (ix >= 0) & (ix < WIDTH) & (iy >= 0) & (iy < HEIGHT_CELLS) & (iz >= 0) & (iz < 3)
    return keep, (iz[keep], iy[keep], ix[keep])


def returns(xyz):
    hit = np.zeros((3, HEIGHT_CELLS, WIDTH), np.float32)
    hit[cells(xyz)[1]] = 1
    return hit


def align(xyz, pose, anchor):
    xyz = xyz.copy()
    xyz[:, :2] = xyz[:, :2] @ rotation(pose.yaw - anchor.yaw).T + np.array(
        [pose.x - anchor.x, pose.y - anchor.y]
    ) @ rotation(anchor.yaw)
    return xyz


def features(packets, cal):
    """Three 5 Hz observations with vehicle-frame XYZ, co-timed RGB, radial Doppler and pose."""
    if len(packets) != 3 or any(
        b[0] - a[0] != 200_000_000 for a, b in zip(packets[:-1], packets[1:], strict=True)
    ):
        raise ValueError("Expected exactly three 5 Hz packets")
    anchor = packets[-1][1]
    t = np.asarray(cal["T_body_from_camera"])
    k = np.asarray(cal["K"])
    result = []
    for _, pose, xyz, image, radar in packets:
        if image.shape != (cal["height"], cal["width"], 3):
            raise ValueError("Camera dimensions differ from calibration")
        frame = np.zeros((CHANNELS, HEIGHT_CELLS, WIDTH), np.float32)
        keep, (z, y, x) = cells(align(xyz, pose, anchor))
        frame[z, y, x] = 1
        optical = (xyz[keep] - t[:3, 3]) @ t[:3, :3]
        valid = optical[:, 2] > 0.1
        uvw = optical[valid] @ k.T
        uv = np.rint(uvw[:, :2] / uvw[:, 2:]).astype(int)
        good = ((uv >= 0) & (uv < [image.shape[1], image.shape[0]])).all(axis=1)
        pixel = image[uv[good, 1], uv[good, 0]] / 255.0
        idx = (y[valid][good], x[valid][good])
        np.add.at(frame[6], idx, 1)
        for i in range(3):
            np.add.at(frame[3 + i], idx, pixel[:, i])
        frame[3:6] /= np.maximum(frame[6], 1)
        frame[6] = frame[6] > 0
        valid, (_, y, x) = cells(align(radar[:, :3], pose, anchor))
        d = radar[valid, :2] - [1.9, 0]
        doppler = radar[valid, 3] + pose.speed * d[:, 0] / np.maximum(
            0.01, np.linalg.norm(d, axis=1)
        )
        np.add.at(frame[7], (y, x), 1)
        np.add.at(frame[8], (y, x), doppler / 10.0)
        frame[8] /= np.maximum(1, frame[7])
        frame[7] = frame[7] > 0
        result.append(frame)
    return np.concatenate(result)


def sample(seed):
    rng = np.random.default_rng(seed)
    speed = rng.uniform(2.0, 10.0)
    lidar = Lidar(seed, library=os.environ.get("WATOSIM_NATIVE"))
    radar = Radar(seed)
    rig = CameraRig(width=160, height=90)
    bodies = []

    def add(kind, x, y, yaw, v, length, width, height):
        bodies.append(Body(str(len(bodies)), kind, Pose(x, y, yaw, v), length, width, height))

    sign = rng.choice([-1, 1])
    add(
        "cyclist" if seed % 2 else "pedestrian",
        rng.uniform(8, 25),
        sign * rng.uniform(0.2, 6),
        -sign * math.pi / 2,
        rng.uniform(0.8, 3.8),
        1.65 if seed % 2 else 0.55,
        0.55,
        1.72,
    )
    if seed % 3:
        add(
            "car",
            rng.uniform(12, 31),
            rng.uniform(-0.65, 0.65),
            rng.uniform(-0.04, 0.04),
            rng.uniform(0, 6),
            4.5,
            1.92,
            1.55,
        )
    if seed % 4:
        add("van", rng.uniform(7, 29), sign * 3.8, 0, 0, 5.1, 2.0, 2.2)
    add("car", rng.uniform(14, 35), -sign * 3.9, math.pi, rng.uniform(3, 9), 4.9, 1.85, 1.6)

    def at(t):
        return tuple(
            replace(
                b,
                pose=replace(
                    b.pose,
                    x=b.pose.x + t * b.pose.speed * math.cos(b.pose.yaw),
                    y=b.pose.y + t * b.pose.speed * math.sin(b.pose.yaw),
                ),
            )
            for b in bodies
        )

    def observe(p, actors, ns):
        return lidar.capture(p, actors, ns).points[:, :3] + [0, 0, HEIGHT]

    obs = []
    for i in range(3):
        t = (i - 2) * 0.2
        ns = i * 200_000_000
        p = Pose(speed * t, 0, 0, speed)
        present = at(t)
        rgb = rig.capture(p, present, ((-40.0, 0.0), (100.0, 0.0)))["front"]
        obs.append((ns, p, observe(p, present, ns), rgb, radar.capture(p, present, ns)))
    x = features(obs, rig.calibration())
    controls = rollouts(speed)
    labels = []
    for moves in controls:
        labels.append(
            [
                returns(observe(Pose(*move[:4]), at(t), int((t + 0.4) * 1e9)))
                for move, t in zip(moves, HORIZONS, strict=True)
            ]
        )
    return x.astype(np.float16), controls, np.asarray(labels, np.uint8)


if __name__ == "__main__":
    import argparse
    import multiprocessing
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--n", type=int, default=384)
    parser.add_argument("--workers", type=int, default=3)
    a = parser.parse_args()
    with multiprocessing.get_context("spawn").Pool(a.workers) as pool:
        results = list(pool.imap(sample, range(8710, 8710 + a.n)))
    x, u, y = map(np.stack, zip(*results, strict=True))
    print(x.shape, u.shape, y.shape, np.sum(y), flush=True)
    np.savez_compressed(a.out, x=x, u=u, y=y, seeds=np.arange(8710, 8710 + a.n))
