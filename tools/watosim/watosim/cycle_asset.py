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
"""A clothed adult riding a commuter bicycle. Shared pedal cycle for both cameras."""

from functools import lru_cache
from math import cos, sin, sqrt, tau

import numpy as np

from .fleet import FLEET
from .walker_asset import DENIM, _Builder, _circle, _hand, _head, _jacket, _shoe

RADIUS = FLEET["cyclist"]["radius"]
AXLE = FLEET["cyclist"]["wheelbase"] / 2
GRAPHITE = 0x232B30
SILVER = 0xB2BEC0
FRAME = 0xC75426


def wheel(m, x):
    # Cross-section in a vertical plane, with tread, reflective flanks and rim.
    angles = np.arange(40) * tau / 40

    def band(profile, material):
        rows = [
            np.column_stack(
                (x + r * np.cos(angles), np.full_like(angles, y), RADIUS + r * np.sin(angles))
            )
            for r, y in profile
        ]
        m.sweep(rows, material, cap=False)

    band(
        [
            (0.310, -0.016),
            (0.324, -0.019),
            (0.341, -0.008),
            (0.341, 0.008),
            (0.324, 0.019),
            (0.310, 0.016),
        ],
        [0x414549, 0x252628, 0x202226, 0x252628, 0x414549],
    )
    band(
        [(0.31, -0.013), (0.295, -0.013), (0.295, 0.013), (0.31, 0.013)], [SILVER, GRAPHITE, SILVER]
    )
    m.tube([[x, -0.054, RADIUS], [x, 0.054, RADIUS]], 0.026, GRAPHITE, 10)
    for i in range(20):
        a = tau * i / 20
        m.tube(
            [[x, 0.029 * (-1) ** i, RADIUS], [x + 0.296 * cos(a), 0.0, RADIUS + 0.296 * sin(a)]],
            0.0021,
            0x828C8F,
            4,
        )
    for sign in (-1, 1):
        m.oval([x + sign * 0.23, 0, RADIUS], [0.042, 0.01, 0.015], 0xFAB146)


def build(phase):
    rest = phase is None
    m = _Builder(rest)
    p = phase or 0.0
    wheel(m, AXLE)
    split = m.count
    wheel(m, -AXLE)
    end = m.count
    # Axles and frame, commuter saddle, swept fork, cables, and grips.
    crank = np.array([-0.023, 0.0, 0.313])
    seat = np.array([-0.208, 0.0, 0.845])
    stem = np.array([0.363, 0.0, 0.827])
    neck = np.array([0.4, 0.0, 0.707])
    m.tube([seat, crank, neck], [0.021, 0.025, 0.032], FRAME)
    m.tube([seat, stem], 0.024, FRAME)
    m.tube([neck, stem, [0.34, 0, 1.031]], [0.033, 0.028, 0.018], [FRAME, GRAPHITE])
    m.tube([seat, [-0.225, 0, 0.934]], 0.016, SILVER)
    m.oval([-0.194, 0, 0.933], [0.14, 0.084, 0.034], GRAPHITE)
    m.tube([[0.34, 0, 1.023], [0.449, 0, 1.043]], 0.017, GRAPHITE)
    m.tube([[0.449, -0.31, 1.04], [0.449, 0.31, 1.04]], 0.014, GRAPHITE)
    m.oval([0.468, 0, 1.026], [0.027, 0.031, 0.022], 0xEFF6F4)
    m.oval([-0.258, 0, 0.89], [0.017, 0.028, 0.021], 0xCB2D1F)
    for s in [-1, 1]:
        rear = [-AXLE, s * 0.056, RADIUS]
        m.tube([crank, rear, seat], [0.014, 0.0095, 0.0125], FRAME)
        m.tube(
            [neck, [0.494, s * 0.047, 0.483], [AXLE, s * 0.056, RADIUS]],
            [0.019, 0.015, 0.011],
            GRAPHITE,
        )
        m.tube([[0.449, s * 0.184, 1.04], [0.449, s * 0.313, 1.04]], 0.018, 0x35383B)
        m.tube(
            [[0.447, s * 0.195, 1.04], [0.545, s * 0.068, 0.901], [0.416, s * 0.023, 0.779]],
            0.003,
            GRAPHITE,
            5,
        )
    for s in [-1, 1]:
        m.tube(
            [[crank[0], -0.078, 0.313 + s * 0.085], [-AXLE, -0.078, RADIUS + s * 0.04]],
            0.004,
            GRAPHITE,
            6,
        )
    m.tube([[crank[0], -0.084, 0.313], [crank[0], -0.073, 0.313]], 0.088, GRAPHITE, 16)
    m.tube([[-AXLE, -0.083, RADIUS], [-AXLE, -0.064, RADIUS]], 0.044, SILVER, 14)
    # Inclined torso and upright gaze, helmet, rear vents and reflective stripe.
    hip = np.array([-0.192, 0.009 * sin(p), 1.010])
    m.oval(hip, [0.136, 0.155, 0.104], DENIM, 14)
    start = len(m.points)
    _jacket(m)
    torso = np.concatenate(m.points[start:]) - [0, 0, 0.911]
    a = 0.59
    torso[:, [0, 2]] = torso[:, [0, 2]] @ np.array([[cos(a), -sin(a)], [sin(a), cos(a)]])
    m.points[start:] = [torso + hip]
    start = len(m.points)
    _head(m)
    m.oval([0.056, 0, 1.732], [0.148, 0.118, 0.073], 0xE8EDF2, 16)
    m.oval([0.179, 0, 1.712], [0.074, 0.096, 0.011], GRAPHITE, 11)
    for y in [-0.066, -0.023, 0.023, 0.066]:
        m.oval([0.045, y, 1.799 - 0.4 * abs(y)], [0.079, 0.009, 0.006], GRAPHITE)
    for s in [-1, 1]:
        m.tube(
            [[-0.014, 0.082 * s, 1.733], [0.019, 0.096 * s, 1.561], [0.081, 0.064 * s, 1.511]],
            0.006,
            GRAPHITE,
            5,
        )
    m.points[start:] = [np.concatenate(m.points[start:]) + [0.184, hip[1], -0.041]]
    for s in [-1, 1]:
        shoulder = np.array([0.074, s * 0.184 + hip[1], 1.384])
        elbow = np.array([0.175, s * 0.252, 1.145])
        wrist = np.array([0.386, s * 0.247, 1.094])
        m.tube(
            [shoulder + [-0.03, 0, 0.022], shoulder, elbow, (elbow + wrist) / 2, wrist],
            [0.042, 0.076, 0.057, 0.051, 0.032],
            [-105, -94, -104, GRAPHITE],
            11,
        )
        _hand(m, wrist, s, 0.93)
        # Opposing cranks and a two-link leg solve. Shoes stay on their own pedals.
        pedal = crank + [s * 0.164 * cos(p), s * 0.128, -s * 0.164 * sin(p)]
        m.tube([crank + [0, s * 0.088, 0], pedal + [0, -s * 0.04, 0]], 0.012, SILVER)
        m.tube([pedal + [0, -s * 0.052, 0], pedal + [0, s * 0.052, 0]], 0.017, GRAPHITE, 8)
        ankle = pedal + [-0.095, 0, 0.086]
        upper = hip + [0, s * 0.098, 0]
        axis = ankle - upper
        bend = sqrt(max(0.0001, 0.423**2 - axis @ axis * 0.25))
        knee = (upper + ankle) * 0.5 + np.array([-axis[2], 0, axis[0]]) * bend / np.linalg.norm(
            axis
        )
        m.tube(
            [upper, (upper + knee) / 2, knee, (ankle + knee) / 2, ankle],
            [0.091, 0.082, 0.061, 0.053, 0.039],
            DENIM,
            12,
        )
        _shoe(m, ankle, 0, s)
    for x, rx, ry, shade in (
        (0.025, 0.92, 0.17, 39),
        (-AXLE, 0.144, 0.049, 120),
        (AXLE, 0.144, 0.049, 120),
    ):
        a, b = _circle(16).T
        ring = np.column_stack((x + rx * a, ry * b, np.full_like(a, 0.001)))
        m.sweep([ring, ring + [0, 0, 0.0004]], 0x101B25, shade)
    xyz = np.round(np.concatenate(m.points), 5)
    return xyz, m.materials(xyz) if rest else None, (split, end)


@lru_cache(maxsize=1)
def cycle_model():
    xyz, faces, indices = build(None)
    frames = np.stack([xyz] + [build(tau * k / 16)[0] for k in range(16)])
    return frames, faces, np.array(FLEET["cyclist"]["size"]), indices


def roll_wheels(vertices, phase, steer=0.0):
    split, end = cycle_model()[3]
    points = vertices.copy()
    for x, part, angle in [(AXLE, slice(None, split), steer), (-AXLE, slice(split, end), 0.0)]:
        pivot = np.array([x, 0.0, RADIUS])
        q = points[part] - pivot
        a, b = cos(phase), sin(phase)
        q[:, [0, 2]] = q[:, [0, 2]] @ np.array([[a, -b], [b, a]])
        q[:, [0, 1]] = q[:, [0, 1]] @ np.array(
            [[cos(angle), sin(angle)], [-sin(angle), cos(angle)]]
        )
        points[part] = q + pivot
    return points
