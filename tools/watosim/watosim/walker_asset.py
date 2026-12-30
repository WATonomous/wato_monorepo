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
"""Original, joint-driven adult in a trail shell, denim and a canvas daypack.

All dimensions are metres, with +X forward, +Y left and +Z up. A negative
material value encodes a percentage of the actor's jacket colour. Other
materials are sRGB. The mesh fits both the CPU and browser actor protocols.
"""

from functools import lru_cache
from math import cos, sin, sqrt, tau

import numpy as np

SHELL, FOLD, CUFF = -104, -86, 0x303839
DENIM, SEAM = 0x40505D, 0x3D4B58
PACK, PIPING = 0x304340, 0x1D282C
SKIN, WARM, LIP = 0xC08A66, 0xAC7053, 0x884E3A
HAIR, BROW = 0x392A25, 0x342621


@lru_cache(maxsize=64)
def _circle(n, exponent=1.0):
    a = np.arange(n) * tau / n
    v = np.stack((np.cos(a), -np.sin(a)), axis=1)
    return np.sign(v) * np.abs(v) ** exponent


class _Builder:
    """Sweep closed cloth, skin or hardware profiles with fixed topology."""

    def __init__(self, rest):
        self.rest = rest
        self.points = []
        self.count = 0
        self.triangles = []

    def sweep(self, rings, material, alpha=255, *, cap=True):
        r = np.asarray(rings)
        rows, n, _ = r.shape
        self.points.append(r.reshape(-1, 3))
        if self.rest:
            mats = material if isinstance(material, list) else [material] * (rows - 1)
            assert len(mats) == rows - 1
            for j, mat in enumerate(mats):
                lo = self.count + j * n
                for i in range(n):
                    a, b = lo + i, lo + (i + 1) % n
                    self.triangles.extend(
                        ((a, a + n, b + n, mat, alpha), (a, b + n, b, mat, alpha))
                    )
            a = self.count
            b = a + n * (rows - 1)
            for i in range(1, n - 1) if cap else ():
                self.triangles.extend(
                    ((a, a + i, a + i + 1, mats[0], alpha), (b, b + i + 1, b + i, mats[-1], alpha))
                )
        self.count += rows * n

    def shape(self, rows, material, n=12, *, y=0.0, exponent=1.0):
        """Each horizontal section supplies height, fore-aft centre and two radii."""
        z, x, rx, ry = np.asarray(rows).T
        p = np.empty((len(rows), n, 3))
        p[:, :, :2] = _circle(n, exponent) * np.column_stack((rx, ry))[:, None, :]
        p[:, :, 0] += x[:, None]
        p[:, :, 1] += y
        p[:, :, 2] = z[:, None]
        self.sweep(p, material)

    def oval(self, center, radii, mat, n=8):
        x, y, z = center
        rx, ry, rz = radii
        self.shape(
            [
                (z + h * rz, x, rx * r, ry * r)
                for h, r in ((-1, 0.25), (-0.62, 0.78), (0.02, 1), (0.70, 0.70), (1, 0.25))
            ],
            mat,
            n,
            y=y,
        )

    def tube(self, path, widths, mat, n=8, ratio=1.0):
        """Parallel cross sections transported along a limb, lace or pack strap."""
        p = np.array(path, dtype=float)
        axis = np.diff(p, axis=0)
        axis /= np.linalg.norm(axis, axis=1, keepdims=True)
        t = np.vstack([axis[0], axis[:-1] + axis[1:], axis[-1]])
        t /= np.linalg.norm(t, axis=1, keepdims=True)
        ref = [0, 1, 0] if np.max(abs(t[:, 1])) < 0.96 else [0, 0, 1]
        a = np.cross(t, ref)
        a /= np.linalg.norm(a, axis=1, keepdims=True)
        b = np.cross(t, a)
        u, v = _circle(n).T
        offset = a[:, None, :] * u[:, None] + b[:, None, :] * v[:, None] * ratio
        self.sweep(p[:, None, :] + np.asarray(widths).reshape(-1, 1, 1) * offset, mat)

    def move(self, start, angle, dy, dz):
        p = np.concatenate(self.points[start:])
        c, s = cos(angle), sin(angle)
        p[:, :2] = p[:, :2] @ np.array([[c, s], [-s, c]])
        p[:, 1] += dy
        p[:, 2] += dz
        self.points[start:] = [p]

    def materials(self, vertices):
        # Smooth adjacent triangles before baking daylight, sky fill and contact shade.
        f = np.asarray(self.triangles)
        idx = f[:, :3]
        a, b, c = vertices[idx].transpose(1, 0, 2)
        normal = np.cross(b - a, c - a)

        def unit(v):
            return v / np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-10)

        smooth = np.zeros_like(vertices)
        np.add.at(smooth, idx, normal[:, None, :])
        normal = unit(0.88 * unit(smooth)[idx].mean(axis=1) + 0.12 * unit(normal))
        pos = (a + b + c) / 3
        x, y, z = pos.T
        key = np.maximum(0, normal @ [0.45, -0.46, 0.765])
        sky = np.clip(0.5 + normal[:, 2] * 0.5, 0, 1)
        light = 0.65 + 0.28 * sky + 0.31 * key
        # Fixed grain follows the garment, avoiding frame-to-frame noise.
        light *= 1 + 0.014 * np.sin(x * 534 + y * 783 + z * 392)
        light *= 1 - 0.185 * np.exp(-(((z - 1.46) / 0.043) ** 2))
        light *= 1 - 0.13 * np.exp(-(((z - 0.945) / 0.046) ** 2))
        light *= 1 - 0.10 * np.exp(-z.clip(0) / 0.075)
        # Cast shade under the cheekbone and in the eye sockets.
        face = np.exp(-(((z - 1.62) / 0.010) ** 2)) * np.exp(-(((abs(y) - 0.033) / 0.019) ** 2))
        light *= 1 - 0.16 * face
        mat = f[:, 3]
        jacket = mat < 0
        base = (mat[:, None] >> [16, 8, 0]) & 255
        bounce = sky[:, None] ** 3 * np.array([4, 6, 10])
        gain = np.where(jacket, -mat * 2.56 * light, 0)
        colour = np.where(jacket[:, None], 0, base * light[:, None]) + bounce
        return np.column_stack([idx, np.rint(gain), np.rint(colour), f[:, 4]]).astype(np.int32)


def _head(m):
    start = len(m.points)
    # Separate jaw, cheek, eye socket and brow sections give a readable profile.
    m.shape(
        [(1.434, 0.058, 0.054, 0.065), (1.49, 0.069, 0.054, 0.057), (1.562, 0.083, 0.062, 0.063)],
        [WARM, SKIN],
    )
    m.shape(
        [
            (1.522, 0.128, 0.030, 0.033),
            (1.533, 0.119, 0.049, 0.048),
            (1.548, 0.100, 0.068, 0.061),
            (1.562, 0.091, 0.075, 0.067),
            (1.579, 0.087, 0.086, 0.072),
            (1.60, 0.085, 0.090, 0.077),
            (1.619, 0.083, 0.088, 0.078),
            (1.634, 0.082, 0.090, 0.077),
            (1.653, 0.080, 0.096, 0.076),
            (1.682, 0.076, 0.097, 0.077),
            (1.706, 0.074, 0.087, 0.069),
            (1.73, 0.072, 0.062, 0.051),
        ],
        [WARM, WARM, SKIN, SKIN, SKIN, SKIN, SKIN, SKIN, SKIN, SKIN, SKIN],
        20,
        exponent=0.84,
    )
    m.shape(
        [
            (1.585, 0.177, 0.006, 0.009),
            (1.592, 0.182, 0.014, 0.015),
            (1.60, 0.185, 0.013, 0.011),
            (1.632, 0.17, 0.007, 0.007),
            (1.644, 0.169, 0.004, 0.006),
        ],
        [WARM, SKIN, SKIN, SKIN],
        8,
    )
    m.oval((0.171, 0, 1.565), (0.004, 0.022, 0.004), LIP, 8)
    m.oval((0.171, 0, 1.559), (0.004, 0.020, 0.004), 0xA0614E, 8)
    for s in (-1, 1):
        m.oval((0.069, s * 0.077, 1.6), (0.015, 0.011, 0.030), WARM, 8)
        m.oval((0.07, s * 0.087, 1.603), (0.010, 0.003, 0.017), 0x885341, 6)
        # Recessed eyes follow a short curved lid rather than a painted disc.
        m.tube(
            [(0.168, s * 0.018, 1.621), (0.166, s * 0.031, 1.622), (0.159, s * 0.046, 1.621)],
            [0.001, 0.005, 0.001],
            0xC5AA91,
            6,
        )
        m.oval((0.17, s * 0.031, 1.622), (0.003, 0.004, 0.004), BROW, 6)
        m.tube(
            [(0.173, s * 0.015, 1.636), (0.17, s * 0.034, 1.64), (0.155, s * 0.054, 1.634)],
            [0.002, 0.004, 0.001],
            BROW,
            6,
        )
        m.oval((0.189, s * 0.009, 1.591), (0.003, 0.004, 0.0017), LIP, 5)
    # Asymmetric close-cut hair. The hairline rises at the brow and dips at the nape.
    a = np.arange(24) * tau / 24
    u, v = np.cos(a), -np.sin(a)
    edge = 1.625 + 0.054 * u + 0.006 * np.sin(4 * a + 0.5)
    rings = []
    for t, rx, ry, offset in (
        (0, 0.086, 0.078, 0),
        (0.21, 0.102, 0.084, 0),
        (0.48, 0.110, 0.088, 0.004),
        (0.74, 0.102, 0.080, 0.007),
        (0.93, 0.068, 0.056, 0.013),
        (1, 0.026, 0.027, 0.021),
    ):
        h = edge + (1.761 - edge) * t
        rings.append(np.stack([0.066 + rx * u + offset, ry * v + offset * 0.25, h], axis=1))
    m.sweep(rings, [0x2C211D, HAIR, 0x3D2D24, HAIR, 0x423028])
    for s in (-1, 1):
        m.tube(
            [(0.095, s * 0.075, 1.607), (0.098, s * 0.078, 1.646), (0.11, s * 0.072, 1.68)],
            [0.005, 0.011, 0.013],
            HAIR,
            7,
        )
    # Tapered forelock, swept to the left in small irregular clumps.
    for i in range(11):
        y = -0.054 + i * 0.010
        low = 1.684 + 0.004 * sin(i * 2.66)
        m.tube(
            [
                (0.163 - 3.7 * y * y, y, low),
                (0.178 - 4.7 * y * y, y + 0.004, 1.705),
                (0.169 - 3.8 * y * y, y + 0.010, 1.722),
                (0.143 - 4.4 * y * y, y + 0.016, 1.739),
                (0.114, y + 0.018, 1.746),
            ],
            [0.001, 0.0065, 0.0085, 0.007, 0.002],
            (HAIR, 0x3F3028, 0x362720)[i % 3],
            5,
        )
    # Slight downward gaze and relaxed neck.
    pts = np.concatenate(m.points[start:])
    pitch = 0.122
    pts[:, [0, 2]] = (pts[:, [0, 2]] - [0.073, 1.61]) @ np.array(
        [[cos(pitch), -sin(pitch)], [sin(pitch), cos(pitch)]]
    ) + [0.073, 1.61]
    pts[:, 2] = 1.44 + (pts[:, 2] - 1.44) * (1.76 - 1.44) / (pts[:, 2].max() - 1.44)
    m.points[start:] = [pts]


def _pack(m):
    m.shape(
        [
            (1.012, -0.167, 0.044, 0.114),
            (1.029, -0.172, 0.071, 0.147),
            (1.077, -0.169, 0.080, 0.155),
            (1.255, -0.143, 0.083, 0.150),
            (1.359, -0.117, 0.087, 0.145),
            (1.399, -0.114, 0.071, 0.132),
            (1.425, -0.111, 0.052, 0.102),
            (1.435, -0.109, 0.037, 0.068),
        ],
        [PIPING, PIPING, PACK, PACK, PACK, PACK, 0x40554E],
        16,
        exponent=0.63,
    )
    m.shape(
        [
            (1.055, -0.237, 0.022, 0.107),
            (1.071, -0.238, 0.033, 0.119),
            (1.168, -0.223, 0.032, 0.123),
            (1.191, -0.22, 0.029, 0.117),
            (1.201, -0.212, 0.019, 0.113),
        ],
        [PIPING, 0x3B514B, PIPING, PACK],
        12,
        exponent=0.53,
    )
    # Grab loop, outer zip, pulls and a woven patch.
    m.tube(
        [(-0.11, -0.05, 1.4), (-0.115, -0.037, 1.46), (-0.115, 0.037, 1.46), (-0.11, 0.05, 1.4)],
        0.009,
        PIPING,
        6,
    )
    m.tube([(-0.255, -0.10, 1.174), (-0.254, 0, 1.177), (-0.255, 0.10, 1.174)], 0.003, 0x929B8B, 5)
    m.tube([(-0.257, 0.082, 1.178), (-0.265, 0.076, 1.144)], 0.004, 0xA57E52, 6)
    m.shape(
        [(1.279, -0.226, 0.003, 0.028), (1.31, -0.220, 0.003, 0.028)], 0xAF7852, 8, exponent=0.4
    )
    m.tube([(-0.229, -0.018, 1.292), (-0.229, 0.018, 1.292)], 0.002, 0x684431, 5)
    for s in (-1, 1):
        m.tube(
            [
                (-0.161, s * 0.143, 1.051),
                (-0.118, s * 0.153, 1.356),
                (-0.097, s * 0.124, 1.415),
                (-0.12, s * 0.099, 1.424),
            ],
            0.004,
            0x172925,
            6,
        )
        # Padded straps follow the jacket over the shoulder and down around the ribs.
        path = [
            (-0.114, 0.11, 1.368),
            (-0.063, 0.111, 1.459),
            (0.018, 0.121, 1.467),
            (0.094, 0.117, 1.442),
            (0.134, 0.113, 1.411),
            (0.154, 0.114, 1.371),
            (0.158, 0.117, 1.319),
            (0.137, 0.127, 1.249),
            (0.095, 0.155, 1.187),
            (-0.012, 0.164, 1.141),
            (-0.137, 0.144, 1.074),
        ]
        m.tube([(x, s * y, z) for x, y, z in path], [0.009] * 7 + [0.007] * 4, PIPING, 8, ratio=2.6)
        m.tube(
            [(0.161, 0.114 * s, 1.37), (0.165, 0.117 * s, 1.32), (0.144, 0.127 * s, 1.252)],
            0.004,
            PACK,
            6,
            ratio=4.2,
        )
        m.tube(
            [(0.146, 0.127 * s, 1.263), (0.138, 0.132 * s, 1.241)], 0.009, 0x72817D, 6, ratio=2.2
        )
        m.tube(
            [(-0.195, 0.145 * s, 1.054), (-0.16, 0.161 * s, 1.192)],
            [0.023, 0.027],
            0x283B39,
            7,
            ratio=0.42,
        )


def _jacket(m):
    # Tapered technical shell, bloused above a ribbed hem, with a standing collar.
    rows = [
        (0.948, -0.005, 0.130, 0.162),
        (0.968, -0.005, 0.133, 0.165),
        (0.981, -0.008, 0.143, 0.180),
        (1.024, -0.001, 0.151, 0.176),
        (1.064, 0.001, 0.138, 0.172),
        (1.081, 0.005, 0.141, 0.177),
        (1.108, 0.005, 0.136, 0.168),
        (1.151, 0.008, 0.135, 0.161),
        (1.208, 0.017, 0.137, 0.170),
        (1.284, 0.029, 0.146, 0.183),
        (1.329, 0.034, 0.141, 0.192),
        (1.375, 0.038, 0.130, 0.202),
        (1.401, 0.039, 0.116, 0.205),
        (1.431, 0.042, 0.101, 0.181),
        (1.454, 0.044, 0.087, 0.129),
        (1.467, 0.051, 0.075, 0.088),
    ]
    # Shallow gathering folds cut obliquely across the waist.
    c = _circle(20)
    rings = []
    for j, (z, x, rx, ry) in enumerate(rows):
        folds = np.sin(c[:, 0] * 8 + c[:, 1] * 3 + j * 0.53)
        gather = 0.007 if 2 <= j <= 7 else 0.002
        rings.append(
            np.column_stack(
                (
                    x + c[:, 0] * (rx + gather * folds),
                    c[:, 1] * (ry + gather * folds),
                    z + gather * folds,
                )
            )
        )
    m.sweep(
        rings,
        [
            CUFF,
            FOLD,
            FOLD,
            SHELL,
            FOLD,
            SHELL,
            SHELL,
            SHELL,
            SHELL,
            SHELL,
            SHELL,
            SHELL,
            -96,
            -95,
            -84,
        ],
    )
    m.shape(
        [
            (1.431, 0.041, 0.104, 0.10),
            (1.465, 0.05, 0.098, 0.106),
            (1.485, 0.058, 0.088, 0.093),
            (1.49, 0.058, 0.086, 0.091),
        ],
        [FOLD, SHELL, CUFF],
        14,
    )
    # Folded hood behind the collar, centre zip and angled pocket openings.
    m.oval((-0.064, 0, 1.436), (0.10, 0.135, 0.059), FOLD, 12)
    m.oval((-0.062, 0, 1.461), (0.095, 0.131, 0.041), SHELL, 12)
    m.tube(
        [(x + rx + 0.006, 0, z) for z, x, rx, ry in rows[:-1]] + [(0.153, 0, 1.487)],
        0.0038,
        CUFF,
        5,
        ratio=1.75,
    )
    m.tube([(0.156, 0, 1.48), (0.167, -0.004, 1.438)], 0.004, 0x828982, 6)
    for s in (-1, 1):
        pocket = [(0.123, s * 0.115, 1.043), (0.131, s * 0.104, 1.104), (0.141, s * 0.080, 1.17)]
        m.tube(pocket, 0.004, CUFF, 5)
        m.tube([(0.141, 0.08 * s, 1.17), (0.139, 0.086 * s, 1.149)], 0.004, 0xA5AA9A, 5)
    m.tube([(0.169, -0.088, 1.345), (0.177, -0.061, 1.345)], 0.003, 0xE5DDC8, 6)


def _hand(m, wrist, side, slope):
    # Fingers curl gently toward the palm; the thumb lies across their leading edge.
    start = len(m.points)
    m.shape(
        [
            (-0.087, 0, 0.029, 0.013),
            (-0.066, 0.002, 0.039, 0.018),
            (-0.032, 0.003, 0.036, 0.021),
            (-0.002, 0, 0.027, 0.022),
            (0.02, 0, 0.027, 0.023),
        ],
        SKIN,
        9,
    )
    for i in range(4):
        x = 0.027 - 0.017 * i
        tip = (-0.144, -0.151, -0.143, -0.128)[i]
        m.tube(
            [
                (x, 0, -0.066),
                (x - 0.005, side * 0.002, -0.099),
                (x - 0.003, -side * 0.012, tip + 0.013),
                (x, -side * 0.027, tip + 0.002),
            ],
            [0.0095, 0.009, 0.008, 0.005],
            [SKIN, SKIN, WARM],
            5,
        )
    m.tube(
        [
            (0.024, -side * 0.006, -0.026),
            (0.039, -side * 0.016, -0.053),
            (0.044, -side * 0.025, -0.084),
        ],
        [0.014, 0.013, 0.01],
        SKIN,
        6,
    )
    points = np.concatenate(m.points[start:])
    c, s = cos(slope), sin(slope)
    points[:, [0, 2]] = points[:, [0, 2]] @ np.array([[c, s], [-s, c]])
    m.points[start:] = [points + wrist]


def _arm(m, side, swing):
    shoulder = np.array([0.028, side * 0.188, 1.385])
    arm = -0.145 - 0.365 * swing
    elbow = shoulder + [0.309 * sin(arm), side * 0.026, -0.309 * cos(arm)]
    angle = arm + 0.422 - 0.115 * swing
    wrist = elbow + [0.269 * sin(angle), -side * 0.014, -0.269 * cos(angle)]
    sleeve = [
        (-0.170, 0.020),
        (-0.139, 0.047),
        (-0.056, 0.071),
        (0.073, 0.079),
        (0.24, 0.077),
        (0.56, 0.069),
        (0.72, 0.066),
        (0.79, 0.069),
        (0.86, 0.062),
        (0.97, 0.065),
    ]
    lower = [
        (0.046, 0.066),
        (0.128, 0.061),
        (0.18, 0.066),
        (0.31, 0.063),
        (0.46, 0.057),
        (0.68, 0.053),
        (0.74, 0.056),
        (0.82, 0.051),
        (0.86, 0.054),
        (0.90, 0.049),
        (0.92, 0.041),
        (1.014, 0.036),
    ]
    path = [
        shoulder + (elbow - shoulder) * t + [0, -side * max(0, 0.047 - t) * 0.11, 0]
        for t, r in sleeve
    ]
    path.extend(elbow + (wrist - elbow) * t for t, r in lower)
    m.tube(
        path,
        [r for t, r in sleeve + lower],
        [
            FOLD,
            FOLD,
            -96,
            SHELL,
            SHELL,
            SHELL,
            FOLD,
            SHELL,
            FOLD,
            FOLD,
            FOLD,
            SHELL,
            FOLD,
            SHELL,
            SHELL,
            SHELL,
            FOLD,
            SHELL,
            FOLD,
            FOLD,
            CUFF,
        ],
        11,
        0.95,
    )
    _hand(m, wrist, side, angle * 0.77)


def _shoe(m, ankle, lift, side):
    start = len(m.points)
    # Broad forefoot and narrower heel. Separate outsole, foam midsole and upper.
    outline = np.array(
        [
            (0.193, 0),
            (0.19, -0.031),
            (0.167, -0.047),
            (0.106, -0.053),
            (0.058, -0.048),
            (0.01, -0.041),
            (-0.036, -0.042),
            (-0.065, -0.033),
            (-0.075, -0.012),
            (-0.075, 0.017),
            (-0.058, 0.038),
            (-0.02, 0.042),
            (0.038, 0.039),
            (0.094, 0.052),
            (0.15, 0.049),
            (0.182, 0.034),
        ]
    )
    rings = []
    for z, scale, x in (
        (0, 0.955, 0),
        (0.009, 1, 0),
        (0.022, 1, 0),
        (0.031, 0.99, 0),
        (0.053, 0.96, 0),
        (0.071, 0.89, 0),
        (0.094, 0.58, -0.02),
        (0.113, 0.44, -0.02),
    ):
        a, b = outline.T
        toe = np.maximum(0, a - 0.130)
        h = z + toe * 0.17
        if z > 0.032:
            h = h - np.maximum(0, a - 0.04) * (0.10 if z < 0.08 else 0.19)
        rings.append(np.stack([x + a * scale, b * (scale**0.28), h], axis=1))
    m.sweep(rings, [0x1D2326, 0xDCDACC, 0xE8E4D8, 0x34383B, 0x262F33, 0x313D45, 0x252A2F])
    for i in range(4):
        x = 0.054 + i * 0.018
        z = 0.099 - i * 0.009
        m.tube(
            [(x, -0.028, z - 0.008), (x + 0.004, 0, z), (x, 0.028, z - 0.008)], 0.0026, 0x9A9F98, 5
        )
    m.tube(
        [(-0.031, 0.042 * side, 0.049), (0.033, 0.045 * side, 0.041), (0.08, 0.05 * side, 0.057)],
        0.004,
        0x81908F,
        6,
    )
    p = np.concatenate(m.points[start:])
    # Toe-down swing, level during stance. Road-contact vertices stay at z=0.
    p[:, 2] += 0.009 * lift - 0.355 * p[:, 0] * lift
    p[:, 2] -= 0.083
    m.points[start:] = [p + ankle]


def _leg(m, side, p, bob, sway):
    moving = p is not None
    angle = p or 0
    phase = (angle / tau - side * 0.25) % 1
    swing = side * sin(angle)
    lift = max(0, side * cos(angle)) ** 2 if moving else 0
    # 1.36 m per gait cycle. A planted shoe exactly cancels forward translation.
    step = 0.34 * (1 - 4 * phase if phase <= 0.5 else swing) if moving else 0
    hip = np.array([-0.016 + 0.013 * swing, side * 0.085 + sway, 0.907 + bob])
    ankle = np.array([-0.029 + step, side * 0.078, 0.083 + 0.097 * lift])
    axis = ankle - hip
    bend = sqrt(max(0.0001, 0.417**2 - axis @ axis * 0.25))
    knee = (hip + ankle) * 0.5 + np.array([-axis[2], 0, axis[0]]) * bend / np.linalg.norm(axis)
    upper = [
        (-0.063, 0.074),
        (0.03, 0.088),
        (0.195, 0.093),
        (0.36, 0.087),
        (0.53, 0.079),
        (0.72, 0.072),
        (0.84, 0.069),
        (0.89, 0.071),
        (0.93, 0.066),
        (0.979, 0.065),
    ]
    lower = [
        (0.035, 0.067),
        (0.083, 0.061),
        (0.14, 0.064),
        (0.29, 0.071),
        (0.43, 0.068),
        (0.58, 0.061),
        (0.717, 0.054),
        (0.792, 0.053),
        (0.824, 0.055),
        (0.87, 0.051),
        (0.906, 0.054),
        (0.922, 0.051),
        (0.965, 0.053),
    ]
    path = [hip + t * (knee - hip) for t, r in upper] + [
        knee + t * (ankle - knee) for t, r in lower
    ]
    m.tube(
        path,
        [r for t, r in upper + lower],
        [
            DENIM,
            DENIM,
            DENIM,
            DENIM,
            DENIM,
            DENIM,
            DENIM,
            SEAM,
            DENIM,
            DENIM,
            SEAM,
            DENIM,
            DENIM,
            DENIM,
            DENIM,
            DENIM,
            DENIM,
            SEAM,
            DENIM,
            SEAM,
            DENIM,
            SEAM,
        ],
        12,
        0.94,
    )
    _shoe(m, ankle, lift, side)


def _build(phase, commuter=False):
    rest = phase is None
    m = _Builder(rest)
    p = phase or 0
    bob = -0.052 * sin(p) ** 2
    sway = -0.024 * cos(p) if not rest else 0
    # The body counter-rotates about the planted leg. The gaze remains forward.
    _head(m)
    if commuter:
        # Folded knit cap and ponytail. The satchel follows the shoulders.
        m.shape(
            [
                (1.659, 0.054, 0.13, 0.105),
                (1.69, 0.05, 0.148, 0.117),
                (1.721, 0.045, 0.144, 0.110),
                (1.787, 0.029, 0.115, 0.09),
                (1.81, 0.006, 0.05, 0.052),
            ],
            [0x2B343B, 0x2B343B, 0x44505D, 0x44505D],
            16,
        )
        m.tube(
            [
                (-0.067, 0.015, 1.67),
                (-0.119, 0.023, 1.60),
                (-0.143 + 0.011 * sin(p), 0.021, 1.49),
                (-0.119, 0.022, 1.438),
            ],
            [0.022, 0.034, 0.029, 0.011],
            0x332520,
            9,
        )
        a = np.concatenate(m.points)
        a[:, 2] = 1.45 + (a[:, 2] - 1.45) * 0.31 / 0.36
        m.points[:] = [a]
    m.move(0, 0.045 * sin(p) + 0.071, sway, bob)
    torso = len(m.points)
    _jacket(m)
    if commuter:
        m.tube(
            [
                (0.017, -0.125, 1.43),
                (0.123, -0.108, 1.33),
                (0.157, 0.02, 1.205),
                (0.134, 0.113, 1.15),
                (-0.02, 0.159, 1.05),
                (-0.134, 0.102, 1.155),
                (-0.119, -0.105, 1.36),
                (0.017, -0.125, 1.43),
            ],
            0.017,
            0x553E31,
            8,
        )
        m.shape(
            [
                (0.809, -0.107, 0.113, 0.035),
                (0.841, -0.112, 0.15, 0.045),
                (0.987, -0.108, 0.158, 0.049),
                (1.045, -0.105, 0.147, 0.045),
                (1.070, -0.102, 0.125, 0.033),
            ],
            [0x6A513B, 0x956442, 0xA07850, 0x483729],
            12,
            y=0.162,
            exponent=0.48,
        )
    else:
        _pack(m)
    for side in (-1, 1):
        _arm(m, side, side * sin(p))
    m.move(torso, 0.115 * sin(p), sway, bob)
    pelvis = len(m.points)
    m.shape(
        [
            (0.826, -0.012, 0.094, 0.143),
            (0.90, -0.021, 0.119, 0.162),
            (0.972, -0.015, 0.120, 0.156),
        ],
        DENIM,
        14,
    )
    m.move(pelvis, -0.1 * sin(p), sway, bob)
    for side in (-1, 1):
        _leg(m, side, phase, bob, sway)
    # Feathered ambient shadow and two darker contact patches.
    for x, y, rx, ry in ((-0.12, 0.10, 0.672, 0.314), (-0.002, 0, 0.373, 0.21)):
        for i in range(5):
            a, b = _circle(14).T * (1 - i * 0.11)
            z = np.full_like(a, -0.011 + i * 0.001 + (0.005 if x > -0.01 else 0))
            ring = np.stack([x + rx * a, y + ry * b, z], axis=1)
            m.sweep([ring, ring + [0, 0, 0.0002]], 0x11191F, 7 + 15 * i + (63 if x > -0.01 else 0))
    vertices = np.round(np.concatenate(m.points), 5)
    return vertices, m.materials(vertices) if rest else None


@lru_cache(maxsize=2)
def walker_model(commuter=False):
    """Return rest and 16 stride frames, shaded indexed triangles and reference dimensions."""
    rest, faces = _build(None, commuter)
    frames = np.stack([rest] + [_build(i * tau / 16, commuter)[0] for i in range(16)])
    if commuter:
        frames[:, :, 2] *= 1.68 / 1.76
    return frames, faces, np.array([0.50, 0.57, 1.68 if commuter else 1.76])
