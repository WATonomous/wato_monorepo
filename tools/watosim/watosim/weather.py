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
"""Deterministic visual stress tests for Ring Road RGB frames.

Depth is expected optical Z in metres. This model does not estimate or
calibrate real precipitation rates, aerosol densities or camera response.
"""

from __future__ import annotations

import math

import numpy as np

from .conditions import weather


def _streaks(rgb, rain, tick, twilight):
    """Thin antialiased streaks, seeded by drop index and translated by simulation time."""
    h, w = rgb.shape[:2]
    count = round(w * h * rain / 780)
    if not count:
        return
    ids = np.arange(count, dtype=np.uint32)

    def random(seed):
        v = ids + np.uint32(seed)
        v = (v ^ (v >> 16)) * np.uint32(0x7FEB352D)
        v = (v ^ (v >> 15)) * np.uint32(0x846CA68B)
        return (v ^ (v >> 16)) * (1.0 / 2**32)

    seconds = float(tick) / 60.0
    layer = ids % 3
    length = (0.008 + 0.006 * layer) * h * (0.66 + 0.68 * random(2807))
    speed = h * (0.65 + 0.585 * layer + 0.28 * random(983))
    drift = (0.08 + 0.045 * random(1137)) * speed
    x = (random(11077) * w + seconds * drift) % w
    y = (random(3217) * (h + length) + seconds * speed) % (h + length) - length
    alpha = (0.063 + 0.038 * layer) * (0.6 + 0.4 * rain)
    buf = np.zeros((h, w), np.float32)
    for k in range(int(length.max()) + 1):
        rows = np.floor(y).astype(int) + k
        cols = x + k * drift / speed
        keep = (rows >= 0) & (rows < h) & (k <= length)
        left = np.floor(cols[keep]).astype(int)
        frac = cols[keep] - left
        strength = alpha[keep]
        np.maximum.at(buf, (rows[keep], left % w), strength * (1.0 - frac))
        np.maximum.at(buf, (rows[keep], (left + 1) % w), strength * frac)
    tint = np.array([0.82, 0.89, 0.96], np.float32) * (1.0 - 0.48 * twilight)
    rgb += (tint - rgb) * buf[:, :, None]


# Lens centres as fractions of the mesh's length, width and height. The RGB
# compositor receives depth, but no material IDs for individual car pixels.
_LENSES = {
    "sedan": ((0.452, 0.313, 0.35), (-0.47, 0.31, 0.45)),
    "suv": ((0.46, 0.33, 0.49), (-0.46, 0.36, 0.30)),
    "van": ((0.475, 0.293, 0.398), (-0.48, 0.32, 0.40)),
    "truck": ((0.49, 0.333, 0.177), (-0.49, 0.26, 0.24)),
    "bus": ((0.49, 0.31, 0.225), (-0.488, 0.41, 0.33)),
}


def _lamp_discs(im, depth, state, cam, K, twilight):
    """Add light only at the visible depth of a lamp, before atmospheric extinction."""
    h, w = depth.shape

    def draw(actor, x, y, z, radius, tint):
        c, s = math.cos(actor["yaw"]), math.sin(actor["yaw"])
        world = np.array([actor["x"] + c * x - s * y, actor["y"] + s * x + c * y, actor["z"] + z])
        delta = world - cam[:3, 3]
        if (delta[0] * c + delta[1] * s) * x >= 0:
            return
        u, v, distance = K @ (cam[:3, :3].T @ delta)
        if distance < 0.5 or distance >= 80:
            return
        u, v = u / distance, v / distance
        rx, ry = K[0, 0] * radius / distance, K[1, 1] * radius / distance
        x0, x1 = max(0, math.floor(u - rx)), min(w, math.ceil(u + rx))
        y0, y1 = max(0, math.floor(v - ry)), min(h, math.ceil(v + ry))
        if x0 >= x1 or y0 >= y1:
            return
        yy, xx = np.ogrid[y0:y1, x0:x1]
        r2 = ((xx + 0.5 - u) / rx) ** 2 + ((yy + 0.5 - v) / ry) ** 2
        visible = abs(depth[y0:y1, x0:x1] - distance) < 0.32
        mask = twilight * visible * np.clip(2 - 2 * r2, 0, 1)
        im[y0:y1, x0:x1] += mask[:, :, None] * tint

    signal = state.get("signal")
    if signal:
        height, tint = {
            "red": (3.68, (1.9, 0.14, 0.07)),
            "yellow": (3.23, (1.9, 1.16, 0.03)),
            "green": (2.78, (0.03, 1.9, 0.78)),
        }[signal["phase"]]
        draw(signal, 0.35, 0, height, 0.145, tint)
    for a in state.get("actors") or ():
        if a.get("model") not in _LENSES:
            continue
        for x, y, z in _LENSES[a["model"]]:
            tint = (1.4, 0.13, 0.045) if a.get("brake") else (0.51, 0.025, 0.008)
            if x > 0:
                tint = (1.48, 1.39, 1.20)
            for side in (-1, 1):
                draw(a, x * a["length"], side * y * a["width"], z * a["height"], 0.11, tint)


def _road_light(im, depth, state, cam, K, ambient, rain, twilight):
    """Project lamp pools onto visible road pixels. Match roadLight in view.js.

    The CPU frame has optical depth but no terrain atlas. Reject points away
    from a local plane through the ego contact patch, including occluders.
    """
    h, w = depth.shape
    u = (np.arange(w, dtype=np.float32)[None, :] + 0.5 - K[0, 2]) / K[0, 0]
    v = (np.arange(h, dtype=np.float32)[:, None] + 0.5 - K[1, 2]) / K[1, 1]
    height = cam[2, 3] - state["z"] + depth * (cam[2, 2] + u * cam[2, 0] + v * cam[2, 1])
    rows, cols = np.nonzero((abs(height) < 0.4) & (depth < 36))
    if not len(rows):
        return
    z = depth[rows, cols]
    x, y = (
        cam[i, 3] + z * (cam[i, 2] + cam[i, 0] * u[0, cols] + cam[i, 1] * v[rows, 0])
        for i in range(2)
    )

    def distance(a):
        return math.hypot(a["x"] - state["x"], a["y"] - state["y"])

    cars = [a for a in state.get("actors") or () if a["kind"] == "car" and distance(a) < 55]
    cars.sort(key=distance)
    head, tail = np.zeros((2, len(rows)), np.float32)
    for car in [state, *cars[:3]]:
        c, s = math.cos(car["yaw"]), math.sin(car["yaw"])
        half = 2.06 if car is state else car["length"] / 2
        brake = car.get("brake", False)
        if car is state:
            brake = car.get("accel", 0) < -0.4 or (
                car.get("speed", 0) < 0.12 and car.get("target") == 0
            )
        dx, dy = x - car["x"], y - car["y"]
        along, across = c * dx + s * dy, abs(c * dy - s * dx) - 0.68
        front, rear = np.maximum(0, along - half), np.maximum(0, -along - half)
        beam = across / (0.42 + 0.19 * front)
        streak = rear / (0.88 + 2.3 * rain)
        head += np.minimum(1, front * 0.4) * np.exp(-(beam**2) - 0.006 * front**2)
        tail += np.minimum(1, rear * 3) * np.exp(-7 * across**2 - streak**2) * (1 + int(brake))
    weight = np.clip((36 - z) * 0.077, 0, 1) * np.clip((0.4 - abs(height[rows, cols])) * 5, 0, 1)
    light = head[:, None] * np.array([0.27, 0.24, 0.19], np.float32)
    light += tail[:, None] * np.array([0.255, 0.017, 0.006], np.float32)
    light *= (twilight**2 * weight * (1 + 0.22 * rain))[:, None]
    im[rows, cols] += light * (0.45 + im[rows, cols] / ambient)


def image_effects(rgb, depth, environment, tick, *, horizon=0.5, ground_scale=None, camera=None):
    """Render a new uint8 RGB image, or return the original for clear weather.

    Set horizon to the downward screen coordinate of the optical horizon divided
    by frame height. For a level front camera the default is 0.5. Wet surfaces
    are approximated from range, colour and position below this line.
    """
    env = weather(environment)
    rain, visibility, ev = (env[k] for k in ("rain", "visibility", "exposure"))
    twilight = env.get("twilight", 0)
    if not rain and visibility == 2000 and not ev and not twilight:
        return rgb
    pixels = np.asarray(rgb)
    z = np.asarray(depth, dtype=np.float32)
    if (
        pixels.dtype != np.uint8
        or pixels.ndim != 3
        or pixels.shape[-1] != 3
        or z.shape != pixels.shape[:2]
    ):
        raise ValueError("Expected uint8 RGB and an equally sized 2D depth image")
    z = np.where(np.isfinite(z) & (z > 0), np.minimum(z, 180.0), 180.0)
    im = pixels.astype(np.float32) / 255.0
    if rain:
        h, w = z.shape
        # Mask low-saturation, near pavement below the horizon. Screen-space
        # reflections cannot reveal features outside the camera frustum.
        row = (np.arange(h, dtype=np.float32)[:, None] + 0.5) / h
        col = (np.arange(w, dtype=np.float32)[None, :] + 0.5) / w
        delta = row - float(horizon)
        neutral = np.clip((0.27 - np.ptp(im, axis=2)) * 6, 0.0, 1.0)
        surface = np.clip((delta - 0.025) * 9.0, 0.0, 1.0) * np.clip((32.0 - z) * 0.1, 0.0, 1.0)
        surface *= np.clip((delta * 1.25 + 0.09 - abs(col - 0.5)) * 14.0, 0.0, 1.0)
        if ground_scale is not None and ground_scale > 0:
            # Planar depth consistency rejects vertical vehicle and building surfaces.
            surface *= np.clip((0.35 - abs(z * delta / ground_scale - 1.0)) * 5.0, 0.0, 1.0)
        wet = (rain * surface * neutral)[:, :, None]
        # Distort reflected features using the same simulated time as the rain.
        seconds = tick / 60.0
        ripple = 0.003 * np.sin(17 * z + 31 * (col - 0.5) * z + 5 * seconds)
        ripple += 0.002 * np.sin(39 * z - 7 * (col - 0.5) * z - 9 * seconds)
        mirror = np.clip(np.floor((horizon - delta * 0.86 - ripple) * h).astype(int), 0, h - 1)
        shine = im[mirror, np.arange(w)]
        gloss = np.clip(0.30 - 0.49 * delta, 0.045, 0.245)[:, :, None]
        im += wet * (shine * gloss - im * (gloss + 0.23))
        gray = (im[:, :, 0] * 0.2126 + im[:, :, 1] * 0.7152 + im[:, :, 2] * 0.0722)[:, :, None]
        im += (gray - im) * (0.23 * rain)
        im *= np.array([1.0 - 0.26 * rain, 1.0 - 0.215 * rain, 1.0 - 0.14 * rain], np.float32)
    # Fade through warm dusk into blue twilight. Rain suppresses the warm light.
    ambient = np.ones(3, np.float32)
    if twilight:
        ambient -= twilight * np.array([0.78, 0.695, 0.5], np.float32)
        amber = twilight * (1 - twilight) * (1 - rain)
        ambient += amber * np.array([1.6, 0.55, -0.32], np.float32)
        im *= ambient
        if camera is not None:
            _road_light(im, z, *camera, ambient, rain, twilight)
            _lamp_discs(im, z, *camera, twilight)
    # Extra optical extinction relative to the clear baseline. A 2% residual
    # contrast criterion gives -ln(.02) at one visibility range.
    beta = 3.912023 * (1.0 / visibility - 1.0 / 2000) + 0.0035 * rain
    if beta > 0:
        haze = np.array(
            [0.777 - 0.136 * rain, 0.811 - 0.127 * rain, 0.846 - 0.109 * rain], np.float32
        )
        transmittance = np.exp(-z * beta)[:, :, None]
        haze *= ambient
        im = haze + (im - haze) * transmittance
    if rain:
        _streaks(im, rain, tick, twilight)
    if ev:
        im *= 2.0 ** (ev / 2.2)
    return np.clip(im * 255.0 + 0.5, 0, 255).astype("u1")


def active(environment):
    return bool(
        environment
        and (
            environment.get("rain", 0)
            or environment.get("twilight", 0)
            or environment.get("exposure", 0)
            or environment.get("visibility", 2000) != 2000
        )
    )


def apply_camera(rgb, depth, state, cam, K, alpha=None):
    if not active(state.get("environment")):
        return rgb
    h = rgb.shape[0]
    if not np.isfinite(cam).all() or not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0:
        raise ValueError("Expected finite camera pose and positive focal lengths")
    focal = K[1, 1] / h
    horizon, scale = 1.0, None
    height = cam[2, 3] - state["z"]
    if abs(cam[2, 1]) > 0.01:
        horizon = K[1, 2] / h - focal * cam[2, 2] / cam[2, 1]
        scale = height * focal / abs(cam[2, 1])
    if alpha is not None:
        # The EVE overlay is an observer plate approximately eight metres away.
        depth = np.where(alpha[:, :, 0] > 0.5, 8.0, depth)
    return image_effects(
        rgb,
        depth,
        state["environment"],
        state.get("tick", 0),
        horizon=horizon,
        ground_scale=scale,
        camera=(state, np.asarray(cam, np.float32), np.asarray(K, np.float32)),
    )
