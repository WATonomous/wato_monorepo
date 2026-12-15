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
"""Register a complete EVE LiDAR recording to WGS84 UTM 17N and the local tile.
Calibrated camera poses are optional training inputs. Images stay local.
"""

from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np

from .log_scene import _default_odometry, _mounts, _odometry, _pose_at, _rectified, _window, _xyz
from .sensor_log import stamp_ns
from .tile_map import TileMap, _fixes, _register

ROOF = "/lidar_cc/velodyne_points"


def calibrate(relative_stamps, xyz, fix_times, fixes, antenna):
    """Estimate the odometry delay and metric frame from disjoint fit and test fixes.

    Delay is positive when the pose follows physical motion. Use a common time
    window for every delay, set the outer fifth aside, then choose delay on
    the training portion only. Ill-conditioned alignment is rejected.
    """
    mask = (fix_times > relative_stamps[0] + 0.81) & (fix_times < relative_stamps[-1] - 0.81)
    t, coords = fix_times[mask], fixes[mask]
    if len(t) < 32:
        raise ValueError("Need 32 or more time-aligned INSPVA fixes")
    inner = np.arange(len(t)) % 5 != 0
    scores = []
    for lag in np.arange(-10, 31) * 0.02:
        _, _, stats = _register(relative_stamps - lag, xyz, t[inner], coords[inner], antenna)
        scores.append((float(stats["xy_rms"]), float(lag)))
    lag = min(scores)[1]
    R, origin, stats = _register(relative_stamps - lag, xyz, t, coords, antenna)
    if stats["xy_rms"] > 2 or stats["z_rms"] > 2 or not np.isfinite([*stats.values()]).all():
        raise ValueError("Receiver residual too large to register to Ring Road")
    return (
        lag,
        R,
        origin,
        {
            **stats,
            "odometry_lag_s": lag,
            "yaw_rad": np.arctan2(R[1, 0], R[0, 0]),
            "origin_utm_m": origin.tolist(),
        },
    )


def drift_fit(times, positions, receivers, gps, arm, quaternions):
    """Align long logs even when the start and end of a traversal coincide.

    Choose odometry lag using every fourth training fix. A temporary fit at
    each candidate lag avoids selecting on the final fifth of held-out fixes.
    Interpolate a robust translation correction for drift and vertical bias.
    """
    from scipy.ndimage import gaussian_filter1d
    from scipy.spatial.transform import Rotation

    take = (receivers > times[0] + 0.81) & (receivers < times[-1] - 0.81)
    u, z = receivers[take], gps[take]
    if len(u) < 40:
        raise ValueError("Insufficient receiver-clock overlap")
    # Body-to-antenna lever arm remains valid during standstill.
    xyz = positions + Rotation.from_quat(quaternions[:, [1, 2, 3, 0]]).apply(arm)
    valid = np.arange(len(u)) % 5 != 0

    def sample(at):
        return np.stack([np.interp(at, times, v) for v in xyz.T], axis=1)

    def fit(x, y):
        if np.max(np.ptp(x[:, :2], axis=0)) < 10:
            raise ValueError("Insufficient GPS baseline")
        local = x[:, :2] - x[:, :2].mean(0)
        world = y[:, :2] - y[:, :2].mean(0)
        a, _, b = np.linalg.svd(world.T @ local)
        R = a @ np.diag([1, np.sign(np.linalg.det(a @ b))]) @ b
        origin = np.r_[y[:, :2].mean(0) - R @ x[:, :2].mean(0), np.median(y[:, 2] - x[:, 2])]
        return R, origin

    trials = []
    ids = np.flatnonzero(valid)[::4]
    outer = np.arange(len(ids)) % 4 == 0
    for lag in np.arange(-10, 31) * 0.02:
        x = sample(u[ids] + lag)
        a, offset = fit(x[~outer], z[ids][~outer])
        error = x[outer, :2] @ a.T + offset[:2] - z[ids][outer, :2]
        trials.append((np.mean(np.minimum(16, (error**2).sum(1))), lag))
    lag = float(min(trials)[1])
    x = sample(u + lag)
    R, origin = fit(x[valid], z[valid])
    delta = z - origin - np.column_stack([x[:, :2] @ R.T, x[:, 2]])
    bin_n = np.floor(u[valid]).astype(int)
    ticks = np.unique(bin_n)
    values = np.stack([np.median(delta[valid][bin_n == i], axis=0) for i in ticks])
    clock = ticks + 0.5
    # Interpolate only between observed anchor times and hold the endpoint
    # outside coverage. The report includes the largest gap between fixes.
    correction = gaussian_filter1d(values, 2.0, axis=0, mode="nearest")
    residual = delta[~valid] - np.stack(
        [np.interp(u[~valid], clock, q) for q in correction.T], axis=1
    )
    h = np.linalg.norm(residual[:, :2], axis=1)
    result = {
        "count": len(u),
        "span": float(np.ptp(u)),
        "holdout": len(h),
        "xy_rms": float(np.sqrt(np.mean(h * h))),
        "xy_max": float(h.max()),
        "z_rms": float(np.sqrt(np.mean(residual[:, 2] ** 2))),
        "odometry_lag_s": lag,
        "yaw_rad": np.arctan2(R[1, 0], R[0, 0]),
        "origin_utm_m": origin.tolist(),
        "max_anchor_gap_s": float(np.diff(np.r_[times[0], u, times[-1]]).max()),
        "correction_knots": len(clock),
    }
    if result["xy_rms"] > 2 or result["z_rms"] > 2 or not np.isfinite(residual).all():
        raise ValueError("Excessive held-out receiver drift")
    return lag, R, origin, result, clock, correction


def chunks(source, tile, archive, images=None, image_stride=1):
    """Transform every usable scan to tile XYZ metres. Exclude scanner self-returns."""
    from mcap.reader import make_reader

    source = Path(source)
    with source.open("rb") as f:
        stats = make_reader(f).get_summary()
        if stats is None or stats.statistics is None:
            raise ValueError("Expected an indexed ROS 2 MCAP")
        duration = (stats.statistics.message_end_time - stats.statistics.message_start_time) * 1e-9
        roof_count = sum(
            stats.statistics.channel_message_counts.get(i, 0)
            for i, c in stats.channels.items()
            if c.topic == ROOF
        )
        if not roof_count:
            raise ValueError("Missing roof scanner")
    digest = hashlib.sha256()
    with source.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
    key = digest.hexdigest()
    duration += 0.000001
    topic = _default_odometry(source)
    poses = {}
    for _, msg, _ in _window(source, {topic: "nav_msgs/msg/Odometry"}, 0, duration, 0):
        if msg.child_frame_id.strip("/") != "base_footprint":
            raise ValueError("Use base_footprint odometry")
        poses[stamp_ns(msg)] = _odometry(msg)
    stamps = sorted(poses)
    if len(stamps) < 20:
        raise ValueError("Insufficient odometry")
    xyz = np.array([poses[n][0] for n in stamps])
    first = stamp_ns(
        next(_window(source, {ROOF: "sensor_msgs/msg/PointCloud2"}, 0, duration, 0))[1]
    )
    tf, fixes, lever, _ = _fixes(source, 0, duration)
    times = (np.array(stamps) - first) * 1e-9
    order = np.argsort(tf)
    indices = order[np.r_[True, np.diff(tf[order]) > 0]]
    tf, fixes = tf[indices], fixes[indices]
    q = np.stack([poses[n][1] for n in stamps])
    if len(tf) and np.ptp(tf) > 40:
        lag, rotation, origin, stats, clock, correction = drift_fit(times, xyz, tf, fixes, lever, q)
    else:
        lag, rotation, origin, stats = calibrate(times, xyz, tf, fixes, lever)
        clock, correction = np.zeros(1), np.zeros((1, 3))
    archive["metadata"] = {
        "sha256": key,
        "duration_s": duration - 0.000001,
        "topic": topic,
        "raw_scans": roof_count,
        "registration": stats,
        "epoch_ns": first,
    }
    archive["time_ns"] = np.asarray(stamps, dtype=np.int64)
    archive["odom_xyz"] = xyz
    archive["odom_qwxyz"] = q
    # Keep coordinates relative to the existing reconstruction to preserve
    # millimetre precision for float32 ray tracing.
    frame = TileMap(tile)
    mounts = _mounts(source, "base_footprint")
    map_rotation = np.eye(3)
    map_rotation[:2, :2] = frame._rot.T @ rotation
    map_offset = origin - frame.origin
    map_offset[:2] = frame._rot.T @ map_offset[:2]
    transform = np.eye(4)
    transform[:3, :3] = map_rotation
    transform[:3, 3] = map_offset
    archive["tile_from_odom"] = transform
    correction[:, :2] = correction[:, :2] @ frame._rot
    archive["drift_times"] = clock
    archive["drift_tile_xyz"] = correction

    def drift(ns):
        return np.array([np.interp((ns - first) * 1.0e-9, clock, x) for x in correction.T])

    topics = {ROOF: "sensor_msgs/msg/PointCloud2"}
    camera = {}
    names, matrices, intrinsics, camera_ns = [], [], [], []
    counts = {}
    for c in ("nn", "ne", "nw"):
        topics[f"/camera_pano_{c}/camera_info"] = "sensor_msgs/msg/CameraInfo"
        topics[f"/camera_pano_{c}/image_rect_compressed"] = "sensor_msgs/msg/CompressedImage"
        counts[c] = 0
    points, scans, centers, seconds = [], [], [], []
    count = 0
    if image_stride < 1:
        raise ValueError("Use a positive image stride")
    for stream, msg, _ in _window(source, topics, 0, duration, 0):
        if stream != ROOF:
            c = stream.split("/")[1][-2:]
            if stream.endswith("camera_info"):
                if c not in camera:
                    camera[c] = _rectified(msg)
                continue
            ns = stamp_ns(msg)
            counts[c] += 1
            if c not in camera or (counts[c] - 1) % image_stride:
                continue
            rig = _pose_at(poses, stamps, ns + round(lag * 1e9), 200_000_000)
            if rig is None:
                continue
            K, C = camera[c]
            names.append(f"{c}/{ns}.jpg")
            matrices.append(transform @ rig @ mounts[msg.header.frame_id.strip("/")] @ C)
            matrices[-1][:3, 3] += drift(ns)
            intrinsics.append(K)
            camera_ns.append(ns)
            if images is not None:
                image = Path(images) / key / names[-1]
                image.parent.mkdir(parents=True, exist_ok=True)
                jpeg = bytes(msg.data)
                if not jpeg.startswith(b"\xff\xd8"):
                    raise ValueError("Expected JPEG input")
                if not image.exists():
                    image.write_bytes(jpeg)
            continue
        # Same centre-of-sweep approximation as the visual tile.
        ns = stamp_ns(msg)
        pose = _pose_at(poses, stamps, ns + round((lag - 0.025) * 1e9), 200_000_000)
        if pose is None:
            continue
        extrinsic = mounts[msg.header.frame_id.strip("/")]
        v = _xyz(msg)
        count += len(v)
        q = v @ extrinsic[:3, :3].T + extrinsic[:3, 3]
        # Limit the reconstruction to the local roadside. The footprint is
        # deliberately conservative around the mirrors.
        keep = ((np.abs(q[:, 0]) > 2.65) | (np.abs(q[:, 1]) > 1.3)) & (
            np.sum(q * q, axis=1) < 27**2
        )
        q = q[keep]
        center = map_rotation @ pose[:3, 3] + map_offset + drift(ns)
        world = q @ (map_rotation @ pose[:3, :3]).T + center
        points.append(world.astype("f4"))
        scans.append(np.full(len(q), len(seconds), dtype=np.int32))
        centers.append(center)
        seconds.append((ns - first) * 1e-9)
        if len(seconds) == 800:
            yield (
                np.concatenate(points),
                np.concatenate(scans),
                np.asarray(centers),
                np.asarray(seconds),
                count,
            )
            points, scans, centers, seconds = [], [], [], []
            count = 0
    if len(seconds):
        yield (
            np.concatenate(points),
            np.concatenate(scans),
            np.asarray(centers),
            np.asarray(seconds),
            count,
        )
    archive["metadata"]["views"] = len(names)
    archive["metadata"]["image_stride"] = image_stride
    archive["names"] = np.array(names, dtype="U40")
    archive["camera_ns"] = np.asarray(camera_ns, dtype=np.int64)
    archive["camera_to_tile"] = np.asarray(matrices, dtype=float).reshape(-1, 4, 4)
    archive["intrinsics"] = np.asarray(intrinsics, dtype=float).reshape(-1, 3, 3)
