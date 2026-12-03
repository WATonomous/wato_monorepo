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
"""Measure the lidar's rotation relative to the vehicle from raw scans + INS, no eidos needed (v1).

Prefer lidar_vehicle_extrinsic_v2.py. This free-ICP version is biased toward its start guess (the
recorded TF): on the remounted VLS-128, 53 deg off its TF, it returned -6 deg instead of -45.7 deg.
It is kept as a cross-check for small corrections, and because v2 imports its helpers.

The vehicle frame (base_footprint) is defined physically:
  z = road normal       -> ground-plane fit in each scan (gives lidar roll + pitch)
  x = direction of travel on straight road -> scan-to-scan ICP translation (gives lidar yaw, and
      pitch again as a cross-check: travel should lie in the ground plane)
and compared with the base_link -> lidar_cc rotation recorded in the bag's /tf_static.

Pairs: scan i and the scan ~--dt later, kept only when the INS says the car is moving
(> --min-speed) and straight (heading change < 0.2 deg over the pair). ICP is point-to-plane on
voxel-downsampled scans; pairs whose ICP distance disagrees with the INS distance are dropped.

usage: python3 lidar_vehicle_extrinsic.py <rosbag2 dir | .mcap> [--max-pairs 150] [--dt 0.4]
"""

import argparse
import math
import time
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
from scipy.spatial import cKDTree

LIDAR = "/lidar_cc/velodyne_points"
INS = "/novatel/oem7/inspva"
TF_STATIC = "/tf_static"
LIDAR_HEIGHT = 2.11  # base_footprint -> lidar_cc z in the URDF (1.76 + 0.35)


def rpy_from_R(R):
    roll = math.atan2(R[2, 1], R[2, 2])
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.degrees([roll, pitch, yaw])


def R_from_q(x, y, z, w):
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def expmap(w):
    th = np.linalg.norm(w)
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if th < 1e-12:
        return np.eye(3) + K
    return np.eye(3) + math.sin(th) / th * K + (1 - math.cos(th)) / th**2 * K @ K


def cloud_xyz(msg):
    off = {f.name: f.offset for f in msg.fields}
    dt = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4"] * 3,
            "offsets": [off["x"], off["y"], off["z"]],
            "itemsize": msg.point_step,
        }
    )
    a = np.frombuffer(
        msg.data.tobytes() if hasattr(msg.data, "tobytes") else bytes(msg.data),
        dtype=dt,
    )
    p = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(np.float64)
    p = p[np.all(np.isfinite(p), axis=1)]
    r = np.linalg.norm(p[:, :2], axis=1)
    return p[(r > 3.0) & (r < 80.0)]  # drop ego-vehicle returns


def voxel(p, s):
    _, idx = np.unique(np.floor(p / s).astype(np.int64), axis=0, return_index=True)
    return p[idx]


def normals(p, k=12):
    tree = cKDTree(p)
    _, nn = tree.query(p, k=k)
    q = p[nn] - p[nn].mean(axis=1, keepdims=True)
    C = np.einsum("nki,nkj->nij", q, q) / k
    ev, evec = np.linalg.eigh(C)
    n = evec[:, :, 0]
    planar = ev[:, 0] < 0.1 * ev[:, 1]
    return tree, n, planar


def icp(src, dst, R0, t0):
    """Point-to-plane ICP; returns R, t mapping src into dst and the translation-block eigenvalues."""
    tree, n, planar = normals(dst)
    R, t = R0.copy(), t0.copy()
    for max_d in [1.5, 1.0, 0.6, 0.4, 0.3, 0.25, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2]:
        for _ in range(2):
            p = src @ R.T + t
            d, idx = tree.query(p, distance_upper_bound=max_d)
            ok = np.isfinite(d)
            ok[ok] &= planar[idx[ok]]
            p, q, nn = p[ok], dst[idx[ok]], n[idx[ok]]
            r = np.sum(nn * (p - q), axis=1)
            J = np.hstack([np.cross(p, nn), nn])
            w = 1.0 / np.maximum(1.0, np.abs(r) / 0.05)  # Huber
            H = J.T @ (J * w[:, None])
            x = -np.linalg.solve(H, J.T @ (w * r))
            dR = expmap(x[:3])
            R, t = dR @ R, dR @ t + x[3:]
            if np.linalg.norm(x) < 1e-6:
                break
    ev = np.linalg.eigvalsh(H[3:, 3:])
    return R, t, ev, int(ok.sum())


def ground_normal(p, n_guess, h_guess):
    """Plane fit to near-field road points; returns unit normal (pointing up) and height."""
    r = np.linalg.norm(p[:, :2], axis=1)
    m = (r > 4.0) & (r < 20.0)
    n, h = n_guess, h_guess
    for thr in [0.4, 0.15, 0.08]:
        sel = m & (np.abs(p @ n + h) < thr)
        if sel.sum() < 200:
            return None, None
        q = p[sel]
        c = q.mean(axis=0)
        _, _, vt = np.linalg.svd(q - c, full_matrices=False)
        n = vt[2] if vt[2] @ n_guess > 0 else -vt[2]
        h = -c @ n
    return n, h


def stamp_from_raw(raw):
    b = bytes(raw[4:12])
    return (
        int.from_bytes(b[:4], "little", signed=True)
        + int.from_bytes(b[4:], "little") * 1e-9
    )


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("bag")
    ap.add_argument("--max-pairs", type=int, default=150)
    ap.add_argument(
        "--dt", type=float, default=0.4, help="target time between paired scans (s)"
    )
    ap.add_argument("--min-speed", type=float, default=4.0)
    ap.add_argument("--voxel", type=float, default=0.2)
    args = ap.parse_args()
    ts = get_typestore(Stores.ROS2_HUMBLE)
    t0 = time.time()

    # ---- pass 1: INS, lidar stamps, /tf_static ----
    ins, stamps, R_tf = [], [], None
    with AnyReader([Path(args.bag)], default_typestore=ts) as r:
        conns = [c for c in r.connections if c.topic in (LIDAR, INS, TF_STATIC)]
        for c, _, raw in r.messages(connections=conns):
            if c.topic == LIDAR:
                stamps.append(stamp_from_raw(raw))
            elif c.topic == INS:
                m = r.deserialize(raw, c.msgtype)
                ins.append(
                    (
                        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                        m.north_velocity,
                        m.east_velocity,
                        m.azimuth,
                    )
                )
            elif R_tf is None:
                m = r.deserialize(raw, c.msgtype)
                for tr in m.transforms:
                    if (
                        tr.header.frame_id == "base_link"
                        and tr.child_frame_id == "lidar_cc"
                    ):
                        q = tr.transform.rotation
                        R_tf = R_from_q(q.x, q.y, q.z, q.w)
    ins = np.array(sorted(ins))
    stamps = np.array(stamps)
    if R_tf is None:
        raise SystemExit("no base_link -> lidar_cc in /tf_static")
    print(f"pass 1: {len(stamps)} scans, {len(ins)} INS msgs, {time.time() - t0:.0f} s")

    ti = ins[:, 0]
    spd = np.hypot(ins[:, 1], ins[:, 2])
    az = np.unwrap(np.radians(ins[:, 3]))
    order = np.argsort(stamps)
    st = stamps[order]
    pairs = []
    for a in range(len(st)):
        b = np.searchsorted(st, st[a] + args.dt)
        if b >= len(st) or abs(st[b] - st[a] - args.dt) > 0.1:
            continue
        ta, tb = st[a], st[b]
        w = (ti >= ta - 0.1) & (ti <= tb + 0.1)
        if (
            w.sum() < 3
            or np.diff(ti[w]).max() > 0.25
            or ti[w][0] > ta
            or ti[w][-1] < tb
        ):
            continue
        if spd[w].min() < args.min_speed:
            continue
        if np.degrees(np.ptp(az[w])) > 0.2:
            continue
        g = np.linspace(ta, tb, 50)
        dist = np.trapz(np.interp(g, ti, spd), g)
        pairs.append((ta, tb, dist))
    # spread the pairs over the whole drive, no scan reused
    if len(pairs) > args.max_pairs:
        pairs = [
            pairs[i]
            for i in np.linspace(0, len(pairs) - 1, args.max_pairs).round().astype(int)
        ]
    need = {p[0] for p in pairs} | {p[1] for p in pairs}
    print(
        f"{len(pairs)} straight, moving pairs (speed > {args.min_speed} m/s, dt {args.dt} s)"
    )
    if not pairs:
        raise SystemExit("no usable pairs")

    # ---- pass 2: decode the needed scans ----
    clouds = {}
    with AnyReader([Path(args.bag)], default_typestore=ts) as r:
        conns = [c for c in r.connections if c.topic == LIDAR]
        last = max(need)
        for c, _, raw in r.messages(connections=conns):
            s = stamp_from_raw(raw)
            if s in need:
                clouds[s] = cloud_xyz(r.deserialize(raw, c.msgtype))
            if s >= last and len(clouds) == len(need):
                break
    print(f"pass 2: {len(clouds)} scans decoded, {time.time() - t0:.0f} s")

    # ---- per pair: ICP travel direction + ground normals ----
    n_tf = R_tf.T @ np.array([0, 0, 1.0])  # expected road normal in the lidar frame
    d_tf = R_tf.T @ np.array(
        [1.0, 0, 0]
    )  # expected travel direction in the lidar frame
    rows, grounds = [], []
    for ta, tb, dist in pairs:
        A, B = clouds[ta], clouds[tb]
        for P in (A,):
            n_g, h_g = ground_normal(P, n_tf, LIDAR_HEIGHT)
            if n_g is not None:
                grounds.append((*n_g, h_g))
        Av, Bv = voxel(A, args.voxel), voxel(B, args.voxel)
        R, t, ev, n_used = icp(
            Bv, Av, np.eye(3), d_tf * dist
        )  # B (later) into A's frame
        dyaw = math.atan2(R[1, 0], R[0, 0])
        d = (
            expmap(np.array([0, 0, -dyaw / 2])) @ t
        )  # chord -> mid-pair travel direction
        rows.append(
            (
                ta,
                dist,
                np.linalg.norm(t),
                *(d / np.linalg.norm(d)),
                math.degrees(dyaw),
                ev[0],
                n_used,
            )
        )
    rows = np.array(rows)
    grounds = np.array(grounds)
    ratio = rows[:, 2] / rows[:, 1]
    keep = (np.abs(ratio - np.median(ratio)) < 0.03) & (rows[:, 7] > 50)
    D = rows[keep, 3:6]
    yaw_l = np.degrees(
        np.arctan2(D[:, 1], D[:, 0])
    )  # travel azimuth in the lidar frame
    elev_l = np.degrees(np.arcsin(D[:, 2]))  # travel elevation in the lidar frame
    d_med = np.median(D, axis=0)
    d_med /= np.linalg.norm(d_med)
    n_med = np.median(grounds[:, :3], axis=0)
    n_med /= np.linalg.norm(n_med)

    # Vehicle frame in lidar coordinates: z = road normal, x = travel projected on the road plane
    x_b = d_med - (d_med @ n_med) * n_med
    x_b /= np.linalg.norm(x_b)
    y_b = np.cross(n_med, x_b)
    R_est = np.stack(
        [x_b, y_b, n_med], axis=1
    ).T  # rows = base axes in lidar coords -> base <- lidar

    def boot(fn, n=300):
        rng = np.random.default_rng(0)
        out = [
            fn(
                rng.integers(0, len(D), len(D)),
                rng.integers(0, len(grounds), len(grounds)),
            )
            for _ in range(n)
        ]
        return np.std(out, axis=0)

    def est(ii, jj):
        d = np.median(D[ii], axis=0)
        n_ = np.median(grounds[jj, :3], axis=0)
        n_ /= np.linalg.norm(n_)
        x = d - (d @ n_) * n_
        x /= np.linalg.norm(x)
        return rpy_from_R(np.stack([x, np.cross(n_, x), n_], axis=1).T)

    sd = boot(est)
    rpy_tf, rpy_est = rpy_from_R(R_tf), rpy_from_R(R_est)
    print(
        f"\npairs used {keep.sum()} / {len(rows)} (ICP/INS distance ratio median {np.median(ratio):.4f}); "
        f"ground fits {len(grounds)}"
    )
    print(
        f"travel direction in lidar frame: azimuth {np.median(yaw_l):+.3f} deg (IQR "
        f"{np.percentile(yaw_l, 25):+.2f}..{np.percentile(yaw_l, 75):+.2f}), "
        f"elevation {np.median(elev_l):+.3f} deg"
    )
    print(
        f"travel elevation above the fitted road plane: {math.degrees(math.asin(d_med @ n_med)):+.3f} deg "
        "(should be ~0)"
    )
    print(
        f"lidar height above road: {np.median(grounds[:, 3]):.3f} m (URDF {LIDAR_HEIGHT})"
    )
    print("\nbase_link -> lidar_cc rpy (deg)      roll      pitch       yaw")
    print(
        f"  recorded /tf_static          {rpy_tf[0]:+9.3f} {rpy_tf[1]:+9.3f} {rpy_tf[2]:+9.3f}"
    )
    print(
        f"  measured (road + travel)     {rpy_est[0]:+9.3f} {rpy_est[1]:+9.3f} {rpy_est[2]:+9.3f}"
    )
    print(f"  bootstrap std                {sd[0]:9.3f} {sd[1]:9.3f} {sd[2]:9.3f}")
    print(
        f"  measured - recorded          {rpy_est[0] - rpy_tf[0]:+9.3f} {rpy_est[1] - rpy_tf[1]:+9.3f} "
        f"{rpy_est[2] - rpy_tf[2]:+9.3f}"
    )
    # time trend of the yaw estimate
    tk = rows[keep, 0]
    q = np.array_split(np.argsort(tk), 4)
    print(
        "  travel-based yaw by quarter of the drive: "
        + ", ".join(f"{-np.median(yaw_l[ix]):+.2f}" for ix in q if len(ix))
    )
    sp = rows[keep, 1] / args.dt
    for lo, hi in [(0, 8), (8, 11), (11, 99)]:
        m = (sp >= lo) & (sp < hi)
        if m.sum() > 5:
            print(
                f"  travel-based yaw at {lo}-{hi} m/s (n={m.sum()}): {-np.median(yaw_l[m]):+.2f}"
            )
    print(f"total {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
