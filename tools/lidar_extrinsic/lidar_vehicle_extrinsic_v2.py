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
"""Lidar yaw/pitch/roll vs vehicle, v2: direction scan with INS-fixed travel distance + deskew.

v1 (lidar_vehicle_extrinsic.py, next to this file) fits a free 6-DoF ICP per scan pair. On a
straight road the along-track translation is weakly constrained (ICP/INS distance ratio 0.88) and the
1.037-rev sweep skews each cloud along the direction of travel, so the per-pair azimuth scattered.

v2 fixes the translation magnitude to the INS distance D between the two scans, puts the travel
direction on the road plane at azimuth phi, deskews both clouds with the per-point `time` at the INS
speed along that direction, and scans phi over the full circle. The cost is a truncated point-to-plane
residual (rotation re-fitted at each phi). Stage 0: coarse global scan, no deskew. Stage 1/2: refine
with deskew around the previous minimum. Rigid mount -> one phi for all pairs (joint cost curve).

usage: python3 lidar_vehicle_extrinsic_v2.py <bag.mcap> [--max-pairs 60] [--min-speed 8] [--dt 0.4] [--out curves.npz]

Validated 2026-11-24: on the Jul 7 VLP-32C bag it returns yaw +7.20 / road-plane pitch 0.84 / travel elevation 0.495 deg,
matching the earlier v1 numbers. v1's free ICP is biased toward its start guess (the recorded TF) when the mount is far off.
"""

import argparse
import math
import time
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
from scipy.spatial import cKDTree

from lidar_vehicle_extrinsic import (
    R_from_q,
    expmap,
    ground_normal,
    rpy_from_R,
    stamp_from_raw,
)

LIDAR = "/lidar_cc/velodyne_points"
INS = "/novatel/oem7/inspva"
CAN = "/interfacing/can_state_estimator/body_velocity"
TF = "/tf_static"
LIDAR_HEIGHT = 2.11
VOX = 0.25
CAP = 0.15  # truncation of the point-to-plane residual (m)
MAX_D = 0.6  # max correspondence distance (m)


def cloud_xyzt(msg):
    f = {x.name: x for x in msg.fields}
    names = ["x", "y", "z"] + (["time"] if "time" in f else [])
    dt = np.dtype(
        {
            "names": names,
            "formats": ["<f4"] * len(names),
            "offsets": [f[n].offset for n in names],
            "itemsize": msg.point_step,
        }
    )
    a = np.frombuffer(bytes(msg.data), dtype=dt)
    p = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(np.float64)
    tau = a["time"].astype(np.float64) if "time" in f else None
    ok = np.all(np.isfinite(p), axis=1)
    r = np.linalg.norm(p[:, :2], axis=1)
    ok &= (r > 3.0) & (r < 80.0)
    return p[ok], (tau[ok] if tau is not None else None)


def vox_idx(p, s):
    _, idx = np.unique(np.floor(p / s).astype(np.int64), axis=0, return_index=True)
    return idx


def target(A, tauA, v_vec):
    P = A + tauA[:, None] * v_vec[None, :] if tauA is not None else A
    P = P[vox_idx(P, VOX)]
    tree = cKDTree(P)
    _, nn = tree.query(P, k=12, workers=-1)
    q = P[nn] - P[nn].mean(axis=1, keepdims=True)
    ev, evec = np.linalg.eigh(np.einsum("nki,nkj->nij", q, q) / 12)
    return tree, P, evec[:, :, 0], ev[:, 0] < 0.1 * ev[:, 1]


def cost(B, tauB, vB, tgt, u, D, iters=2):
    tree, P, nrm, planar = tgt
    Bd = B + tauB[:, None] * (vB * u)[None, :] if tauB is not None else B
    t = D * u
    R = np.eye(3)
    for it in range(iters + 1):
        q = Bd @ R.T + t
        d, idx = tree.query(q, distance_upper_bound=MAX_D, workers=-1)
        ok = np.isfinite(d)
        ok[ok] &= planar[idx[ok]]
        nn, qq = nrm[idx[ok]], q[ok]
        r = np.sum(nn * (qq - P[idx[ok]]), axis=1)
        L = np.sum(np.minimum(r * r, CAP * CAP)) + (len(q) - ok.sum()) * CAP * CAP
        if it == iters:
            break
        w = 1.0 / np.maximum(1.0, np.abs(r) / CAP)
        J = np.cross(qq - t, nn)
        H = J.T @ (J * w[:, None]) + 1e-6 * np.eye(3)
        R = expmap(-np.linalg.solve(H, J.T @ (w * r))) @ R
    return L


def parabola_min(x, y):
    i = int(np.argmin(y))
    if i == 0 or i == len(y) - 1:
        return x[i]
    a = np.polyfit(x[i - 1 : i + 2], y[i - 1 : i + 2], 2)
    return -a[1] / (2 * a[0]) if a[0] > 0 else x[i]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--max-pairs", type=int, default=60)
    ap.add_argument("--coarse-pairs", type=int, default=12)
    ap.add_argument("--dt", type=float, default=0.4)
    ap.add_argument("--min-speed", type=float, default=8.0)
    ap.add_argument("--out", default=None, help="optional .npz with the cost curves")
    ap.add_argument("--no-deskew", action="store_true")
    args = ap.parse_args()
    ts = get_typestore(Stores.ROS2_HUMBLE)
    T0 = time.time()

    ins, can, stamps, R_tf = [], [], [], None
    with AnyReader([Path(args.bag)], default_typestore=ts) as r:
        conns = [c for c in r.connections if c.topic in (LIDAR, INS, TF, CAN)]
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
            elif c.topic == CAN:
                m = r.deserialize(raw, c.msgtype)
                can.append((0.0, m.data))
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
    stamps = np.sort(np.array(stamps))
    print(
        f"pass 1: {len(stamps)} scans, {len(ins)} INS, {time.time() - T0:.0f} s",
        flush=True,
    )
    ti, spd = ins[:, 0], np.hypot(ins[:, 1], ins[:, 2])
    az = np.unwrap(np.radians(ins[:, 3]))
    if can:
        cs = np.array([c[1] for c in can])
        print(
            f"CAN body_velocity vs INS speed: mean CAN {cs[np.abs(cs) > 5].mean():.3f} (moving samples)"
        )

    pairs = []
    for a in range(len(stamps)):
        b = np.searchsorted(stamps, stamps[a] + args.dt)
        if b >= len(stamps) or abs(stamps[b] - stamps[a] - args.dt) > 0.06:
            continue
        ta, tb = stamps[a], stamps[b]
        w = (ti >= ta - 0.15) & (ti <= tb + 0.1)
        if (
            w.sum() < 3
            or np.diff(ti[w]).max() > 0.25
            or ti[w][0] > ta - 0.1
            or ti[w][-1] < tb
        ):
            continue
        if spd[w].min() < args.min_speed or np.degrees(np.ptp(az[w])) > 0.2:
            continue
        g = np.linspace(ta, tb, 50)
        D = np.trapz(np.interp(g, ti, spd), g)
        vA = np.mean(np.interp(np.linspace(ta - 0.1, ta, 5), ti, spd))
        vB = np.mean(np.interp(np.linspace(tb - 0.1, tb, 5), ti, spd))
        pairs.append((ta, tb, D, vA, vB))
    if not pairs:
        raise SystemExit(
            f"no straight pairs faster than {args.min_speed} m/s (needs {INS} and {LIDAR}); "
            "lower --min-speed or use a drive with straight stretches"
        )
    if len(pairs) > args.max_pairs:
        pairs = [
            pairs[i]
            for i in np.linspace(0, len(pairs) - 1, args.max_pairs).round().astype(int)
        ]
    need = {p[0] for p in pairs} | {p[1] for p in pairs}
    print(
        f"{len(pairs)} straight fast pairs (> {args.min_speed} m/s, dt {args.dt}); "
        f"speed range {min(p[3] for p in pairs):.1f}-{max(p[3] for p in pairs):.1f}",
        flush=True,
    )

    clouds = {}
    with AnyReader([Path(args.bag)], default_typestore=ts) as r:
        conns = [c for c in r.connections if c.topic == LIDAR]
        last = max(need)
        for c, _, raw in r.messages(connections=conns):
            s = stamp_from_raw(raw)
            if s in need:
                clouds[s] = cloud_xyzt(r.deserialize(raw, c.msgtype))
            if s >= last and len(clouds) == len(need):
                break
    has_t = all(v[1] is not None for v in clouds.values()) and not args.no_deskew
    print(
        f"pass 2: {len(clouds)} scans decoded, deskew={'on' if has_t else 'off'}, {time.time() - T0:.0f} s",
        flush=True,
    )

    # road plane from the near-field ground fits
    n_guess = (
        (R_tf.T @ np.array([0, 0, 1.0])) if R_tf is not None else np.array([0, 0, 1.0])
    )
    gs = []
    for ta in sorted({p[0] for p in pairs}):
        n_g, h_g = ground_normal(clouds[ta][0], n_guess, LIDAR_HEIGHT)
        if n_g is not None:
            gs.append((*n_g, h_g))
    gs = np.array(gs)
    n_med = np.median(gs[:, :3], axis=0)
    n_med /= np.linalg.norm(n_med)
    e1 = np.array([1.0, 0, 0]) - n_med[0] * n_med
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n_med, e1)
    U = lambda ph: math.cos(ph) * e1 + math.sin(ph) * e2  # noqa: E731
    print(
        f"road normal in lidar frame {np.round(n_med, 4)}; lidar height {np.median(gs[:, 3]):.3f} m "
        f"({len(gs)} fits)",
        flush=True,
    )

    # B clouds pre-voxelised once (voxel before deskew)
    Bs = {}
    for ta, tb, D, vA, vB in pairs:
        B, tB = clouds[tb]
        i = vox_idx(B, VOX)
        Bs[tb] = (B[i], tB[i] if tB is not None else None)

    def run(plist, phis, phi_ref, deskew_ref):
        """cost[pair, phi]; target A is deskewed along phi_ref when deskew_ref."""
        out = np.zeros((len(plist), len(phis)))
        for k, (ta, tb, D, vA, vB) in enumerate(plist):
            A, tA = clouds[ta]
            tgt = target(A, tA if deskew_ref else None, vA * U(phi_ref))
            Bv, tBv = Bs[tb]
            for j, ph in enumerate(phis):
                out[k, j] = cost(Bv, tBv if deskew_ref else None, vB, tgt, U(ph), D)
        return out

    # stage 0: global coarse scan, no deskew
    sub = [
        pairs[i]
        for i in np.linspace(0, len(pairs) - 1, min(args.coarse_pairs, len(pairs)))
        .round()
        .astype(int)
    ]
    phis0 = np.radians(np.arange(-180, 180, 4.0))
    c0 = run(sub, phis0, 0.0, False)
    j0 = c0.sum(0)
    order = np.argsort(j0)
    phi0 = phis0[order[0]]
    far = [
        phis0[i]
        for i in order
        if abs((phis0[i] - phi0 + math.pi) % (2 * math.pi) - math.pi) > math.radians(20)
    ]
    print(
        f"stage 0 (coarse, {len(sub)} pairs): min at {math.degrees(phi0):+.1f} deg, cost {j0[order[0]]:.1f}; "
        f"best >20 deg away: {math.degrees(far[0]):+.1f} deg cost {j0[[i for i in range(len(phis0)) if phis0[i] == far[0]][0]]:.1f}; "
        f"median cost {np.median(j0):.1f}; {time.time() - T0:.0f} s",
        flush=True,
    )

    ph = phi0
    res = None
    for stage, (half, step) in enumerate(
        [(8.0, 1.0), (4.0, 0.5), (2.5, 0.25)], start=1
    ):
        phis = ph + np.radians(np.arange(-half, half + 1e-9, step))
        c = run(pairs if stage == 3 else sub, phis, ph, has_t)
        j = c.sum(0)
        ph = parabola_min(phis, j)
        res = (phis, c, j)
        print(
            f"stage {stage}: joint min {math.degrees(ph):+.3f} deg, cost {j.min():.1f} (edge costs "
            f"{j[0]:.1f}/{j[-1]:.1f}); {time.time() - T0:.0f} s",
            flush=True,
        )
    phis, c, j = res
    per = np.array([math.degrees(parabola_min(phis, c[k])) for k in range(len(pairs))])
    tt = np.array([p[0] for p in pairs])
    print(
        f"\nper-pair phi*: median {np.median(per):+.3f}, mean {per.mean():+.3f}, std {per.std():.3f}, "
        f"IQR {np.percentile(per, 25):+.2f}..{np.percentile(per, 75):+.2f}, n={len(per)}"
    )
    q = np.array_split(np.argsort(tt), 4)
    print(
        "per-quarter median phi*: "
        + ", ".join(f"{np.median(per[ix]):+.2f}" for ix in q)
    )
    rng = np.random.default_rng(0)
    bs = [np.median(per[rng.integers(0, len(per), len(per))]) for _ in range(500)]
    print(f"bootstrap std of the median: {np.std(bs):.3f} deg")

    phi_f = math.radians(np.median(per))
    # travel elevation: scan the direction tilt toward the road normal at the final azimuth
    eps = np.radians(np.arange(-2.0, 2.01, 0.5))
    ce = np.zeros((len(pairs), len(eps)))
    for k, (ta, tb, D, vA, vB) in enumerate(pairs):
        A, tA = clouds[ta]
        tgt = target(A, tA if has_t else None, vA * U(phi_f))
        Bv, tBv = Bs[tb]
        for j, e in enumerate(eps):
            ce[k, j] = cost(
                Bv,
                tBv if has_t else None,
                vB,
                tgt,
                math.cos(e) * U(phi_f) + math.sin(e) * n_med,
                D,
            )
    e_star = parabola_min(eps, ce.sum(0))
    e_pair = np.array(
        [math.degrees(parabola_min(eps, ce[k])) for k in range(len(pairs))]
    )
    u_t = math.cos(e_star) * U(phi_f) + math.sin(e_star) * n_med
    print(
        f"travel elevation above the road plane: {math.degrees(e_star):+.3f} deg (per-pair median "
        f"{np.median(e_pair):+.3f}, IQR {np.percentile(e_pair, 25):+.2f}..{np.percentile(e_pair, 75):+.2f}); "
        f"travel elevation in the lidar xy-plane: {math.degrees(math.asin(u_t[2])):+.3f} deg; "
        f"road-plane tilt in lidar frame: pitch-like {math.degrees(math.asin(-n_med[0])):+.3f}, "
        f"roll-like {math.degrees(math.asin(n_med[1])):+.3f}",
        flush=True,
    )
    x_b = U(phi_f)
    R_est = np.stack([x_b, np.cross(n_med, x_b), n_med], axis=1).T
    rpy_est = rpy_from_R(R_est)
    rpy_tf = rpy_from_R(R_tf) if R_tf is not None else np.full(3, np.nan)
    print("\nbase_link -> lidar_cc rpy (deg)      roll      pitch       yaw")
    print(
        f"  recorded /tf_static          {rpy_tf[0]:+9.3f} {rpy_tf[1]:+9.3f} {rpy_tf[2]:+9.3f}"
    )
    print(
        f"  measured (road + travel)     {rpy_est[0]:+9.3f} {rpy_est[1]:+9.3f} {rpy_est[2]:+9.3f}"
    )
    print(
        f"  measured - recorded          {rpy_est[0] - rpy_tf[0]:+9.3f} {rpy_est[1] - rpy_tf[1]:+9.3f} "
        f"{(rpy_est[2] - rpy_tf[2] + 180) % 360 - 180:+9.3f}"
    )
    # Values to use, as in PR #629: roll and yaw as measured, pitch = travel elevation in the
    # lidar xy-plane, since the direction of travel defines the vehicle's x axis. The road-plane
    # pitch above can differ from it by a few tenths of a degree.
    use = (rpy_est[0], math.degrees(math.asin(u_t[2])), rpy_est[2])
    print(
        f"  to use (pitch = travel elev) {use[0]:+9.3f} {use[1]:+9.3f} {use[2]:+9.3f}"
    )
    print(
        f"  to use - recorded            {use[0] - rpy_tf[0]:+9.3f} {use[1] - rpy_tf[1]:+9.3f} "
        f"{(use[2] - rpy_tf[2] + 180) % 360 - 180:+9.3f}"
    )
    print(
        "\nnext step, to write these into the URDF (dry run; add --write to edit the files):"
    )
    print(
        f"  python3 tools/lidar_extrinsic/rederive_lidar_children.py {use[0]:.3f} {use[1]:.3f} {use[2]:.3f}"
    )
    if args.out:
        np.savez(
            args.out,
            phis=np.degrees(phis),
            c=c,
            per=per,
            phis0=np.degrees(phis0),
            c0=c0,
            n_med=n_med,
            tt=tt,
        )
    print(f"total {time.time() - T0:.0f} s")


if __name__ == "__main__":
    main()
