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
"""First returns and contact probes on the reconstructed Ring Road strip.

World Z points up. Tile scans are expressed in a yaw-aligned ego frame with
origin on the ground, so a return on level road has z=0. The scanner sits
2.11 metres above that origin. Distances and angles use metres and radians.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

from .dynamics import WHEELBASE
from .sensing import rotation
from .terrain import Terrain
from .types import Pose, Scan

HEIGHT = 2.11
MAX_RANGE = 65.0
EDGE = 0.20
# Each row names four corners of a unit cube. Vertex index = x + 2*y + 4*z.
_CORNERS = np.array([[i & 1, (i >> 1) & 1, i >> 2] for i in range(8)], np.float32) - 0.5
_FACES = np.array(
    [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]], np.int32
)
_TRI = np.array([[0, 1, 2], [0, 2, 3]])


def _stable_cells(p, scans, terrain, edge, min_scans=3):
    """Keep cells with distinct observations spanning at least four scan intervals."""
    if len(scans) != len(p):
        raise ValueError("Expected one scan index per registered point")
    elevated = []
    for i in range(0, len(p), 250_000):
        chunk = p[i : i + 250_000]
        height = chunk[:, 2] - terrain.height(*chunk[:, :2].T)
        elevated.append(np.flatnonzero((height > 0.28) & (height < 8.0)) + i)
    ids = np.concatenate(elevated) if elevated else np.empty(0, dtype=int)
    if not len(ids):
        return np.empty((0, 3), np.int32), np.empty(0, np.int32)
    ijk = np.floor(p[ids] / edge).astype(np.int32)
    bounds = ijk.min(0)
    key = np.ravel_multi_index((ijk - bounds).T, ijk.max(0) - bounds + 1)
    order = np.lexsort((scans[ids], key))
    k = key[order]
    stamp = scans[ids[order]]
    # Count each scan once, even when several beams hit one voxel.
    first = np.flatnonzero(np.r_[True, (k[1:] != k[:-1]) | (stamp[1:] != stamp[:-1])])
    unique = k[first]
    starts = np.flatnonzero(np.r_[True, unique[1:] != unique[:-1]])
    stops = np.r_[starts[1:], len(first)]
    count = stops - starts
    stable = (count >= min_scans) & (stamp[first[stops - 1]] - stamp[first[starts]] >= 4)
    return ijk[order[first[starts[stable]]]], count[stable].astype(np.int32)


def _curb_segments(p, path, terrain):
    """Locate connected abrupt rises away from the driven corridor.

    Estimate steps before surface smoothing. The local path is single valued
    along +X. Empty bins and lowered driveway gaps are left open.
    """
    if np.any(np.diff(path[:, 0]) <= 0):
        raise ValueError("Curb fitting requires a path with strictly increasing X")
    dx, dy = 0.5, 0.125
    x0 = path[0, 0]
    nx = int((path[-1, 0] - x0) // dx)
    offsets = np.arange(-9.0, 9.0 + dy, dy)
    if nx < 2:
        return np.empty((0, 2, 4), np.float32)
    rows = np.floor((p[:, 0] - x0) / dx).astype(np.int32)
    lateral = p[:, 1] - np.interp(p[:, 0], path[:, 0], path[:, 1])
    cols = np.rint((lateral - offsets[0]) / dy).astype(np.int32)
    dh = p[:, 2] - np.interp(p[:, 0], path[:, 0], path[:, 2])
    mask = (rows >= 0) & (rows < nx) & (cols >= 0) & (cols < len(offsets)) & (abs(dh) < 0.65)
    idx = rows[mask] * len(offsets) + cols[mask]
    z = dh[mask]
    order = np.lexsort((z, idx))
    bins, first, count = np.unique(idx[order], return_index=True, return_counts=True)
    zgrid = np.full((nx, len(offsets)), np.nan)
    zgrid.flat[bins[count >= 4]] = z[order[first + count // 2]][count >= 4]
    x = x0 + (np.arange(nx) + 0.5) * dx
    cy = np.interp(x, path[:, 0], path[:, 1])
    cz = np.interp(x, path[:, 0], path[:, 2])
    segments = []
    for sign in (-1, 1):
        # Average adjacent medians to limit the effect of any single return.
        strip = zgrid[:, ::sign]
        lower = (strip[:, :-3] + strip[:, 1:-2]) * 0.5
        upper = (strip[:, 2:-1] + strip[:, 3:]) * 0.5
        rise = upper - lower
        locations = (offsets[:-3] + offsets[3:]) * 0.5
        valid = (locations > 0.8) & (rise >= 0.085) & (rise <= 0.275)
        j = np.argmax(valid, axis=1)
        yy = cy + sign * locations[j]
        k = np.arange(nx)
        edge = np.column_stack((x, yy, cz + lower[k, j], cz + upper[k, j]))
        found = valid.any(1) & terrain.observed(x, yy)
        join = found[:-1] & found[1:] & (abs(np.diff(yy)) <= 0.42)
        segments.append(np.stack((edge[:-1][join], edge[1:][join]), axis=1))
    return np.concatenate(segments).astype(np.float32)


def _registered(capture: Path, tile: Path):
    from .reality_tile import align, register_lidar

    _, times, front, poses, _ = align(capture)
    p, _, scan_times = register_lidar(capture, times, front, poses)
    with np.load(capture / "lidar.npz") as data:
        scans = np.repeat(np.arange(len(data["counts"]), dtype=np.int32), data["counts"])
    with np.load(tile / "path.npz") as data:
        path = data["points"]
        if path.shape != (len(scan_times), 3) or not np.array_equal(data["times"], scan_times):
            raise ValueError("Tile path and input capture have different scan timestamps")
    return p, scans, path


def _write_obstacles(tile, p, scans, path, terrain, fine):
    edge, min_scans = (0.10, 5) if fine else (EDGE, 3)
    cells, support = _stable_cells(p, scans, terrain, edge, min_scans)
    curbs = _curb_segments(p, path, terrain)
    np.savez_compressed(
        tile / "obstacles.npz", version=1, cells=cells, edge=edge, support=support, curbs=curbs
    )
    return len(cells), len(curbs)


def build_obstacles(capture: Path, tile: Path, *, fine=False):
    """Rebuild static raycast and contact geometry from a solved EVE capture."""
    return _write_obstacles(
        tile, *_registered(capture, tile), Terrain.load(tile / "terrain.npz"), fine
    )


def _overlap(centres, half, pose):
    """XY separating-axis test of a yawed Kia footprint and axis-aligned boxes."""
    R = rotation(pose.yaw)
    extent = np.abs(R)
    d = centres - np.array([pose.x, pose.y])
    car = np.array([2.06, 0.91])
    return np.all(abs(d) <= car @ extent.T + half, axis=-1) & np.all(
        abs(d @ R) <= car + half @ extent, axis=-1
    )


def _actor_box(actor):
    """The actor origin is on the ground. Return its box centre, half-size and axes."""
    half = np.array([actor["length"], actor["width"], actor["height"]]) * 0.5
    centre = np.array([actor["x"], actor["y"], actor["z"] + half[2]])
    if not (
        np.isfinite(centre).all()
        and np.isfinite(half).all()
        and np.all(half > 0)
        and math.isfinite(actor["yaw"])
    ):
        raise ValueError("Expected finite actor coordinates, heading and positive dimensions")
    return centre, half, rotation(actor["yaw"])


def _actor_returns(lengths, origin, dirs, actor):
    """Shorten each beam to the first surface of a yawed actor, if closer."""
    centre, half, axes = _actor_box(actor)
    delta = centre - origin
    distance_sq = float(delta @ delta)
    radius_sq = float(half @ half)
    if math.sqrt(distance_sq) - math.sqrt(radius_sq) >= MAX_RANGE:
        return
    # A bounding sphere cheaply rejects most rays. The actual intersection
    # below operates on three pairs of parallel planes in actor coordinates.
    if distance_sq > radius_sq:
        cutoff = math.sqrt(distance_sq - radius_sq)
        candidates = np.flatnonzero(dirs @ delta.astype(np.float32) >= cutoff - 1e-4)
    else:
        candidates = np.arange(len(dirs))
    if not len(candidates):
        return
    rays = dirs[candidates].astype(float)
    rays[:, :2] = rays[:, :2] @ axes
    delta[:2] = delta[:2] @ axes
    parallel = abs(rays) < 1e-10
    outside = np.any(parallel & (abs(delta) > half), axis=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        t0 = (delta - half) / rays
        t1 = (delta + half) / rays
    entry = np.max(np.where(parallel, -np.inf, np.minimum(t0, t1)), axis=1)
    leave = np.min(np.where(parallel, np.inf, np.maximum(t0, t1)), axis=1)
    hit = (leave > 0) & (entry <= leave) & ~outside
    depth = np.where(entry > 0, entry, leave)
    ids = candidates[hit]
    lengths[ids] = np.minimum(lengths[ids], depth[hit])


def mesh_returns(lengths, origin, dirs, actors):
    """One independent traffic BVH for this scan. Visual shadows never reflect rays."""
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    from .actor_render import _pose
    from .traffic_cars import NAMES, geometry

    vertices, triangles = [], []
    offset = 0
    for a in actors:
        if math.hypot(a["x"] - origin[0], a["y"] - origin[1]) > MAX_RANGE + a["length"]:
            continue
        if a.get("model") in NAMES:
            xyz, _, mesh = geometry(a, far=True)
            faces = mesh["triangles"]
        else:
            xyz, faces, rgba = _pose(a)
            faces = faces[rgba[:, 3] == 255]
        vertices.append(xyz)
        triangles.append(faces + offset)
        offset += len(xyz)
    if not offset:
        return
    scene = EmbreeScene()
    handle = TriangleMesh(
        scene,
        np.ascontiguousarray(np.vstack(vertices), np.float32),
        np.ascontiguousarray(np.vstack(triangles), np.int32),
    )
    origins = np.empty_like(dirs)
    origins[:] = origin
    np.minimum(lengths, scene.run(origins, dirs, query="DISTANCE"), out=lengths)
    del handle


def _actor_contact(pose, z, actor):
    centre, half, axes = _actor_box(actor)
    if centre[2] - half[2] >= z + 2.2 or centre[2] + half[2] <= z + 0.12:
        return False
    # Rotate the whole configuration into the actor frame, where _overlap
    # tests both pairs of separating axes against the ego footprint.
    dx, dy = (np.array([pose.x, pose.y]) - centre[:2]) @ axes
    relative = Pose(dx, dy, pose.yaw - actor["yaw"])
    return _overlap(np.zeros(2), half[:2], relative)


def _touches_curb(segments, pose):
    """Test each vertical riser against four rectangular tyre patches in plan."""
    if not len(segments):
        return False
    close = segments[np.abs(segments[:, 0, 0] - pose.x) < 2.5, :, :2]
    if not len(close):
        return False
    xy = (close - [pose.x, pose.y]) @ rotation(pose.yaw)
    # Separating axes are local X, local Y, and each segment's perpendicular.
    wheels = np.array([[x, y] for x in (-WHEELBASE / 2, WHEELBASE / 2) for y in (-0.78, 0.78)])
    half = np.array([0.16, 0.115])
    delta = xy.mean(axis=1)[:, None, :] - wheels
    line = (xy[:, 1] - xy[:, 0]) * 0.5
    normal = line[:, ::-1] * [-1.0, 1.0]
    overlap = np.all(abs(delta) <= half + abs(line[:, None, :]), axis=-1)
    return bool(
        np.any(
            overlap
            & (abs(np.sum(delta * normal[:, None, :], axis=2)) <= (abs(normal) @ half)[:, None])
        )
    )


class TileLidar:
    """Embree acceleration over supported terrain, curb faces and occupied cells.

    An optional barrier is an axis-aligned box given by centre X, centre Y,
    base Z, length, width and height in tile coordinates.
    """

    height = HEIGHT

    def __init__(self, tile: Path, barrier=None):
        try:
            from embreex.mesh_construction import TriangleMesh
            from embreex.rtcore_scene import EmbreeScene
        except ImportError as e:
            raise RuntimeError("Tile LiDAR requires embreex. See docs/integrations.md") from e
        tile = Path(tile)
        self.terrain = Terrain.load(tile / "terrain.npz")
        with np.load(tile / "obstacles.npz", allow_pickle=False) as data:
            if data["version"].item() != 1:
                raise ValueError("Unsupported obstacle tile")
            self.edge = float(data["edge"].item())
            self.obstacles = (data["cells"].astype(np.float32) + 0.5) * self.edge
            self.curbs = data["curbs"]
        if (
            not 0 < self.edge <= 1
            or self.obstacles.shape != (len(self.obstacles), 3)
            or self.curbs.shape != (len(self.curbs), 2, 4)
            or not np.isfinite(self.obstacles).all()
            or not np.isfinite(self.curbs).all()
        ):
            raise ValueError("Invalid obstacle geometry")
        self.obstacles = self.obstacles[np.argsort(self.obstacles[:, 0])]
        self.scene = EmbreeScene()
        self._meshes = []

        def add(verts, faces):
            if len(faces):
                self._meshes.append(
                    TriangleMesh(
                        self.scene,
                        np.ascontiguousarray(verts, np.float32),
                        np.ascontiguousarray(faces, np.int32),
                    )
                )

        def boxes(centres, size):
            verts = (centres[:, None, :] + _CORNERS * size).reshape(-1, 3)
            tr = _FACES[:, _TRI].reshape(-1, 3)
            faces = (8 * np.arange(len(centres), dtype=np.int32)[:, None, None] + tr).reshape(-1, 3)
            add(verts, faces)

        add(*self.terrain.triangles())
        boxes(self.obstacles, self.edge)
        if len(self.curbs):
            a, b = self.curbs.transpose(1, 0, 2)
            v = np.stack([a[:, :3], b[:, :3], b[:, [0, 1, 3]], a[:, [0, 1, 3]]], axis=1)
            add(v.reshape(-1, 3), (4 * np.arange(len(v))[:, None, None] + _TRI).reshape(-1, 3))
        self.barrier = None
        if barrier is not None:
            box = np.asarray(barrier, dtype=np.float32)
            if box.shape != (6,) or not np.isfinite(box).all() or min(box[3:]) <= 0:
                raise ValueError("Expected finite x, y, base Z and positive length, width, height")
            self.barrier = box
            boxes((box[:3] + [0, 0, box[5] / 2])[None, :], box[3:])
        az, el = np.meshgrid(np.arange(720) * math.pi / 360, np.deg2rad(np.linspace(-25, 15, 32)))
        self.rays = (
            np.stack((np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)), axis=-1)
            .reshape(-1, 3)
            .astype(np.float32)
        )

    def _z(self, pose: Pose):
        z = float(self.terrain.height(pose.x, pose.y))
        if not math.isfinite(z) or not math.isfinite(pose.yaw):
            raise ValueError("Pose outside terrain or invalid heading")
        return z

    def capture(self, pose: Pose, time_ns: int, actors=()) -> Scan:
        """Cast an instantaneous 360 degree sweep. Misses do not generate points."""
        z = self._z(pose)
        dirs = self.rays.copy()
        dirs[:, :2] = dirs[:, :2] @ rotation(pose.yaw).astype(np.float32).T
        origin = np.array([pose.x, pose.y, z + HEIGHT])
        if self._meshes:
            origins = np.empty_like(dirs)
            origins[:] = origin
            lengths = self.scene.run(origins, dirs, query="DISTANCE")
        else:
            lengths = np.full(len(dirs), np.inf, dtype=np.float32)
        if getattr(self, "mesh_actors", False):
            mesh_returns(lengths, origin, dirs, actors)
        else:
            for actor in actors:
                _actor_returns(lengths, origin, dirs, actor)
        hit = (lengths > 0.12) & (lengths < MAX_RANGE)
        d = lengths[hit]
        points = np.empty((len(d), 4), np.float32)
        points[:, :3] = self.rays[hit] * d[:, None]
        points[:, 2] += HEIGHT
        points[:, 3] = 1 / (1 + 0.04 * d)
        return Scan(time_ns, points)

    def above_ground(self, pose: Pose, scan: Scan):
        """Height residual for each hit against the local fitted ground at its XY."""
        xy = scan.points[:, :2] @ rotation(pose.yaw).T + [pose.x, pose.y]
        return scan.points[:, 2] + self._z(pose) - self.terrain.height(*xy.T)

    def contacts(self, pose: Pose, actors=()) -> tuple[str, ...]:
        """Static and dynamic overlap labels, without applying impulses."""
        z = self._z(pose)
        labels = []
        if self.barrier is not None:
            b = self.barrier
            if b[2] < z + 2.2 and b[2] + b[5] > z + 0.12 and _overlap(b[:2], b[3:5] * 0.5, pose):
                labels.append("barrier")
        if _touches_curb(self.curbs, pose):
            labels.append("curb")
        i, j = np.searchsorted(self.obstacles[:, 0], [pose.x - 3, pose.x + 3])
        near = self.obstacles[i:j]
        half = self.edge * 0.5
        near = near[(near[:, 2] + half > z + 0.12) & (near[:, 2] - half < z + 2.2)]
        if len(near) and np.any(_overlap(near[:, :2], np.array([half, half]), pose)):
            labels.append("obstacle")
        for actor in actors:
            if _actor_contact(pose, z, actor):
                labels.append("actor:" + actor["id"])
        return tuple(labels)


def _range_errors(lidar, points, scan_ids, path):
    """Compare first hits along directions to withheld returns in two height bands."""
    origins = path[scan_ids].astype(np.float32)
    origins[:, 2] = lidar.terrain.height(*origins[:, :2].T) + HEIGHT
    delta = points - origins
    distance = np.linalg.norm(delta, axis=1)
    x, y = points[:, :2].T
    lateral = y - np.interp(x, path[:, 0], path[:, 1])
    residual = points[:, 2] - lidar.terrain.height(x, y)
    valid = (
        (distance > 5) & (distance < 25) & (abs(lateral) < 9) & (x > path[0, 0]) & (x < path[-1, 0])
    )
    bands = {"ground": abs(residual) < 0.12, "elevated": (residual > 0.35) & (residual < 2.2)}
    result = {}
    for key, band in bands.items():
        keep = valid & band
        truth = distance[keep]
        if not len(truth):
            result[key] = {"rays": 0}
            continue
        directions = (delta[keep] / truth[:, None]).astype(np.float32)
        ranges = lidar.scene.run(origins[keep], directions, query="DISTANCE")
        hit = (ranges > 0.12) & (ranges < MAX_RANGE)
        error = abs(ranges[hit] - truth[hit])
        result[key] = {
            "rays": len(truth),
            "hits": len(error),
            "within_half_m": int(np.count_nonzero(error <= 0.5)),
            "median_m": float(np.median(error)) if len(error) else None,
            "p90_m": float(np.percentile(error, 90)) if len(error) else None,
        }
    return result


def check_ranges(capture: Path, tile: Path, *, fine=False):
    """Refit geometry without every fifth scan. Reuse the solved visual trajectory."""
    from tempfile import TemporaryDirectory

    from .terrain import fit_terrain

    points, scans, path = _registered(capture, tile)
    hold = scans % 5 == 0
    fit = points[~hold]
    terrain = fit_terrain(fit, path, margin=15.0)
    with TemporaryDirectory() as directory:
        scratch = Path(directory)
        terrain.save(scratch / "terrain.npz")
        _write_obstacles(scratch, fit, scans[~hold], path, terrain, fine)
        return _range_errors(TileLidar(scratch), points[hold], scans[hold], path)


if __name__ == "__main__":
    import json

    parser = argparse.ArgumentParser(
        description="Fit the static obstacle layer for a registered tile."
    )
    parser.add_argument("capture", type=Path)
    parser.add_argument("tile", type=Path)
    parser.add_argument(
        "--holdout", action="store_true", help="Check range errors in a temporary tile"
    )
    parser.add_argument(
        "--fine", action="store_true", help="Fit 10 cm voxels with five-scan support"
    )
    args = parser.parse_args()
    if args.holdout:
        print(json.dumps(check_ranges(args.capture, args.tile, fine=args.fine), indent=2))
    else:
        n, c = build_obstacles(args.capture, args.tile, fine=args.fine)
        print(f"{n} stable occupied cells, {c} supported curb segments")
