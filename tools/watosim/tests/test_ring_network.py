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
"""Coverage, geometry, time alignment, transient filtering and first returns."""

import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("scipy")
from watosim.ring_build import _stable, complete, stitch
from watosim.ring_capture import calibrate, drift_fit
from watosim.ring_network import FILL, MAP, SCAN, TILE, RingNetwork

TILE_DIR = Path(__file__).resolve().parents[1] / "ring-road"


@pytest.fixture(scope="module")
def ring():
    if not (TILE_DIR / "ring.npz").is_file():
        pytest.skip("Requires the full Ring Road network")
    return RingNetwork.load(TILE_DIR)


def test_closed_lane_mesh_and_metric_stations(ring):
    assert 2620 < ring.length < 2640
    assert np.linalg.norm(ring.spur[0] - ring.spur[-1]) < 1.0e-5
    assert len(ring.stops) == 10
    s = np.linspace(0, ring.length, 500)
    for reverse in [True, False]:
        d = ring.width * (0.5 if reverse else -0.5)
        xyz = ring.sample(s, d)
        np.testing.assert_allclose(xyz[0], xyz[-1], atol=1.0e-6)
        station, offset = ring.project(xyz[:, :2])
        assert abs((station - s + ring.length * 0.5) % ring.length - ring.length * 0.5).max() < 0.03
        np.testing.assert_allclose(offset, d, atol=0.001)
        pose = ring.pose(100, reverse=reverse)
        forward = np.array([np.cos(pose.yaw), np.sin(pose.yaw)])
        assert (ring.sample(100.5, d)[:2] - ring.sample(100, d)[:2]) @ forward * (
            -1 if reverse else 1
        ) > 0.35
        lane = ring.lane(reverse=reverse)
        assert lane.loop and 2600 < lane.length < 2650
    with pytest.raises(ValueError):
        ring.sample(-2, 10)
    vertices, indices = ring.triangles()
    normal = np.cross(
        vertices[indices[:, 1]] - vertices[indices[:, 0]],
        vertices[indices[:, 2]] - vertices[indices[:, 0]],
    )
    assert np.all(normal[:, 2] > 0)


def test_real_support_separate_from_map_prior(ring):
    report = json.loads((TILE_DIR / "ring.json").read_text())
    assert sum(report["coverage_m"].values()) == pytest.approx(ring.length)
    np.testing.assert_array_equal(ring.evidence >= SCAN, ring.source > 0)
    np.testing.assert_array_equal(ring.evidence == TILE, ring.source & 1 != 0)
    assert report["coverage_m"]["visual_tile"] > 140
    assert sum(report["coverage_m"][x] for x in ["visual_tile", "extra_roof"]) > 250
    assert report["blocked_height_check"]["scored"] > 1500
    assert np.isfinite(ring.z).all()
    assert np.all(ring.source[(ring.evidence == MAP) | (ring.evidence == FILL)] == 0)
    assert len(ring.obstacles) > 1000
    assert np.all(ring.obstacle_support >= 4)
    json.dumps(ring.map_json(), allow_nan=False)


def test_short_holes_and_periodic_interpolation():
    a = np.zeros((96, 17)) + np.arange(17)[None, :] / 100
    a[:2] = np.nan
    a[40:85] = np.nan
    z, filled = complete(a)
    assert np.isfinite(z).all()
    assert filled[:2].all() and not filled[60].any()
    assert abs(z[1, 8] - 0.08) < 0.01
    assert not filled[10].any()


def test_fleeting_and_contradictory_cells_rejected():
    times = np.arange(20) * 0.4
    centers = np.column_stack([times, np.zeros((20, 2))])
    origin = centers + np.array([0.0, 0.0, 2.11])
    # Ten direct observations each. Ten later beams pass through one and stop
    # behind it. A third cell was observed in only one scan.
    wall = np.array([10.2, 3.0, 1.08])
    transient = np.array([10.2, -3.0, 1.08])
    points = np.vstack(
        [np.stack([wall, transient]) for _ in range(10)] + [np.array([9.0, 2.0, 2.0])]
    )
    indices = np.r_[np.repeat(np.arange(10), 2), 9]
    cloud = np.vstack(
        [[wall, transient if i < 10 else 2.0 * transient - o] for i, o in enumerate(origin)]
    )
    static, hits, stats = _stable(
        points, indices, centers, times, cloud, np.repeat(np.arange(20), 2)
    )
    assert stats["short_lived_or_sparse"] == stats["free_space_conflicts"] == 1
    np.testing.assert_allclose(static[0], wall, atol=2e-6)
    assert hits.tolist() == [10]


def test_registration_and_clock():
    times = np.arange(0, 30.0, 0.01)

    def path(t):
        return np.column_stack([5 * t, np.sin(t) * 3, t * 0.003])

    gps_t = times[100:-100:4]
    true = np.array([500000.0, 4600000.0, 300.0])
    gps = path(gps_t) + true
    lag, R, offset, quality = calibrate(times, path(times - 0.34), gps_t, gps, np.zeros(3))
    assert abs(lag - 0.34) < 0.001
    assert quality["xy_rms"] < 1e-6 and quality["holdout"] > 100
    np.testing.assert_allclose(R, np.eye(2), atol=1e-6)
    np.testing.assert_allclose(offset, true, atol=1e-6)
    with pytest.raises(ValueError):
        calibrate(times, path(times), gps_t[:1], gps[:1], np.zeros(3))


def test_long_recording_with_pose_drift():
    times = np.arange(0.0, 100.0, 0.02)
    gps_t = times[100:-100:3]

    def path(t):
        return np.column_stack([25 * np.sin(t / 15), 30 * np.cos(t / 15), 0.08 * np.sin(t / 4)])

    gps = path(gps_t) + np.array([500000.0, 4600000.0, 300.0])
    obs = path(times - 0.22)
    obs[:, 2] += 0.03 * times
    q = np.tile([1.0, 0, 0, 0], (len(times), 1))
    lag, _, _, quality, _, _ = drift_fit(times, obs, gps_t, gps, np.zeros(3), q)
    assert abs(lag - 0.22) < 0.001
    assert quality["z_rms"] < 0.03 and quality["xy_rms"] < 0.02


def test_two_registered_height_sources(ring):
    shape = ring.z.shape

    def packet(name, value):
        z = np.full(shape, np.nan)
        z[90:110] = value
        return z, np.empty((0, 3)), np.empty(0), {}, {"sha256": name}

    data, report = stitch(TILE_DIR, [packet("first", 1.0), packet("second", 1.10)])
    assert (data["source"][90:110] == 6).all()
    alignment = report["recordings"][1]["geometry"]
    assert alignment["z_adjustment_m"] == pytest.approx(-0.1)
    with pytest.raises(ValueError, match="Duplicate"):
        stitch(TILE_DIR, [packet("same", 1.0), packet("same", 1.0)])
    with pytest.raises(ValueError, match="Vertical mismatch"):
        stitch(TILE_DIR, [packet("first", 1.0), packet("second", 9.0)])


def test_scans_and_actor_occlusion(ring):
    pytest.importorskip("embreex")
    from watosim.ring_scan import RingScanner

    lidar = RingScanner(ring)
    pose = ring.pose(200)
    empty = lidar.capture(pose, 0)
    assert len(empty.points) > 1000 and np.isfinite(empty.points).all()
    assert not lidar.contacts(pose)
    x, y, z = ring.sample(208.0)
    car = {
        "id": "car",
        "x": x,
        "y": y,
        "z": z,
        "yaw": pose.yaw,
        "width": 2.0,
        "length": 4.0,
        "height": 1.6,
    }
    blocked = lidar.capture(pose, 3, [car])
    assert not np.array_equal(blocked.points, empty.points)
    car["x"], car["y"] = pose.x, pose.y
    assert lidar.contacts(pose, [car]) == ["actor:car"]


def test_profile_regularizes_seams_without_changing_support():
    data = np.zeros((192, 17))
    data[45:130] += 1.4
    data += np.arange(17)[None, :] * 0.005
    z, fill = complete(data)
    assert not fill.any()
    assert abs(np.roll(z, -1, axis=0) - z).max() < 0.052
    assert np.median(z[:, 13] - z[:, 3]) == pytest.approx(0.05, abs=0.01)


def test_repeated_lane_blockers_and_conservative_queries(ring):
    from watosim.ring_build import _unconfirmed
    from watosim.ring_scan import RingScanner

    pytest.importorskip("embreex")
    lane = ring.sample(120.0)
    pole = ring.xy[500] + ring.left[500] * (ring.width + 0.6)
    points = np.vstack([lane + [0, 0, 0.7], lane + [0, 0, 5.0], np.r_[pole, ring.z[500, 8] + 1]])
    maybe = _unconfirmed(points, [points], ring.tree, ring.z, ring.width)
    assert maybe.tolist() == [True, False, False]
    assert not _unconfirmed(
        points, [points, points[:1] + 0.02], ring.tree, ring.z, ring.width
    ).any()
    sensor = RingScanner(ring, include_unconfirmed=True)
    assert len(sensor.cells) == len(ring.obstacles) + len(ring.unconfirmed)
