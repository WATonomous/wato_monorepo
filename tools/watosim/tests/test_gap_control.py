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
"""Regression checks for gap estimates, control authority and the generated tile."""

import numpy as np
import pytest

from watosim.dynamics import TICK_HZ
from watosim.gap_control import GapControl
from watosim.types import Pose, Scan

FRAME = 100_000_000  # 10 Hz LiDAR
CRUISE = 8.0
STOPPED = Pose(0, 0, 0, 0)
MOVING = Pose(0, 0, 0, CRUISE)


@pytest.fixture(scope="module")
def tile(demo_tile):
    # Build Embree geometry once. Each drive below starts with a fresh reset.
    pytest.importorskip("scipy")
    pytest.importorskip("embreex")
    from watosim.drive import TileDrive

    return TileDrive(demo_tile)


def test_default_crossing_halts_then_departs(tile):
    tile.reset(traffic="crossing")
    assert tile.vehicle.pose.x == 27 and tile.vehicle.pose.speed == 0
    first_brake = departure = None
    for _ in range(11 * TICK_HZ):
        cmd = tile.control()
        now = tile.tick / TICK_HZ
        if tile.plan.reason == "yielding":
            assert cmd.speed == 0
            if first_brake is None:
                first_brake = now
                assert 11 < tile.near < 14
        elif first_brake is not None and departure is None:
            departure = now
            assert tile.vehicle.pose.speed < 0.12
            assert tile.near is None and cmd.speed > 0
        tile.advance()
        assert not tile.finished and not tile.contacts
    assert first_brake == pytest.approx(5.3, abs=0.15)
    assert departure == pytest.approx(7.8, abs=0.2)
    assert tile.gaps[False].resumes == 1
    assert tile.vehicle.pose.x > 70 and tile.vehicle.pose.speed > 5


def test_mixed_traffic_preserves_lane_steering_and_manual_authority(tile):
    tile.reset(traffic="mixed")
    reasons = set()
    max_error = max_steer = 0.0
    for _ in range(8 * TICK_HZ):
        cmd = tile.control()
        reasons.add(tile.plan.reason)
        max_steer = max(max_steer, abs(cmd.steer))
        max_error = max(max_error, abs(tile.lane.error(tile.vehicle.pose)))
        tile.advance()
        assert not tile.finished and not tile.contacts
    assert {"following", "yielding"} <= reasons
    assert tile.gaps[False].resumes == 1
    # A straight, centred drive needs no steering while yielding.
    assert max_steer < 1e-6 and max_error < 1e-6
    assert tile.control("manual", steer=-0.6).steer == pytest.approx(-0.3)
    assert tile.interventions == 1
    assert abs(tile.control().steer) < 0.1


def test_four_metre_per_second_lead_and_gap_reset():
    tracker = GapControl()
    ego = Pose(0, 0, 0, 4.0)
    # World X increments by 40 cm each fresh frame even at constant headway.
    for i in range(7):
        tracker.observe(i * FRAME, 50.0 + 0.4 * i)
    assert tracker.leader_speed == pytest.approx(4.0)
    speed, reason = tracker.plan(ego, 12.8, CRUISE)
    assert reason == "following" and speed == pytest.approx(4.0)
    assert tracker.plan(ego, 11, CRUISE)[0] < speed < tracker.plan(ego, 15, CRUISE)[0]
    # A long interruption invalidates velocity even if the next range is similar.
    tracker.observe(10 * FRAME, 53.0)
    assert tracker.leader_speed == 0
    for i in range(11, 15):
        tracker.observe(i * FRAME, 53.0 + (i - 10) * 0.4)
    assert tracker.leader_speed == pytest.approx(4.0)
    # A closer object appearing abruptly should not inherit the leader's velocity.
    tracker.observe(15 * FRAME, 46.0)
    assert tracker.leader_speed == 0


def test_stationary_barrier_never_releases_on_repeated_hits():
    tracker = GapControl()
    tracker.observe(0, 50.0)
    assert tracker.plan(Pose(38, 0, 0, CRUISE), 12, CRUISE) == (0, "yielding")
    # The extra clearance exceeds the moving-leader release distance. The fixed
    # obstacle must still hold the vehicle, even with a few isolated lost returns.
    for i in range(1, 101):
        near = None if i % 17 == 0 else 9.0
        tracker.observe(i * FRAME, None if near is None else 50.0)
        assert tracker.plan(Pose(41, 0, 0, 0), near, CRUISE) == (0, "yielding")
    assert tracker.resumes == 0


def test_distant_parked_car_after_crossing_allows_restart():
    tracker = GapControl()
    tracker.observe(0, 10.0)
    assert tracker.plan(MOVING, 10.0, CRUISE) == (0, "yielding")
    # A parked car is visible beyond the crossing. Replanning the same
    # scan cannot count toward the seven fresh scans needed for release.
    for i in range(1, 7):
        tracker.observe(i * FRAME, 20.0)
        for _ in range(6):
            assert tracker.plan(STOPPED, 20.0, CRUISE) == (0, "yielding")
    tracker.observe(7 * FRAME, 20.0)
    assert tracker.plan(STOPPED, 20.0, CRUISE) == (CRUISE, "follow lane")
    assert tracker.resumes == 1


def test_stale_or_duplicate_clears_cannot_release_a_stop():
    tracker = GapControl()
    tracker.observe(0, 10.0)
    assert tracker.plan(MOVING, 10.0, CRUISE)[0] == 0
    for i in range(1, 7):
        tracker.observe(i * FRAME, None)
        for stamp in (i * FRAME, (i - 1) * FRAME, i * FRAME):
            tracker.observe(stamp, None)
            assert tracker.plan(STOPPED, None, CRUISE) == (0, "yielding")
        assert tracker.empty == i
    tracker.observe(7 * FRAME, None)
    assert tracker.plan(STOPPED, None, CRUISE) == (CRUISE, "follow lane")
    assert tracker.resumes == 1


def test_planner_follows_returns_even_when_actor_truth_disagrees(tile, monkeypatch):
    tile.reset(traffic="lead")
    measured = tile.near
    assert measured > 20
    # Change the actor record without changing the captured cloud.
    tile.actors[0].update(x=31.0, y=tile.estimate.y, vx=0.0, vy=0.0)
    monkeypatch.delattr(tile, "traffic")
    tile.update_plan()
    assert tile.near == measured and tile.control().speed == CRUISE
    # Remove the actor and inject three nearby, elevated returns in the corridor.
    tile.actors = []
    points = np.array([[5.0, y, 0.9, 1.0] for y in (-0.2, 0.0, 0.2)], np.float32)
    tile.last_scan = Scan(FRAME, points)
    tile.scan_heights = tile.lidar.above_ground(tile.scan_pose, tile.last_scan)
    tile.update_plan()
    assert tile.near == pytest.approx(5.0, abs=0.1)
    assert tile.control().speed == 0 and tile.plan.reason == "yielding"
    # An independent segmented stream with no obstacle must leave raw history intact.
    empty = np.empty((0, 3), np.float32)
    tile.update_plan(segmented=(tile.scan_pose, empty, np.empty(0), FRAME))
    assert tile.control().speed == CRUISE
    tile.update_plan()
    assert tile.control().speed == 0


def test_empty_source_scan_is_not_clearance(tile):
    tile.reset(traffic="crossing")
    track = tile.gaps[False]
    track.holding = True
    track.stopped = True
    for i in range(10):
        tile.last_scan = Scan(i * FRAME, np.empty((0, 4), dtype=np.float32))
        tile.scan_heights = np.empty(0)
        tile.update_plan()
        assert tile.control().speed == 0
    assert track.holding and track.empty == 0 and track.resumes == 0


def test_traffic_off_requires_fresh_clear_scans_after_intervention(tile):
    tile.reset(traffic="off")
    clear = tile.last_scan.points
    obstacle = np.array([[4.0, y, 0.9, 1.0] for y in (-0.2, 0.0, 0.2)], np.float32)

    def scan(i, points):
        tile.last_scan = Scan(i * FRAME, points)
        tile.scan_heights = tile.lidar.above_ground(tile.scan_pose, tile.last_scan)
        tile.update_plan()

    scan(1, obstacle)
    assert tile.control().speed == 0 and tile.plan.reason == "obstacle"
    tile.control("manual", steer=0.5, throttle=0.5)
    for i in range(2, 6):
        scan(i, clear)
        assert tile.control().speed == 0
    scan(6, clear[:0])
    assert tile.control().speed == 0 and tile.plan.reason == "waiting for LiDAR"
    for i in range(7, 13):
        scan(i, clear)
        for _ in range(6):
            tile.update_plan()
            assert tile.control().speed == 0
    scan(13, clear)
    assert tile.control().speed == CRUISE and tile.plan.reason == "follow lane"
