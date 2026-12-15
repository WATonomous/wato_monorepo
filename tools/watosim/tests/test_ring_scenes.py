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
"""Image-overlap alignment and metric scene composition, including seam behavior."""

import json

import numpy as np
import pytest

pytest.importorskip("scipy")
from watosim.reality_view import chase_pose
from watosim.ring_scenes import SceneSet, fit_pose_pairs, transform_path


def test_calibration_on_straight_and_curved_track():
    m = np.array(
        [[0.0, -1.0, 0.0, 13.0], [1.0, 0.0, 0.0, -0.4], [0.0, 0.0, 1.0, 0.5], [0.0, 0.0, 0.0, 1.0]]
    )
    for theta in (0.0, 0.3):
        local = np.stack(
            [
                chase_pose([x, theta * x * x * 0.01, 0], theta * x * 0.01, 1.0, 0.0, 1.95)
                for x in range(22)
            ]
        )
        truth = m @ local
        truth[0, 0, 3] += 0.5
        result, quality = fit_pose_pairs(local, truth)
        np.testing.assert_allclose(result, m, atol=1.0e-8)
        assert quality["centre_rmse_m"] == pytest.approx(0.5 / np.sqrt(quality["held_out"]))
        assert quality["angle_p90_deg"] < 0.001
    with pytest.raises(ValueError):
        fit_pose_pairs(local[:4], truth[:4])
    m[0, 1] = 1.0
    with pytest.raises(ValueError):
        transform_path(np.zeros((4, 3)), m)


def test_overlap_blends_alpha_and_metric_depth(tmp_path):
    class Layer:
        def __init__(self, path):
            self.first = path.parent.name == "first"

        def render(self, pose, k, w, h):
            # The transition midpoint at x=15 in root lies at x=5 in the second frame.
            assert pose[0, 3] == pytest.approx(15 if self.first else 5)
            return (
                np.ones((h, w, 3)) * (0.5 if self.first else 1.0),
                np.ones((h, w, 1)) * (0.5 if self.first else 1.0),
                np.ones((h, w)) * (6.0 if self.first else 9.0),
            )

    scenes = []
    for i, name in enumerate(("first", "next")):
        folder = tmp_path / name
        folder.mkdir()
        path = np.zeros((41, 3))
        path[:, 0] = np.arange(41) * 0.5
        np.savez(folder / "path.npz", points=path, times=np.arange(41) * 0.1)
        t = np.eye(4)
        t[0, 3] = 10 * i
        scenes.append({"path": name, "tile_to_root": t.tolist(), "time_offset_s": i * 2.0})
    (tmp_path / "scenes.json").write_text(json.dumps({"version": 1, "scenes": scenes}))
    net = SceneSet(tmp_path, Layer)
    m = chase_pose([15.0, 0.0, 0.0], 0.0, 0.0, 0.0, 1.95)
    assert net.blend(m) == [(0, 0.5), (1, 0.5)]
    rgb, alpha, z = net.render(m, np.eye(3), 13, 11)
    np.testing.assert_allclose(rgb, 0.75)
    np.testing.assert_allclose(alpha, 0.75)
    np.testing.assert_allclose(z, 8.0)
    with pytest.raises(ValueError):
        net.blend(chase_pose([15, 0, 0], np.pi, 0, 0, 2))
    with pytest.raises(ValueError):
        net.blend(chase_pose([78, 0, 0], 0, 0, 0, 2))


def test_chain_scale_translation_and_time():
    from watosim.ring_scenes import compose

    forward = np.eye(4)
    forward[:2, :2] = [[0, -1], [1, 0]]
    forward[0, 3] = 4
    root = {
        "path": "A",
        "time_offset_s": -8.0,
        "tile_to_root": forward.tolist(),
        "metres_per_unit": 1.02,
    }
    b = np.eye(4)
    b[:3, 3] = [1.0, 2.0, 3.0]
    child = {
        "path": "B",
        "time_offset_s": -5.5,
        "tile_to_root": b.tolist(),
        "metres_per_unit": 0.98,
    }
    combined = compose(root, child)
    assert combined["matched_to"] == "A" and combined["time_offset_s"] == -13.5
    assert combined["metres_per_unit"] == pytest.approx(0.9996)
    poses = np.linspace(0, 20, 21).reshape(-1, 3)
    a = transform_path(poses * 0.98, b)
    truth = transform_path(a * 1.02, forward)
    np.testing.assert_allclose(transform_path(poses * 0.9996, combined["tile_to_root"]), truth)


def test_join_consecutive_capture_and_reject_reset(tmp_path):
    from watosim.ring_join import join

    A = tmp_path / "original"
    B = tmp_path / "continuation"
    target = tmp_path / "joined"
    for i, folder in enumerate([A, B]):
        camera = folder / "images" / "nn"
        camera.mkdir(parents=True)
        (camera / "00001.jpg").write_bytes(b"jpeg")
        identity = np.eye(4)
        (folder / "capture.json").write_text(
            json.dumps(
                [
                    {
                        "name": "nn/00001.jpg",
                        "t": 0.01,
                        "body": identity.tolist(),
                        "c2w": identity.tolist(),
                    }
                ]
            )
        )
        identity[0, 3] = 0.4 * i
        (folder / "anchor.json").write_text(
            json.dumps({"ns": 12345678 + i * 200000000, "world_from_local": identity.tolist()})
        )
        poses = np.stack([np.eye(4), np.eye(4)])
        poses[1, 0, 3] = 0.2
        np.savez(
            folder / "lidar.npz",
            times=[0.0, 0.1],
            counts=[1, 1],
            poses=poses,
            points=[[0.0, 0.0, 0.0], [0.2, 0.0, 0.0]],
        )
    info = join(A, B, target)
    assert info["gap_s"] == pytest.approx(0.1) and info["sweeps"] == 4
    rows = json.loads((target / "capture.json").read_text())
    assert rows[1]["t"] == pytest.approx(0.21)
    assert rows[1]["body"][0][3] == pytest.approx(0.4)
    assert (target / "images" / rows[1]["name"]).is_file()
    with np.load(target / "lidar.npz") as data:
        np.testing.assert_allclose(data["points"][:, 0], [0, 0.2, 0.4, 0.6])
    reset = np.eye(4)
    reset[0, 3] = 50.0
    (B / "anchor.json").write_text(
        json.dumps({"ns": 212345678, "world_from_local": reset.tolist()})
    )
    with pytest.raises(ValueError, match="reset"):
        join(A, B, tmp_path / "invalid")
    assert not (tmp_path / "invalid").exists()


def test_bundled_observer_track_is_supported():
    from pathlib import Path

    from watosim.ring_scenes import trajectory

    tile = Path(__file__).resolve().parents[1] / "ring-road"
    if not (tile / "scenes.json").is_file():
        pytest.skip("The observer assets ship in the full archive")
    scene = SceneSet(tile)
    times, poses = trajectory(scene, 30)
    low = min(tile[-1][0] for tile in scene.tiles) + 0.50
    high = max(tile[-1][-1] for tile in scene.tiles) - 0.55
    assert len(times) == len(poses) == len(np.arange(low, high, 1 / 30))
    assert len(times) >= 1308
    assert np.allclose(np.diff(times), 1 / 30)
    assert all(len(scene.blend(m)) in (1, 2) for m in poses)
    assert all(path.is_file() for path, *_ in scene.tiles)
    yaw = np.unwrap(np.arctan2(np.array(poses)[:, 1, 2], np.array(poses)[:, 0, 2]))
    assert np.max(np.abs(np.diff(yaw))) < np.deg2rad(0.35)
