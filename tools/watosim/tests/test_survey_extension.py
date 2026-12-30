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
"""Registration must preserve timing and detect mismatched windows."""

import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("scipy")
from scipy.spatial.transform import Rotation

from watosim.ring_scenes import SceneSet, trajectory, transform_path
from watosim.survey_extension import register


def _fixture(tmp_path):
    child, parent = tmp_path / "child", tmp_path / "parent"
    parent.mkdir()
    child.mkdir()
    points = np.zeros((121, 3))
    points[:, 0] = np.arange(len(points)) * 0.4
    r = Rotation.from_euler("ZY", [1.4, 0.017]).as_matrix()
    offset = np.array([9.0, 2.0, -0.3])
    world = (points * 1.02) @ r.T + offset
    np.savez(child / "path.npz", points=points, times=np.arange(121) * 0.05)
    np.savez(parent / "path.npz", points=world[40:], times=np.arange(81) * 0.05)
    return parent, child, points, world


def test_shared_sweep_transform(tmp_path):
    a, b, points, world = _fixture(tmp_path)
    fit = register(a, b, 2_000_000_000, 0)
    assert fit["shared"] == 81
    assert fit["held_out"] == 20
    assert fit["time_offset_s"] == -2
    assert fit["metres_per_unit"] == pytest.approx(1.02)
    np.testing.assert_allclose(
        transform_path(points * fit["metres_per_unit"], fit["tile_to_root"]), world, atol=1.0e-7
    )


def test_clock_or_holdout_mismatch_is_rejected(tmp_path):
    a, b, _, world = _fixture(tmp_path)
    with pytest.raises(ValueError, match="coincident"):
        register(a, b, 2_000_100_000, 0)
    world[-10:, 0] += 3
    np.savez(a / "path.npz", points=world[40:], times=np.arange(81) * 0.05)
    with pytest.raises(ValueError, match="Poor support"):
        register(a, b, 2_000_000_000, 0)


def test_stationary_overlap_is_rejected(tmp_path):
    a, b, _, world = _fixture(tmp_path)
    np.savez(a / "path.npz", points=np.zeros_like(world[40:]), times=np.arange(81) * 0.05)
    with pytest.raises(ValueError, match="motion"):
        register(a, b, 2_000_000_000, 0)


def test_all_extended_poses_have_visual_support():
    tile = Path(__file__).resolve().parents[1] / "ring-road"
    if not (tile / "terminal" / "scene.ply").exists():
        pytest.skip("Extended scene assets are distributed with the full project")
    scene = SceneSet(tile)
    _, views = trajectory(scene, 30)
    entries = json.loads((tile / "scenes.json").read_text())["scenes"]
    assert len(entries) >= 5
    seen = set()
    weights = np.zeros((len(views), len(entries)))
    for k, view in enumerate(views):
        for idx, weight in scene.blend(view):
            seen.add(idx)
            weights[k, idx] = weight
    assert len(seen) == len(entries)
    assert np.max(abs(np.diff(weights, axis=0))) < 0.08
    distances = np.linalg.norm(np.diff(np.array(views)[:, :3, 3], axis=0), axis=1)
    assert distances.sum() > 382.0 and distances.max() < 0.36


def test_survey_window_manifest():
    from watosim.survey import Survey

    tile = Path(__file__).resolve().parents[1] / "ring-road"
    if not (tile / "scenes.json").exists():
        pytest.skip("Bundled survey required")
    route = Survey(tile, None).track()
    assert abs(route["track_m"] - route["frames"][-1]["m"]) < 0.001
    for window in route["windows"]:
        n = sum(
            any(layer["tile"] == window["tile"] for layer in f["layers"]) for f in route["frames"]
        )
        assert window["frames"] == n > 0


def test_disjoint_clock_and_cloud_indices(tmp_path):
    from watosim.survey import Survey, strips

    main = tmp_path
    other = main / "west"
    other.mkdir()
    transform = np.eye(4)
    for idx, run in enumerate((main, other)):
        spec = {
            "version": 1,
            "scenes": [
                {"path": ".", "time_offset_s": 30 * idx, "tile_to_root": transform.tolist()}
            ],
        }
        if idx == 0:
            spec["strips"] = [{"path": "west", "label": "West"}]
        (run / "scenes.json").write_text(json.dumps(spec))
        p = np.zeros((50, 3))
        p[:, 0] = np.arange(50) * 0.4
        np.savez(run / "path.npz", points=p, times=np.arange(50) * 0.1)
    route = Survey(main, None).track()
    assert route["order"] == [0] and route["strips"][0]["order"] == [1]
    assert route["strips"][0]["frames"][0]["layers"][0]["tile"] == 1
    assert route["strips"][0]["seconds"] == pytest.approx(route["seconds"])
    (main / "scenes.json").write_text(
        json.dumps({"strips": [{"path": "../elsewhere", "label": "invalid"}]})
    )
    with pytest.raises(ValueError):
        list(strips(main))


def test_independent_camera_centres(tmp_path):
    from watosim.survey_extension import register_cameras

    t = np.arange(60) * 0.1
    poses = np.repeat(np.eye(4)[None], len(t), axis=0)
    poses[:, 0, 3] = t * 9
    np.savez(
        tmp_path / "observed", times=t, poses=poses, names=[f"images/nn/{i}.jpg" for i in range(60)]
    )
    poses[:, :3, 3] *= 1.015
    poses[:, :3, 3] += [2.0, 5.0, 3.0]
    np.savez(
        tmp_path / "ref",
        camera_ns=np.rint(t * 1.0e9).astype("int64"),
        names=[f"nn/{i}.jpg" for i in range(60)],
        camera_to_tile=poses,
        metadata=json.dumps({"sha256": "0" * 64}),
    )
    fit = register_cameras(tmp_path / "observed.npz", tmp_path / "ref.npz", 0)
    assert fit["metres_per_unit"] == pytest.approx(1.015)
    assert fit["centre_rmse_m"] < 1.0e-6
    assert fit["held_out"] == 12


def test_motion_fit_excludes_duplicate_overlap_exposures(tmp_path):
    from watosim.survey_extension import register_cameras

    stamp = np.arange(101) * 0.1
    poses = np.repeat(np.eye(4)[None], len(stamp), axis=0)
    poses[:, 0, 3] = stamp * 10
    # A rigid forward path with noisy orientation telemetry in the independent log.
    mount = Rotation.from_rotvec([0.195, 2.631, -0.935], degrees=True).as_matrix() @ np.array(
        [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
    )
    poses[:, :3, :3] = mount
    ref = poses.copy()
    ref[:, :3, :3] = Rotation.from_euler("Z", 30, degrees=True).as_matrix() @ mount
    ref[:, :3, 3] += [2.0, 5.0, 3.0]
    cache = tmp_path / "ref.npz"
    np.savez(
        cache,
        camera_ns=np.rint(stamp * 1.0e9).astype(np.int64),
        names=[f"nn/{n}.jpg" for n in range(101)],
        camera_to_tile=ref,
        metadata=json.dumps({"sha256": "d" * 64}),
    )
    for start, end in [(0, 62), (50, 101)]:
        np.savez(
            tmp_path / f"{start}.npz",
            poses=poses[start:end],
            times=stamp[start:end] - stamp[start],
            names=[f"images/nn/{n}.jpg" for n in range(start, end)],
        )
    overlap = {"time_offset_s": 5.0, "tile_to_root": np.eye(4).tolist(), "metres_per_unit": 1.0}
    with pytest.raises(ValueError, match="agreement"):
        register_cameras(tmp_path / "0.npz", cache, 0)
    result = register_cameras(
        tmp_path / "0.npz", cache, 0, motion_axes=True, continuation=(tmp_path / "50.npz", overlap)
    )
    assert (result["shared"], result["held_out"]) == (101, 21)
    assert result["logged_angle_p90_deg"] == pytest.approx(30)
    assert result["centre_rmse_m"] < 1e-6 and result["angle_p90_deg"] < 1e-4
    overlap["time_offset_s"] = 8
    with pytest.raises(ValueError, match="overlapping"):
        register_cameras(
            tmp_path / "0.npz",
            cache,
            0,
            motion_axes=True,
            continuation=(tmp_path / "50.npz", overlap),
        )


def test_lap_registration_leaves_survey_untouched(tmp_path):
    from watosim.survey_extension import lap_placements

    observed = np.eye(4)
    observed[:3, 3] = [-6, 8, 3]
    physical = np.eye(4)
    physical[:3, 3] = [3, 10, 1]
    row = {
        "path": ".",
        "time_offset_s": 0,
        "metres_per_unit": 1.03,
        "tile_to_root": observed.tolist(),
        "lap_registration": {"metres_per_unit": 0.98, "tile_to_root": physical.tolist()},
    }
    (tmp_path / "scenes.json").write_text(json.dumps({"version": 1, "scenes": [row]}))
    path = np.zeros((31, 3))
    path[:, 0] = np.arange(len(path)) * 0.5
    np.savez(tmp_path / "path.npz", points=path, times=np.arange(len(path)) * 0.05)
    scene = SceneSet(tmp_path)
    inverse, scale, world = next(lap_placements(tmp_path, scene))
    np.testing.assert_allclose(world, path * 0.98 + physical[:3, 3])
    np.testing.assert_allclose(transform_path(world, inverse) / scale, path, atol=1e-8)
    np.testing.assert_allclose(scene.tiles[0][3], path * 1.03 + observed[:3, 3])


def test_disjoint_support_is_never_interpolated():
    from watosim.survey_extension import _merge_intervals

    assert _merge_intervals([[70, 90], [20, 40], [35, 55], [40, 45]]) == [[20, 55], [70, 90]]
    with pytest.raises(ValueError, match="interval"):
        _merge_intervals([[10, 4]])


def test_reel_rejects_changed_cloud_and_stream(tmp_path):
    from watosim.survey_reel import clips, digest

    key = "bridge"
    folder = tmp_path / key
    folder.mkdir()
    (tmp_path / "scenes.json").write_text(
        json.dumps({"strips": [{"path": key, "label": "Bridge"}]})
    )
    (folder / "scenes.json").write_text(json.dumps({"scenes": [{"path": "."}]}))
    movie = tmp_path / "bridge.mp4"
    cloud = folder / "scene.ply"
    movie.write_bytes(b"movie")
    cloud.write_bytes(b"cloud")
    report = {
        "movie_sha256": digest(movie),
        "scene_sha256": [digest(cloud)],
        "frames": 2,
        "width": 1280,
        "height": 720,
        "fps": 30,
    }
    (tmp_path / "bridge.json").write_text(json.dumps(report))
    assert clips(tmp_path, tmp_path)[1] == 2
    movie.write_bytes(b"replaced")
    with pytest.raises(ValueError, match="Unverified"):
        clips(tmp_path, tmp_path)
    movie.write_bytes(b"movie")
    cloud.write_bytes(b"replaced")
    with pytest.raises(ValueError, match="Unverified"):
        clips(tmp_path, tmp_path)


def test_selected_video_restarts_frame_clock_and_preserves_direction(tmp_path):
    from watosim.survey_reel import clips, digest

    keys = ["east", "west", "bend"]
    records = [{"path": k, "label": k.title(), "direction": -1} for k in keys]
    (tmp_path / "scenes.json").write_text(json.dumps({"strips": records}))
    for k in keys:
        folder = tmp_path / k
        folder.mkdir()
        (folder / "scenes.json").write_text(json.dumps({"scenes": [{"path": "."}]}))
        if k == "east":
            continue
        movie = tmp_path / f"{k}.mp4"
        cloud = folder / "scene.ply"
        cloud.write_bytes(k.encode())
        movie.write_bytes(k.encode())
        report = {
            "movie_sha256": digest(movie),
            "scene_sha256": [digest(cloud)],
            "frames": len(k) + 2,
            "width": 1280,
            "height": 720,
            "fps": 30,
        }
        (tmp_path / f"{k}.json").write_text(json.dumps(report))
    rows, n = clips(tmp_path, tmp_path, sections=["bend", "west"])
    assert n == 12
    assert [(r["key"], r["direction"], r["first_frame"]) for r in rows] == [
        ("west", -1, 0),
        ("bend", -1, 6),
    ]
    for bad in (["west", "west"], ["missing"], [], ["main"]):
        with pytest.raises(ValueError, match="registered sections"):
            clips(tmp_path, tmp_path, sections=bad)


def test_coverage_counts_overlapping_lanes_once_without_reversing_camera(tmp_path, monkeypatch):
    from watosim.ring_network import RingNetwork
    from watosim.survey import Survey, directed_strips
    from watosim.survey_extension import coverage

    class Axis:
        length = 200.0

        def project(self, xy):
            return xy[:, 0], xy[:, 1]

    monkeypatch.setattr(RingNetwork, "load", staticmethod(lambda root: Axis()))
    strip = {"path": "reverse", "label": "Reverse", "direction": -1}
    for i, folder in enumerate((tmp_path, tmp_path / "reverse")):
        folder.mkdir(exist_ok=True)
        points = np.zeros((101, 3))
        points[:, 0] = np.linspace(80, 30, len(points)) if i else np.linspace(0, 50, len(points))
        np.savez(folder / "path.npz", points=points, times=np.arange(len(points)) * 0.05)
        spec = {
            "version": 1,
            "scenes": [{"path": ".", "time_offset_s": 0.0, "tile_to_root": np.eye(4).tolist()}],
        }
        if not i:
            spec["strips"] = [strip]
        (folder / "scenes.json").write_text(json.dumps(spec))
    report = coverage(tmp_path)
    assert report["intervals_m"] == [[0.0, 80.0]]
    assert report["station_fraction"] == pytest.approx(0.4)
    assert report["by_direction"]["decreasing"]["intervals_m"] == [[30.0, 80.0]]
    assert report["by_direction"]["increasing"]["station_span_m"] == pytest.approx(50.0)
    track = Survey(tmp_path, None).track()
    backwards = track["strips"][0]
    assert backwards["direction"] == -1 and track["direction"] == 1
    originals = backwards["frames"]
    assert originals[0]["layers"][0]["basis"][3][0] > originals[-1]["layers"][0]["basis"][3][0]
    assert originals[0]["layers"][0]["basis"][2][0] < -0.99
    strip["direction"] = 1
    (tmp_path / "scenes.json").write_text(json.dumps({**spec, "strips": [strip]}))
    with pytest.raises(ValueError, match="station range"):
        coverage(tmp_path)
    strip["direction"] = True
    (tmp_path / "scenes.json").write_text(json.dumps({"strips": [strip]}))
    with pytest.raises(ValueError, match="travel direction"):
        list(directed_strips(tmp_path))
