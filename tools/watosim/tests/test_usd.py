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
"""Exchange and playback contract for the optional OpenUSD scene."""

import json
import math
from dataclasses import asdict

import numpy as np
import pytest

from watosim.render import VIEWS, CameraRig
from watosim.scenario import Scenario
from watosim.types import Body, Pose
from watosim.usd_scene import EGO_PATH, actor_path, build_stage, camera_path, set_poses

Usd = pytest.importorskip("pxr.Usd")
UsdGeom = pytest.importorskip("pxr.UsdGeom")
UsdShade = pytest.importorskip("pxr.UsdShade")


@pytest.fixture(scope="module")
def ring(tmp_path_factory):
    path = tmp_path_factory.mktemp("usd") / "ring.usdc"
    scenario = Scenario.load("ringroad-crossing")
    build_stage(scenario, path)
    return scenario, Usd.Stage.Open(str(path))


def test_ring_road_roundtrip_and_topology(ring):
    scenario, stage = ring
    world = stage.GetDefaultPrim()
    assert world.GetPath() == "/World"
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1
    assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z
    assert stage.GetFramesPerSecond() == stage.GetTimeCodesPerSecond() == 60
    assert tuple(world.GetAttribute("watosim:originXY").Get()) == scenario.origin
    assert world.GetAttribute("watosim:scenario").Get() == scenario.name
    assert stage.GetPrimAtPath("/World/Environment/Sky").GetTypeName() == "DomeLight"
    assert stage.GetPrimAtPath("/World/Environment/Sun").GetTypeName() == "DistantLight"
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        points = np.asarray(mesh.GetPointsAttr().Get())
        ok, message = UsdGeom.Mesh.ValidateTopology(
            mesh.GetFaceVertexIndicesAttr().Get(), mesh.GetFaceVertexCountsAttr().Get(), len(points)
        )
        assert ok, message
        assert np.isfinite(points).all()
        np.testing.assert_array_equal(mesh.GetExtentAttr().Get(), [points.min(0), points.max(0)])
        assert mesh.GetSubdivisionSchemeAttr().Get() == UsdGeom.Tokens.none
        material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        assert material.ComputeSurfaceSource()[0].GetIdAttr().Get() == "UsdPreviewSurface"

    def vertices(name):
        return np.asarray(
            UsdGeom.Mesh.Get(stage, "/World/Environment/" + name).GetPointsAttr().Get()
        )

    road = vertices("Road/Asphalt").reshape(-1, 4, 3)
    assert len(road) == len(scenario.route.xy) - 1
    np.testing.assert_allclose(road[0, [0, 3]], road[-1, [1, 2]])
    # Quad order is right start, right end, left end, left start.
    axis = (5.55 * road[:, 0, :2] + 4.65 * road[:, 3, :2]) / 10.2
    np.testing.assert_allclose(axis, scenario.route.xy[:-1], atol=1e-4)
    assert np.all(np.cross(road[:, 1] - road[:, 0], road[:, 2] - road[:, 0])[:, 2] > 0)
    assert vertices("Road/YellowLine")[:, 2].min() > 0
    assert vertices("Road/WhiteLine")[:, 2].min() > 0
    # Guard against props on top of the tight return at the end of the loop.
    for prop in ("Verge/Trunks", "Verge/Lamps", "Road/Curb"):
        points = vertices(prop)
        for x, y, _ in points[points[:, 2] < 0]:
            assert abs(scenario.route.project(x, y)[1]) > 4.0


def test_camera_optical_transforms_and_intrinsics(ring):
    scenario, stage = ring
    rig = CameraRig(width=640, height=360)
    cache = UsdGeom.XformCache()
    c, s = math.cos(scenario.ego.yaw), math.sin(scenario.ego.yaw)
    world_body = np.array(
        [[c, -s, 0, scenario.ego.x], [s, c, 0, scenario.ego.y], [0, 0, 1, 0], [0, 0, 0, 1]]
    )
    for view in (*VIEWS, "chase"):
        cal = rig.calibration(view)
        camera = UsdGeom.Camera.Get(stage, camera_path(view))
        assert camera.GetProjectionAttr().Get() == UsdGeom.Tokens.perspective
        assert camera.GetFStopAttr().Get() == 0
        w, h = camera.GetPrim().GetAttribute("watosim:resolution").Get()
        f = camera.GetFocalLengthAttr().Get()
        fx = w * f / camera.GetHorizontalApertureAttr().Get()
        fy = h * f / camera.GetVerticalApertureAttr().Get()
        np.testing.assert_allclose(
            [[fx, 0, (w - 1) / 2], [0, fy, (h - 1) / 2], [0, 0, 1]], cal["K"], rtol=1e-6
        )
        usd_pose = np.asarray(cache.GetLocalToWorldTransform(camera.GetPrim())).T
        optical = usd_pose @ np.diag([1, -1, -1, 1])
        np.testing.assert_allclose(optical, world_body @ cal["T_body_from_camera"], atol=1e-10)
    with pytest.raises(ValueError):
        camera_path("missing")


def test_update_and_lifecycle():
    scenario = Scenario.load("crossing")
    stage = build_stage(scenario)
    ego = Pose(3.0, 4.0, math.pi / 2)
    bike = actor_path("bike")
    assert stage.GetPrimAtPath(bike + "/Model/BikeFrame")
    assert stage.GetPrimAtPath(bike + "/Model/Helmet")
    assert stage.GetPrimAtPath(actor_path("parked") + "/Model/VanPaint")
    tires = np.asarray(UsdGeom.Mesh.Get(stage, bike + "/Model/Tires").GetPointsAttr().Get())
    assert len(tires) > 100 and np.min(abs(tires[:, 0])) > 0.2
    assert abs(tires[:, 2].min()) < 1e-6
    person = Body("walk/1.0", "pedestrian", Pose(9, 1, 0), 0.6, 0.6, 1.74)
    path = actor_path(person.id)
    assert path != actor_path(path.rsplit("/", 1)[-1])
    set_poses(stage, ego, (person,))
    assert stage.GetPrimAtPath(path + "/Model/Shoes")
    assert stage.GetPrimAtPath(path).GetAttribute("watosim:id").Get() == person.id
    assert stage.GetPrimAtPath(bike).GetAttribute("visibility").Get() == "invisible"
    matrix = UsdGeom.XformCache().GetLocalToWorldTransform(
        stage.GetPrimAtPath(camera_path("front"))
    )
    np.testing.assert_allclose(matrix.ExtractTranslation(), (3.0, 4.85, 1.8))
    set_poses(stage, ego, tuple(a.at(2.0) for a in scenario.actors))
    assert stage.GetPrimAtPath(path).GetAttribute("visibility").Get() == "invisible"
    assert stage.GetPrimAtPath(bike).GetAttribute("visibility").Get() == "inherited"
    with pytest.raises(ValueError, match="Duplicate"):
        set_poses(stage, ego, (person, person))


def test_trace_playback(tmp_path):
    scenario = Scenario.load("crossing")
    poses = [Pose(0, 1, 3.12), Pose(1, 2, -3.12), Pose(2, 3, -3.1)]
    rows = [
        json.dumps({"tick": i, "pose": asdict(p), "actors": {} if i == 1 else {"bike": asdict(p)}})
        for i, p in enumerate(poses)
    ]
    trace = tmp_path / "trace.jsonl"
    trace.write_text("\n".join(rows))
    out = tmp_path / "playback.usda"
    build_stage(scenario, out, trace=tmp_path)
    stage = Usd.Stage.Open(str(out))
    assert (stage.GetStartTimeCode(), stage.GetEndTimeCode()) == (0, 2)
    ego = stage.GetPrimAtPath(EGO_PATH)
    assert ego.GetAttribute("xformOp:translate").GetTimeSamples() == [0.0, 1.0, 2.0]
    np.testing.assert_allclose(ego.GetAttribute("xformOp:translate").Get(0.5), (0.5, 1.5, 0))
    assert ego.GetAttribute("xformOp:rotateZ").Get(0.5) == pytest.approx(180)
    vis = stage.GetPrimAtPath(actor_path("bike")).GetAttribute("visibility")
    assert [vis.Get(i) for i in range(3)] == ["inherited", "invisible", "inherited"]
    trace.write_text(rows[0] + "\n" + rows[2])
    with pytest.raises(ValueError, match="contiguous"):
        build_stage(scenario, trace=trace)
