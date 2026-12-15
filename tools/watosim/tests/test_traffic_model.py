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
"""Synthetic inputs only. The local tracked-detections log is never required."""

import math
from types import SimpleNamespace as Item

import numpy as np
import pytest

from watosim.cli import run
from watosim.record import load_replay, write_json
from watosim.runtime import Options
from watosim.scenario import ProfileActor, Scenario
from watosim.traffic_model import GapModel, _pair_observations, evaluate, rollout, split_windows
from watosim.types import Body, Pose


def test_spacing_survives_ego_rotation_and_translation():
    def car(ident, distance, yaw):
        return Item(
            id=ident,
            bbox=Item(
                size=Item(x=4.4, y=1.8),
                center=Item(
                    position=Item(x=distance * math.cos(yaw) + 7, y=distance * math.sin(yaw) - 5),
                    orientation=Item(z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
                ),
            ),
            results=[Item(hypothesis=Item(class_id="0", score=0.8))],
        )

    for yaw in (0.0, -0.3, math.pi / 2, math.pi):
        pairs = dict(_pair_observations([car("a", 22, yaw), car("b", 10, yaw)]))
        assert pairs[("a", "b")] == pytest.approx((12, 0, 0.8))


def dataset():
    def rows(start, stop):
        return [(t, 16 + 0.3 * math.sin(t), 0, 0.6) for t in np.arange(start, stop, 0.05)]

    return split_windows(
        {
            ("a", "b"): rows(0, 30),
            ("b", "c"): rows(30, 40),  # shares a training ID
            ("d", "e"): rows(30, 40),
            ("x", "y"): rows(30, 31) + rows(32, 33),  # too short on both sides of gap
        },
        40,
    )


def test_split_and_conditional_sampling():
    train, test = dataset()
    assert max(w.time for w in train) + 1 < 30
    assert min(w.time for w in test) - 1 >= 30
    assert {w.pair for w in test} == {("d", "e")}
    assert np.all(np.diff([w.time for w in test]) > 2)
    model = GapModel(train)
    assert evaluate(model, train, test)["test_pairs"] == 1
    paths = [model.sample(test[0].history, np.random.default_rng(seed)) for seed in (4, 4, 5)]
    assert np.array_equal(paths[0], paths[1])
    assert not np.array_equal(paths[0], paths[2])


def test_speed_profile_integrates_and_holds():
    body = Body("car", "car", Pose(2, 3, math.pi / 2, 4.0), 4, 2, 1.5)
    actor = ProfileActor(body, 1, 5, ((0, 4), (2, 2)))
    assert actor.at(0).pose.speed == 0
    assert actor.at(2).pose.speed == 3
    assert actor.at(2).pose.y == pytest.approx(6.5)
    assert actor.at(4).pose.y == pytest.approx(11)
    assert actor.at(6).pose.y == pytest.approx(13)
    assert actor.at(6).pose.speed == 0
    with pytest.raises(ValueError, match="increasing"):
        ProfileActor(body, 1, 5, ((0, 4), (0, 8)))


def test_paired_follower_and_frozen_replay(tmp_path):
    train, _ = dataset()
    model = GapModel(train)
    braking, online = rollout(model, 37, "auto")
    constant, _ = rollout(model, 37, "constant")
    a = np.array(braking["actors"][-1]["speed_profile"])
    b = np.array(constant["actors"][-1]["speed_profile"])
    assert np.array_equal(a[:10], b[:10])
    assert a[:, 1].min() < b[:, 1].min() - 1
    assert np.diff(a[:, 1]).min() >= -0.8 - 1e-9
    assert np.diff(a[:, 1]).max() <= 0.5 + 1e-9
    case = tmp_path / "braking.json"
    write_json(case, braking)
    saved = run(Scenario.load(case), Options(), tmp_path / "episode")
    scene, _, commands = load_replay(tmp_path / "episode")
    replayed = run(scene, Options(), None, external=commands, policy="recorded")
    for key in ("motion_sha256", "lidar_sha256"):
        assert online[key] == saved[key] == replayed[key]
