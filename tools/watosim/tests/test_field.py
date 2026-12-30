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
"""Contracts for measured windows, frozen forecasts and offline branch scoring."""

import numpy as np
import pytest

from watosim.field_data import _label, _past
from watosim.types import Pose


def test_no_future_or_stale_observations():
    stamps = [10, 20, 40]
    assert _past(stamps, 19, 10) == 10
    assert _past(stamps, 20, 0) == 20
    assert _past(stamps, 2, 10) is None
    assert _past(stamps, 32, 10) is None


def test_future_measurement_projected_into_query_frame():
    # Observed from 3 m ahead, looking left. Query looks straight from 1 m ahead.
    points = np.array([[1.2, -0.2, 0.5]])
    prior = Pose(10, 0, 0, 0)
    label = _label(points, Pose(13, 0, np.pi / 2, 0), prior, [1, 0, 0, 3])
    np.testing.assert_array_equal(np.argwhere(label), [[0, 20, 4]])
    np.testing.assert_array_equal(points, [[1.2, -0.2, 0.5]])


def test_source_guard_uses_full_interval():
    pytest.importorskip("torch")
    from watosim.field_model import split_check

    ns = np.arange(8)[:, None] * 200_000_000 + [0, 400_000_000, 1_600_000_000]
    d = {"train_ns": ns, "validation_ns": ns + 5_000_000_000, "test_ns": ns + 10_000_000_000}
    split_check(d)
    d["validation_ns"][0, 0] -= 1
    with pytest.raises(ValueError, match="guard"):
        split_check(d)
    d["validation_ns"] = ns[::-1]
    with pytest.raises(ValueError, match="monotonic"):
        split_check(d)


def test_field_responds_to_actions_and_rejects_invalid_checkpoint(tmp_path):
    torch = pytest.importorskip("torch")
    from watosim.branch_data import rollouts
    from watosim.field_model import load

    torch.set_num_threads(2)
    obs = torch.zeros(4, 27, 36, 72)
    obs[:, [0, 9, 18], 18, 24] = 1
    from watosim.branch_model import ActionForecast, save
    from watosim.field_model import FieldForecast

    model = tmp_path / "field.npz"
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(42)
        save(FieldForecast(ActionForecast()), model)
    net = load(model)
    with torch.inference_mode():
        u = torch.tensor(rollouts(6))
        logits, _ = net(obs, u)
        assert logits.shape == (4, 3, 3, 36, 72) and torch.isfinite(logits).all()
        assert (logits[0, 2] - logits[1, 2]).abs().max() > 0.01
        assert net.last_flow.shape == (4, 3, 2, 36, 72)
        assert net.last_flow.abs().max() <= 10.001
        with pytest.raises(ValueError, match="six-value"):
            net(obs, u[:, 0])
    with np.load(model) as source:
        weights = dict(source)
    weights["blend"][3] = np.nan
    np.savez(tmp_path / "bad.npz", **weights)
    with pytest.raises(ValueError, match="Non-finite"):
        load(tmp_path / "bad.npz")
