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
"""Exercise the optional occupancy overlay through the loopback Foxglove transport."""

import json
import struct
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest
from mcap_ros2._dynamic import generate_dynamic

from watosim import live
from watosim.play import server
from watosim.terrain import Terrain
from watosim.tile_forecast import CELL, HORIZON_NS


def test_forecast_cloud_clears_stale_cells_and_omits_unsupported_terrain():
    terrain = Terrain([0, 0], 1.0, np.ones((3, 3)), np.ones((3, 3), dtype=int))
    sim = SimpleNamespace(terrain=terrain, forecast=None)
    assert live._forecast_cloud(sim, 0)["data"] == b""
    sim.forecast = {"time_ns": 0, "cells": [[1, 1, 0.75], [10, 1, 0.9]]}
    msg = live._forecast_cloud(sim, 0)
    assert msg["width"] == 1 and msg["is_dense"]
    assert np.frombuffer(msg["data"], dtype="<f4").tolist() == [1, 1, 1 + CELL / 2, 0.75]
    assert live._forecast_cloud(sim, 1)["width"] == 0
    sim.forecast["cells"] = []
    assert live._forecast_cloud(sim, 0)["row_step"] == 0


def test_forecast_channel_requires_forecast_mode(demo_tile):
    pytest.importorskip("foxglove")
    from watosim.drive import TileDrive

    with server(TileDrive(demo_tile), 0, live_port=0) as http:
        assert live.FORECAST not in http.live.channels


def _subscribe(ws):
    for _ in range(16):
        data = ws.recv(timeout=5)
        if isinstance(data, str) and (packet := json.loads(data))["op"] == "advertise":
            for channel in packet["channels"]:
                if channel["topic"] == live.FORECAST:
                    ros = channel["schemaName"]
                    assert ros == "sensor_msgs/msg/PointCloud2" and channel["encoding"] == "cdr"
                    subscriptions = [{"id": 7, "channelId": channel["id"]}]
                    ws.send(json.dumps({"op": "subscribe", "subscriptions": subscriptions}))
                    return generate_dynamic(ros, channel["schema"])[ros]
    pytest.fail("Forecast channel missing")


def _receive(ws, decode):
    for _ in range(128):
        data = ws.recv(timeout=5)
        if isinstance(data, bytes) and data[0] == 1:
            _, sub, stamp = struct.unpack_from("<BIQ", data)
            assert sub == 7
            cloud = decode(data[13:])
            assert cloud.header.frame_id == "map"
            assert stamp == cloud.header.stamp.sec * 10**9 + cloud.header.stamp.nanosec
            return stamp, cloud
    pytest.fail("No forecast message")


def test_live_forecast_matches_capture_and_browser_overlay(forecast_tile):
    pytest.importorskip("foxglove")
    pytest.importorskip("websockets")
    from websockets.sync.client import connect

    from watosim.drive import TileDrive

    sim = TileDrive(forecast_tile, forecast=True, traffic="dynamic")
    with server(sim, 0, live_port=0) as http:
        bridge = http.live
        with bridge.lock, patch.object(live, "_forecast_cloud") as convert:
            bridge.publish()
            convert.assert_not_called()

        with connect(
            f"ws://127.0.0.1:{bridge.ws.port}", subprotocols=["foxglove.sdk.v1"], proxy=None
        ) as ws:
            decode = _subscribe(ws)
            first, empty = _receive(ws, decode)
            assert first == 0 and empty.width == 0
            with (
                bridge.lock,
                patch.object(live, "_forecast_cloud", wraps=live._forecast_cloud) as convert,
            ):
                # Advance one tick beyond the first valid forecast. Only scans
                # should trigger conversion, including during warm-up.
                for ticks in (10, 10, 5):
                    bridge.browser({"epoch": bridge.epoch, "ticks": ticks})
                assert convert.call_count == 25 // sim.scan_period
                prediction = sim.forecast
            assert prediction["time_ns"] == HORIZON_NS
            for _ in range(10):
                stamp, cloud = _receive(ws, decode)
                if stamp == HORIZON_NS:
                    break
                assert stamp < HORIZON_NS and cloud.width == 0
            assert stamp == HORIZON_NS
            assert [field.name for field in cloud.fields] == ["x", "y", "z", "probability"]
            assert cloud.point_step == 16 and cloud.row_step == 16 * cloud.width
            assert cloud.width == len(prediction["cells"]) > 0
            points = np.frombuffer(bytes(cloud.data), dtype="<f4").reshape(-1, 4)
            np.testing.assert_allclose(points[:, [0, 1, 3]], prediction["cells"], atol=1e-5)
            ground = sim.terrain.height(points[:, 0], points[:, 1])
            np.testing.assert_allclose(points[:, 2], ground + CELL / 2, atol=1e-5)
