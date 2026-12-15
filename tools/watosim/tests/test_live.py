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
"""Test Foxglove framing and controller handoff on ephemeral loopback ports."""

import json
import struct
import time

import pytest
from mcap_ros2._dynamic import generate_dynamic

from watosim.live import SERVICE, STATUS
from watosim.play import server


@pytest.fixture
def bridge(demo_tile):
    for name in ("foxglove", "websockets", "scipy", "embreex"):
        pytest.importorskip(name)
    from watosim.drive import TileDrive

    with server(TileDrive(demo_tile, traffic="junction"), 0, live_port=0) as http:
        yield http.live


def test_browser_cannot_replay_stale_controls(bridge):
    result = bridge.control({"action": "step"})
    with bridge.lock:
        assert result["tick"] == 1
        for epoch in (0, True, None):
            stale = bridge.browser({"epoch": epoch, "ticks": 10, "reset": True})
            assert stale["superseded"] and stale["tick"] == 1
        with pytest.raises(ValueError):
            bridge.browser({"epoch": 1, "ticks": 11})
        assert bridge.status()["owner"] == "foxglove"
        current = bridge.browser({"epoch": 1, "ticks": 2})
        assert current["tick"] == 3 and current["link"]["owner"] == "browser"
    assert bridge.control({"action": "status"})["epoch"] == 1
    for packet in (
        {"action": "scene", "scene": "../bad"},
        {"action": "step", "extra": 1},
        [],
        None,
    ):
        with pytest.raises(ValueError):
            bridge.control(packet)
    result = bridge.control({"action": "scene", "scene": "merge"})
    assert result["generation"] == 1 and not bridge.trace and result["tick"] == 0


def test_real_websocket(bridge):
    from websockets.sync.client import connect

    with connect(
        f"ws://127.0.0.1:{bridge.ws.port}",
        subprotocols=["foxglove.sdk.v1"],
        proxy=None,
        max_size=10**7,
    ) as ws:
        topics = {}
        service = None
        replies = []
        received = {}

        def read():
            nonlocal service
            msg = ws.recv(timeout=5)
            if isinstance(msg, str):
                packet = json.loads(msg)
                if packet["op"] == "advertise":
                    for channel in packet["channels"]:
                        topics[channel["id"]] = channel
                elif packet["op"] == "advertiseServices":
                    service = next(s["id"] for s in packet["services"] if s["name"] == SERVICE)
            elif msg[0] == 3:
                size = struct.unpack_from("<I", msg, 9)[0]
                replies.append(json.loads(msg[13 + size :]))
            elif msg[0] == 1:
                channel = topics[struct.unpack_from("<I", msg, 1)[0]]
                name = channel["topic"]
                if name not in received:
                    if channel["encoding"] == "cdr":
                        ros = channel["schemaName"]
                        received[name] = generate_dynamic(ros, channel["schema"])[ros](msg[13:])
                    else:
                        received[name] = json.loads(msg[13:])

        end = time.monotonic() + 12
        while not topics or service is None:
            assert time.monotonic() < end
            read()
        ws.send(
            json.dumps(
                {"op": "subscribe", "subscriptions": [{"id": i, "channelId": i} for i in topics]}
            )
        )
        while len(received) < len(topics):
            assert time.monotonic() < end, received.keys()
            read()
        assert received[STATUS]["tick"] == 0
        assert received["/lidar_cc/velodyne_points"].width > 0

        def call(action):
            number = len(replies) + 1
            ws.send(
                struct.pack("<BIII", 2, service, number, 4)
                + b"json"
                + json.dumps({"action": action}).encode()
            )
            while len(replies) < number:
                assert time.monotonic() < end
                read()
            return replies[-1]

        assert call("step")["tick"] == 1
        assert call("play")["running"]
        while bridge.status()["tick"] < 3:
            assert time.monotonic() < end
            read()
        assert not call("pause")["running"]
        assert call("reset")["tick"] == 0
