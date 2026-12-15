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
"""Exercise the bridge recording contract with and without a sourced ROS installation."""

import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from mcap.reader import make_reader
from mcap.writer import Writer
from mcap_ros2.decoder import DecoderFactory

from watosim.eve_capture import Recorder


@pytest.fixture
def ros(monkeypatch):
    # Exercise actual MCAP and CDR decoding while stubbing only the Jazzy bindings.
    state = SimpleNamespace(created=[], closed=False, schema=b"int32 data\n")
    state.message = type("Int32", (), {"__module__": "std_msgs.msg._int32"})

    class Bag:
        def open(self, options, converter):
            assert options.storage_id == "mcap" and converter == ("cdr", "cdr")
            directory = Path(options.uri)
            directory.mkdir()
            self.writer = Writer(str(directory / "eve_0.mcap"))
            self.writer.start(profile="ros2")
            self.channels = {}

        def create_topic(self, info):
            state.created.append(info)
            schema = self.writer.register_schema(info.type, "ros2msg", state.schema)
            self.channels[info.name] = self.writer.register_channel(
                info.name, info.serialization_format, schema
            )

        def write(self, topic, data, timestamp):
            self.writer.add_message(self.channels[topic], timestamp, data, timestamp)

        def close(self):
            self.writer.finish()
            state.closed = True

    modules = {
        "rosbag2_py": SimpleNamespace(
            SequentialWriter=Bag,
            StorageOptions=SimpleNamespace,
            ConverterOptions=lambda *args: args,
            TopicMetadata=SimpleNamespace,
        ),
        "rosidl_runtime_py.utilities": SimpleNamespace(
            get_message=lambda name: {"std_msgs/msg/Int32": state.message}[name]
        ),
        "rclpy.serialization": SimpleNamespace(
            serialize_message=lambda msg: struct.pack("<4si", b"\0\1\0\0", msg.data)
        ),
    }
    for key, module in modules.items():
        monkeypatch.setitem(sys.modules, key, module)
    return state


def test_simulated_stream_uses_sim_time_and_readable_schemas(ros, tmp_path):
    topic = "/watosim/sequence"
    msg = ros.message()
    stamp = 4_000_000_123
    with Recorder(tmp_path / "run" / "eve") as bag:
        assert not ros.created
        for tick in range(3):
            msg.data = tick
            bag.write(topic, msg, stamp + tick)
        assert bag.counts == {topic: 3}
        assert len(ros.created) == 1
        assert ros.created[0].type == "std_msgs/msg/Int32"
        with pytest.raises(TypeError, match="changed"):
            bag.write(topic, object(), stamp)
    assert ros.closed
    with bag.path.open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        records = list(reader.iter_decoded_messages())
    assert [r.message.log_time for r in records] == [stamp, stamp + 1, stamp + 2]
    assert [r.decoded_message.data for r in records] == [0, 1, 2]
    with pytest.raises(RuntimeError, match="open Recorder"):
        bag.write(topic, msg, stamp)
    with pytest.raises(FileExistsError), Recorder(bag.out):
        pytest.fail("An existing run must be preserved")


def test_invalid_input_and_exception_close_recorder(ros, tmp_path):
    with pytest.raises(InterruptedError), Recorder(tmp_path / "eve") as bag:
        for invalid in ("relative", "/ground_truth/actors", "/watosim/truth"):
            with pytest.raises(ValueError):
                bag.write(invalid, ros.message(), 0)
        for stamp in (-1, 0.25, 2**63):
            with pytest.raises(ValueError):
                bag.write("/sample", ros.message(), stamp)
        with pytest.raises(TypeError, match="ROS 2"):
            bag.write("/sample", object(), 0)
        assert not ros.created
        raise InterruptedError
    assert ros.closed


def test_rejects_unreadable_recordings(ros, tmp_path):
    ros.schema = b""
    msg = ros.message()
    msg.data = 2
    with (
        pytest.raises(RuntimeError, match="Missing ROS schemas"),
        Recorder(tmp_path / "eve") as bag,
    ):
        bag.write("/sample", msg, 0)


def test_jazzy_tf_and_clock_round_trip(tmp_path):
    pytest.importorskip("rosbag2_py", reason="Requires the sourced ROS 2 Jazzy graph")
    from geometry_msgs.msg import TransformStamped
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage

    tf = TransformStamped(child_frame_id="rear_axle")
    tf.header.frame_id = "base_footprint"
    clock = Clock()
    clock.clock.nanosec = 42
    with Recorder(tmp_path / "eve") as bag:
        bag.write("/tf_static", TFMessage(transforms=[tf]), 0)
        bag.write("/clock", clock, 42)
    assert (bag.out / "metadata.yaml").is_file()
    with bag.path.open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        frames, timestamp = reader.iter_decoded_messages()
    assert frames.schema.name == "tf2_msgs/msg/TFMessage"
    assert frames.decoded_message.transforms[0].child_frame_id == "rear_axle"
    assert timestamp.decoded_message.clock.nanosec == timestamp.message.log_time == 42
