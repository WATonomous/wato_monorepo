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
"""Record the simulated EVE bridge stream to a ROS 2 Jazzy MCAP bag.

This is an in-process sink. It never creates a ROS node, discovers topics or
subscribes to a graph. The isolated bridge supplies each message explicitly.
"""

from __future__ import annotations

from collections import Counter
from pathlib import Path
from threading import Lock


def _message_type(cls):
    from rosidl_runtime_py.utilities import get_message

    # Generated classes live in e.g. sensor_msgs.msg._point_cloud2.
    package, _, submodule = cls.__module__.partition(".")
    if submodule.partition(".")[0] != "msg":
        raise TypeError(f"Expected a ROS 2 message, got {cls}")
    name = f"{package}/msg/{cls.__name__}"
    if get_message(name) is not cls:
        raise TypeError(f"Unregistered ROS 2 message class for {name}")
    return name


class Recorder:
    """Write bridge messages using simulation timestamps into a new bag directory."""

    def __init__(self, out: Path):
        self.out = Path(out).resolve()
        self.counts = Counter()
        self.path: Path | None = None
        self._topics = {}
        self._lock = Lock()
        self._writer = None

    def __enter__(self):
        if self.out.exists():
            raise FileExistsError(f"Choose a fresh ROS bag directory: {self.out}")
        try:
            import rosbag2_py
            from rclpy.serialization import serialize_message
        except ImportError as exc:
            raise RuntimeError("Recording requires ROS 2 Jazzy with rosbag2_py and MCAP") from exc

        self.out.parent.mkdir(parents=True, exist_ok=True)
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(uri=str(self.out), storage_id="mcap"),
            rosbag2_py.ConverterOptions("cdr", "cdr"),
        )
        self._rosbag = rosbag2_py
        self._serialize = serialize_message
        self._writer = writer
        return self

    def write(self, topic: str, msg, stamp_ns: int):
        """Use simulation receive time for the bag clock. Preserve message headers verbatim."""
        if not topic.startswith("/") or topic == "/" or "//" in topic:
            raise ValueError(f"Expected an absolute ROS topic, got {topic!r}")
        if {"ground_truth", "groundtruth", "truth"}.intersection(topic.lower().split("/")):
            raise ValueError("The EVE recording excludes simulator truth")
        if type(stamp_ns) is not int or not 0 <= stamp_ns <= 2**63 - 1:
            raise ValueError("Expected nonnegative integer simulation nanoseconds")
        with self._lock:
            if self._writer is None:
                raise RuntimeError("Recording requires an open Recorder context")
            cls = type(msg)
            if topic not in self._topics:
                name = _message_type(cls)
                info = self._rosbag.TopicMetadata(
                    id=len(self._topics) + 1, name=topic, type=name, serialization_format="cdr"
                )
                if topic == "/tf_static":
                    # Preserve the latched transforms for late subscribers on ros2 bag play.
                    from rosbag2_py._storage import QoS

                    qos = QoS(1)
                    qos.transient_local()
                    info.offered_qos_profiles = [qos]
                # Jazzy resolves nested definitions via the sourced message packages.
                self._writer.create_topic(info)
                self._topics[topic] = (cls, name)
            elif self._topics[topic][0] is not cls:
                raise TypeError(f"Message type changed on {topic}")
            self._writer.write(topic, self._serialize(msg), stamp_ns)
            self.counts[topic] += 1

    def __exit__(self, exc_type, exc, traceback):
        with self._lock:
            writer, self._writer = self._writer, None
            writer.close()
        if exc_type is not None or not self.counts:
            return
        from mcap.reader import make_reader

        # A missing package can otherwise produce a bag with empty schemas.
        # Inspect the small summary without reading point-cloud payloads back.
        (self.path,) = self.out.glob("*.mcap")
        with self.path.open("rb") as stream:
            summary = make_reader(stream).get_summary()
        if summary is None:
            raise RuntimeError("Missing MCAP summary")
        verified = set()
        for channel in summary.channels.values():
            schema = summary.schemas.get(channel.schema_id)
            if (
                schema
                and schema.data
                and schema.encoding in ("ros2msg", "ros2idl")
                and channel.message_encoding == "cdr"
                and schema.name == self._topics[channel.topic][1]
            ):
                verified.add(channel.topic)
        missing = self.counts.keys() - verified
        if missing:
            raise RuntimeError(f"Missing ROS schemas for {sorted(missing)}")
