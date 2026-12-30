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
"""Optional local Foxglove transport for TileDrive. Never opens a ROS domain."""

from __future__ import annotations

import json
import queue
import secrets
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

from .conditions import WEATHER_PRESETS
from .drive_ros import messages
from .radar import Radar
from .ros import COMMAND_TOPIC, _definition, _header, _ros_type
from .tile_forecast import CELL
from .tile_traffic import MODES

SERVICE = "/watosim/control"
STATUS = "/watosim/state"
FORECAST = "/watosim/forecast_400ms"
CAMERA = "/camera_pano_nn/image_rect_compressed"
ACTIONS = ["play", "pause", "step", "reset", "scene", "status"]
REQUEST = {
    "type": "object",
    "properties": {
        "token": {"type": "string"},
        "action": {"type": "string", "enum": ACTIONS},
        "scene": {"type": "string", "enum": list(MODES)},
        "weather": {"type": "string", "enum": list(WEATHER_PRESETS)},
    },
    "required": ["action", "token"],
    "additionalProperties": False,
}
STATE = {
    "type": "object",
    "properties": {
        **{
            k: {"type": "string"}
            for k in ("scene", "reason", "owner", "end", "camera_error", "clock_error")
        },
        **{
            k: {"type": "number"}
            for k in (
                "speed_mps",
                "target_mps",
                "travel_m",
                "steering_rad",
                "lane_error_m",
                "rain",
                "twilight",
                "visibility_m",
                "exposure_ev",
            )
        },
        **{
            k: {"type": "integer"}
            for k in (
                "epoch",
                "tick",
                "generation",
                "actors",
                "contacts",
                "camera_frames",
                "camera_skipped",
            )
        },
        "running": {"type": "boolean"},
    },
}
TOPICS = {
    "/clock": "rosgraph_msgs/Clock",
    "/tf_static": "tf2_msgs/TFMessage",
    "/tf": "tf2_msgs/TFMessage",
    "/world_modeling/slam/odometry": "nav_msgs/Odometry",
    "/wheel/odometry": "nav_msgs/Odometry",
    "/novatel/oem7/imu/data": "sensor_msgs/Imu",
    "/novatel/oem7/fix": "sensor_msgs/NavSatFix",
    "/lidar_cc/velodyne_points": "sensor_msgs/PointCloud2",
    "/watosim/radar": "sensor_msgs/PointCloud2",
    COMMAND_TOPIC: "ackermann_msgs/AckermannDriveStamped",
}


def _schema(fg, name, fields):
    return fg.MessageSchema(
        encoding="json",
        schema=fg.Schema(name=name, encoding="jsonschema", data=json.dumps(fields).encode()),
    )


def _point_cloud(points, ns, frame_id, field):
    points = np.asarray(points, dtype="<f4")
    return {
        "header": _header(ns, frame_id),
        "height": 1,
        "width": len(points),
        "fields": [
            {"name": k, "offset": i * 4, "datatype": 7, "count": 1}
            for i, k in enumerate(("x", "y", "z", field))
        ],
        "point_step": 16,
        "row_step": points.nbytes,
        "data": points.tobytes(),
        "is_bigendian": False,
        "is_dense": True,
    }


def _forecast_cloud(sim, ns):
    """Render the existing 400 ms overlay in map coordinates at its capture stamp."""
    prediction = sim.forecast
    if prediction and prediction["time_ns"] == ns and prediction["cells"]:
        x, y, probability = np.asarray(prediction["cells"]).T
        # Place each 0.5 m cube on the local surface. Omit cells beyond the tile.
        z = sim.terrain.height(x, y) + CELL / 2
        points = np.column_stack((x, y, z, probability))
        points = points[np.isfinite(points).all(axis=1)]
    else:
        # Clear the previous capture during warm-up or gaps in scan history.
        points = np.empty((0, 4), dtype=np.float32)
    return _point_cloud(points, ns, "map", "probability")


class CameraWorker:
    """A single pending image, never block the clock waiting for an observer."""

    def __init__(self, bridge, mode):
        self.mode = mode
        self.bridge = bridge
        self.jobs = queue.Queue(maxsize=1)
        self.skipped = self.frames = 0
        self.error = ""
        self.last_image = None
        self.scheduled = None
        self.thread = threading.Thread(target=self._work, daemon=True)
        self.thread.start()

    def submit(self):
        b = self.bridge
        if self.error or not (
            b.channels[CAMERA].has_sinks() or b.channels["/camera_pano_nn/camera_info"].has_sinks()
        ):
            return
        key = (b.generation, b.sim.tick)
        if key == self.scheduled:
            if self.last_image and key == self.last_image[0]:
                for topic, name, msg, stamp in self.last_image[1]:
                    b.emit(topic, name, msg, stamp)
            return
        self.scheduled = key
        job = (b.generation, b.sim.state(), b.sim.frame())
        # The simulation lock serializes all producers. A consumer can only empty the queue.
        try:
            self.jobs.get_nowait()
            self.skipped += 1
        except queue.Empty:
            pass
        self.jobs.put_nowait(job)

    def _work(self):
        try:
            from .cpu_view import PreviewScene
            from .drive_render import Front

            b = self.bridge
            camera = None
            with tempfile.TemporaryDirectory() as tmp:
                while not b.stop_event.is_set():
                    try:
                        generation, state, frame = self.jobs.get(timeout=0.25)
                    except queue.Empty:
                        continue
                    if camera is None:
                        if self.mode == "synthesis":
                            from .synthesis import SynthesisFront

                            camera = SynthesisFront(Path(b.sim.tile), Path(tmp))
                        else:
                            camera = Front.__new__(Front)
                            camera.scene = PreviewScene(Path(b.sim.tile) / "scene.ply", Path(tmp))
                    frame.images["front"] = camera.frame(state)
                    with b.lock:
                        if generation != b.generation or b.stop_event.is_set():
                            continue
                        payload = [
                            (topic, name, msg, frame.time_ns)
                            for topic, name, msg in messages(b.sim, frame, False)
                            if topic.startswith("/camera_pano_nn/")
                        ]
                        self.last_image = ((generation, frame.tick), payload)
                        for args in payload:
                            b.emit(*args)
                        self.frames += 1
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"[:185]


class Live:
    """Serializes external controls and browser ticks under the same session lock."""

    def __init__(self, sim, trace, lock, port, camera=False):
        from mcap_ros2._dynamic import serialize_dynamic

        import foxglove as fg

        self.sim, self.trace, self.lock = sim, trace, lock
        self.ctx = fg.Context()
        self.stop_event = threading.Event()
        self.epoch = self.generation = 0
        self.owner = "browser"
        self.running = False
        self.clock_error = ""
        # The SDK accepts browser connections regardless of Origin. Never send
        # this value in WebSocket advertisements, telemetry or service replies.
        self.control_token = secrets.token_urlsafe(24)
        self.last_browser = 0.0
        self.radar = Radar(sim.seed)
        self.camera = None
        self.channels = {}
        self.encoders = {}
        topics = dict(TOPICS)
        if sim.forecast_enabled:
            topics[FORECAST] = "sensor_msgs/PointCloud2"
        if camera:
            topics[CAMERA] = "sensor_msgs/CompressedImage"
            topics["/camera_pano_nn/camera_info"] = "sensor_msgs/CameraInfo"
        for topic, name in topics.items():
            code = _definition(name)
            ros_type = _ros_type(name)
            schema = fg.Schema(name=ros_type, encoding="ros2msg", data=code.encode())
            self.channels[topic] = fg.Channel(
                topic, message_encoding="cdr", schema=schema, context=self.ctx
            )
            self.encoders[name] = serialize_dynamic(ros_type, code)[ros_type]
        self.info = fg.Channel(STATUS, schema=STATE, context=self.ctx)
        service = fg.Service(
            SERVICE,
            schema=fg.ServiceSchema(
                "watosim/Control",
                request=_schema(fg, "watosim/Request", REQUEST),
                response=_schema(fg, "watosim/State", STATE),
            ),
            handler=self._service,
        )
        self.ws = fg.start_server(
            name="WATOSim",
            host="127.0.0.1",
            port=port,
            context=self.ctx,
            capabilities=[fg.Capability.Services, fg.Capability.Time],
            services=[service],
            supported_encodings=["json"],
            message_backlog_size=32,
        )
        if camera:
            self.camera = CameraWorker(self, camera)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _service(self, req):
        if req.encoding != "json" or len(req.payload) > 512:
            raise ValueError("Expected a short JSON simulation control")
        packet = json.loads(req.payload)
        token = packet.pop("token", None) if isinstance(packet, dict) else None
        if not isinstance(token, str) or not secrets.compare_digest(
            token.encode(), self.control_token.encode()
        ):
            raise ValueError("Copy the control token from the WATOSim connection dialog")
        return json.dumps(self.control(packet), allow_nan=False).encode()

    def status(self):
        s = self.sim.state()
        return {
            "tick": s["tick"],
            "epoch": self.epoch,
            "generation": self.generation,
            "owner": self.owner,
            "running": self.running
            if self.owner == "foxglove"
            else time.monotonic() - self.last_browser < 0.32,
            "scene": s["traffic"],
            "speed_mps": s["speed"],
            "travel_m": s["travel"],
            "target_mps": s["target"],
            "lane_error_m": s["error"],
            "steering_rad": s["steering"],
            "actors": len(s["actors"]),
            "rain": s["environment"]["rain"],
            "twilight": s["environment"].get("twilight", 0.0),
            "visibility_m": s["environment"]["visibility"],
            "exposure_ev": s["environment"]["exposure"],
            "contacts": len(s["contacts"]),
            "reason": s["reason"],
            "end": s["ended"],
            "clock_error": self.clock_error,
            "camera_error": self.camera.error if self.camera else "",
            "camera_frames": self.camera.frames if self.camera else 0,
            "camera_skipped": self.camera.skipped if self.camera else 0,
        }

    def control(self, req):
        from .play import step

        if not isinstance(req, dict) or req.get("action") not in ACTIONS:
            raise ValueError("Unknown simulator action")
        action = req["action"]
        reset = {"reset": True}
        if action == "scene":
            if req.keys() - REQUEST["properties"].keys() or req.get("scene") not in MODES:
                raise ValueError("Select a built-in traffic scene")
            reset["traffic"] = req["scene"]
            if "weather" in req:
                if not isinstance(req["weather"], str) or req["weather"] not in WEATHER_PRESETS:
                    raise ValueError("Select a built-in weather preset")
                reset["environment"] = WEATHER_PRESETS[req["weather"]]
        elif set(req) != {"action"}:
            raise ValueError("Unexpected fields")
        with self.lock:
            if action != "status":
                if action in ("reset", "scene"):
                    step(self.sim, reset, self.trace)
                    self.new_run()
                elif self.clock_error and action in ("step", "play"):
                    raise ValueError("Reset the simulation after a clock error")
                self.epoch += 1
                self.owner = "foxglove"
                self.running = action == "play" and not self.sim.finished
                if action == "step":
                    self._advance(1)
                self.publish(True)
            return self.status()

    def new_run(self):
        self.clock_error = ""
        self.generation += 1
        self.ws.clear_session("watosim-" + str(self.generation))

    def browser(self, packet):
        from .play import snapshot, step

        if type(packet.get("epoch")) is not int or packet["epoch"] != self.epoch:
            state = snapshot(self.sim, True)
            state["superseded"] = True
        else:
            if self.clock_error and packet.get("ticks") and not packet.get("reset"):
                raise ValueError("Reset the simulation after a clock error")
            modifying = bool(packet.get("ticks") or packet.get("reset") or packet.get("takeover"))
            before = self.owner, self.running, self.last_browser
            if modifying:
                self.owner = "browser"
                self.running = False
                self.last_browser = time.monotonic() if packet.get("ticks") else 0.0
            try:
                state = step(self.sim, packet, self.trace, self.publish)
            except (TypeError, ValueError, RuntimeError):
                self.owner, self.running, self.last_browser = before
                raise
            if packet.get("reset"):
                self.new_run()
                self.publish(True)
        state["link"] = self.status()
        return state

    def emit(self, topic, name, msg, ns):
        channel = self.channels[topic]
        if channel.has_sinks():
            channel.log(self.encoders[name](msg), log_time=ns)

    def publish(self, initial=False):
        s = self.sim
        frame = s.frame()
        ns = frame.time_ns
        self.ws.broadcast_time(ns)
        if initial or frame.tick % 3 == 0:
            self.info.log(self.status(), log_time=ns)
        for topic, name, msg in messages(s, frame, initial or frame.tick % 60 == 0):
            self.emit(topic, name, msg, ns)
        self.emit(
            COMMAND_TOPIC,
            "ackermann_msgs/AckermannDriveStamped",
            {
                "header": _header(ns, "base_footprint"),
                "drive": {"speed": s.cmd.speed, "steering_angle": s.cmd.steer},
            },
            ns,
        )
        if frame.tick % 6 == 0 and self.channels["/watosim/radar"].has_sinks():
            points = self.radar.capture(frame.ego, frame.bodies, ns)
            self.emit(
                "/watosim/radar",
                "sensor_msgs/PointCloud2",
                _point_cloud(points, ns, "base_footprint", "radial_speed"),
                ns,
            )
        if frame.scan is not None and s.forecast_enabled and self.channels[FORECAST].has_sinks():
            capture = frame.scan.time_ns
            self.emit(FORECAST, "sensor_msgs/PointCloud2", _forecast_cloud(s, capture), capture)
        if self.camera and (initial or frame.tick % s.camera_period == 0):
            self.camera.submit()

    def _advance(self, n):
        from .play import step

        step(self.sim, {"ticks": n}, self.trace, self.publish)
        if self.sim.finished or (
            self.sim.plan.reason == "end of tile" and self.sim.vehicle.pose.speed < 0.05
        ):
            self.running = False

    def _run(self):
        heartbeat = last = time.monotonic()
        credit = 0.0
        while not self.stop_event.wait(0.006):
            now = time.monotonic()
            with self.lock:
                try:
                    if self.running:
                        credit = min(6.0, credit + 60 * (now - last))
                        if credit >= 1:
                            self._advance(int(credit))
                            credit -= int(credit)
                            heartbeat = now
                    else:
                        credit = 0.0
                        if now - heartbeat >= 0.5 and now - self.last_browser > 0.32:
                            heartbeat = now
                            if self.clock_error:
                                self.info.log(self.status(), log_time=self.sim.state()["time_ns"])
                            else:
                                self.publish(True)
                except Exception as exc:
                    # Keep the clock thread available for a reset. Do not retry
                    # a partially advanced tick or publish its sensor messages.
                    self.running = False
                    self.last_browser = 0.0
                    self.clock_error = f"{type(exc).__name__}: {exc}"[:185]
                    credit = 0.0
                    heartbeat = now
            last = now

    def close(self):
        self.stop_event.set()
        self.thread.join()
        if self.camera:
            self.camera.thread.join()
        self.ws.stop()
        for ch in [self.info, *self.channels.values()]:
            ch.close()
