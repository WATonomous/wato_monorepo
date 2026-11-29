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

"""ROS operator client. Closing this process has no effect on execution authority."""

import math
import sys
import time
import uuid

import rclpy
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from behaviour_msgs.msg import MissionEvent, MissionState
from behaviour_msgs.srv import MissionCommand

PHASES = (
    "Standby",
    "PreparingRoute",
    "RouteReady",
    "Navigating",
    "Rerouting",
    "Stopping",
    "Stopped",
    "GoalReached",
)


def pose_text(point):
    return f"({point.x:.2f}, {point.y:.2f}, {point.z:.2f})"


class RouteView(QtWidgets.QGraphicsView):
    goal_selected = QtCore.pyqtSignal(float, float)

    def __init__(self):
        super().__init__()
        self.setScene(QtWidgets.QGraphicsScene(self))
        self.setBackgroundBrush(QtGui.QColor("#f2f4f7"))
        self.setRenderHint(QtGui.QPainter.Antialiasing)
        self.setMinimumSize(480, 280)
        self.setToolTip("Click to copy map coordinates into the goal input")

    def mousePressEvent(self, event):
        if event.button() == QtCore.Qt.LeftButton:
            point = self.mapToScene(event.pos())
            self.goal_selected.emit(point.x(), -point.y())
        super().mousePressEvent(event)

    def show_state(self, state):
        scene = self.scene()
        scene.clear()
        for points, colour, dashed in (
            (state.committed_path, "#1765ad", False),
            (state.candidate_path, "#d07800", True),
            (state.decision.stop_line, "#c32929", False),
        ):
            if not points:
                continue
            line = QtGui.QPainterPath(QtCore.QPointF(points[0].x, -points[0].y))
            for point in points[1:]:
                line.lineTo(point.x, -point.y)
            pen = QtGui.QPen(QtGui.QColor(colour), 3)
            pen.setCosmetic(True)
            if dashed:
                pen.setStyle(QtCore.Qt.DashLine)
            scene.addPath(line, pen)
        if state.ego.header.frame_id:
            p = state.ego.pose.position
            ego_pen = QtGui.QPen(QtGui.QColor("#153f32"), 1)
            ego_pen.setCosmetic(True)
            scene.addEllipse(
                p.x - 0.7,
                -p.y - 0.7,
                1.4,
                1.4,
                pen=ego_pen,
                brush=QtGui.QBrush(QtGui.QColor("#153f32")),
            )
        if state.has_pending_goal or state.has_destination:
            p = state.pending_goal if state.has_pending_goal else state.destination
            pen = QtGui.QPen(QtGui.QColor("#9a4600"), 2)
            pen.setCosmetic(True)
            scene.addLine(p.x - 1, -p.y - 1, p.x + 1, -p.y + 1, pen)
            scene.addLine(p.x - 1, -p.y + 1, p.x + 1, -p.y - 1, pen)
        bounds = scene.itemsBoundingRect()
        if bounds.isEmpty():
            bounds = QtCore.QRectF(-20, -20, 40, 40)
        scene.setSceneRect(bounds.adjusted(-5, -5, 5, 5))
        self.fitInView(scene.sceneRect(), QtCore.Qt.KeepAspectRatio)


class OperatorWindow(QtWidgets.QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.state = None
        self.last_received = 0.0
        self.pending = {}
        self.setWindowTitle("EVE operator")
        self.resize(1120, 820)
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QVBoxLayout(central)
        title = QtWidgets.QLabel("EVE · Mission operator")
        title.setStyleSheet("font-size: 24px; font-weight: bold; padding: 6px")
        layout.addWidget(title)
        self.connection = QtWidgets.QLabel("Waiting for authoritative backend state")
        layout.addWidget(self.connection)
        self.mission = QtWidgets.QLabel("Mission: waiting")
        self.mission.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.mission.setWordWrap(True)
        layout.addWidget(self.mission)
        self.map = RouteView()
        self.map.goal_selected.connect(self.select_goal)
        layout.addWidget(self.map, 2)
        layout.addWidget(
            QtWidgets.QLabel(
                "Solid blue: committed route    Dashed amber: candidate    Red: selected stop line"
            )
        )
        inputs = QtWidgets.QHBoxLayout()
        self.x = QtWidgets.QDoubleSpinBox()
        self.y = QtWidgets.QDoubleSpinBox()
        self.z = QtWidgets.QDoubleSpinBox()
        for label, entry in (("Goal x", self.x), ("y", self.y), ("z", self.z)):
            entry.setRange(-1e7, 1e7)
            entry.setDecimals(2)
            inputs.addWidget(QtWidgets.QLabel(label))
            inputs.addWidget(entry)
        self.frame = QtWidgets.QLineEdit("map")
        inputs.addWidget(QtWidgets.QLabel("Frame"))
        inputs.addWidget(self.frame)
        layout.addLayout(inputs)
        actions = QtWidgets.QHBoxLayout()
        self.buttons = {}
        for text, command in (
            ("Submit Goal", MissionCommand.Request.SUBMIT_GOAL),
            ("Confirm displayed candidate", MissionCommand.Request.CONFIRM),
            ("Cancel Preview", MissionCommand.Request.CANCEL_PREVIEW),
            ("Stop", MissionCommand.Request.STOP),
            ("Cancel Active Route", MissionCommand.Request.CANCEL_ACTIVE_ROUTE),
            ("Reset", MissionCommand.Request.RESET),
        ):
            button = QtWidgets.QPushButton(text)
            button.clicked.connect(
                lambda checked=False, value=command: self.send_command(value)
            )
            self.buttons[command] = button
            actions.addWidget(button)
        self.buttons[MissionCommand.Request.STOP].setStyleSheet(
            "background: #b72c2c; color: white; font-weight: bold"
        )
        layout.addLayout(actions)
        self.command = QtWidgets.QLabel("No command sent")
        self.command.setWordWrap(True)
        layout.addWidget(self.command)
        self.decision = QtWidgets.QLabel("Current decision: waiting for evidence")
        self.decision.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.decision.setWordWrap(True)
        layout.addWidget(self.decision)
        self.evidence_group = QtWidgets.QGroupBox("Signal evidence details")
        self.evidence_group.setCheckable(True)
        self.evidence_group.setChecked(False)
        self.evidence_details = QtWidgets.QPlainTextEdit()
        self.evidence_details.setReadOnly(True)
        self.evidence_details.setMaximumHeight(120)
        self.evidence_details.setVisible(False)
        self.evidence_group.toggled.connect(self.evidence_details.setVisible)
        details_layout = QtWidgets.QVBoxLayout(self.evidence_group)
        details_layout.addWidget(self.evidence_details)
        layout.addWidget(self.evidence_group)
        self.history = QtWidgets.QPlainTextEdit()
        self.history.setReadOnly(True)
        self.history.setMaximumBlockCount(200)
        layout.addWidget(QtWidgets.QLabel("Event history"))
        layout.addWidget(self.history, 1)
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.state_sub = node.create_subscription(
            MissionState, "/behaviour/state", self.receive_state, qos
        )
        qos_events = QoSProfile(
            depth=200,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.event_sub = node.create_subscription(
            MissionEvent, "/behaviour/events", self.receive_event, qos_events
        )
        self.client = node.create_client(MissionCommand, "/behaviour/command")
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(50)
        self.update_buttons()

    def select_goal(self, x, y):
        self.x.setValue(x)
        self.y.setValue(y)

    def receive_state(self, state):
        self.state = state
        self.last_received = time.monotonic()
        phase = PHASES[state.phase] if state.phase < len(PHASES) else "Unknown"
        destination = pose_text(state.destination) if state.has_destination else "none"
        pending = pose_text(state.pending_goal) if state.has_pending_goal else "none"
        self.mission.setText(
            f"Mission: {phase} · Action: {state.action} · {state.reason}\n"
            f"Destination: {destination} · Pending goal: {pending}\n"
            f"Candidate: {state.candidate_id or 'none'} · Committed route revision: {state.route_revision}"
        )
        if state.command_id:
            status = (
                "completed"
                if state.command_completed
                else "accepted; awaiting effect"
                if state.command_accepted
                else "rejected"
            )
            self.command.setText(
                f"Command {state.command_id}: {status} · {state.command_reason}"
            )
        decision = state.decision
        stamps = (
            ", ".join(
                f"{stamp.sec}.{stamp.nanosec:09d}"
                for stamp in decision.observation_stamps
            )
            or "missing"
        )
        associations = []
        for evidence in sorted(
            decision.signal_observations, key=lambda value: not value.governing
        ):
            if not evidence.governing and evidence.association_status == 1:
                continue
            transform = evidence.source_to_map
            point = transform.transform.translation
            associations.append(
                f"{evidence.detection_id}: way {evidence.way_id} / group {evidence.regulatory_id} "
                f"({evidence.colour}, association {evidence.association_status}, {evidence.distance_m:.2f} m); "
                f"TF {evidence.source_header.frame_id} → {transform.header.frame_id or 'unavailable'} "
                f"at {evidence.source_header.stamp.sec}.{evidence.source_header.stamp.nanosec:09d} "
                f"translation ({point.x:.2f}, {point.y:.2f}, {point.z:.2f}); "
                f"candidates {evidence.candidate_way_id}/{evidence.competing_way_id}"
            )
        association_text = (
            "\n".join(associations[:4]) or "No governing association evidence"
        )
        evidence_scroll = self.evidence_details.verticalScrollBar().value()
        self.evidence_details.setPlainText(association_text)
        self.evidence_details.verticalScrollBar().setValue(evidence_scroll)
        signal_control = decision.control_kind == decision.CONTROL_SIGNAL
        self.evidence_group.setVisible(signal_control)
        source_text = f" · source stamps {stamps}" if signal_control else ""
        signal_text = (
            f"Signals: {', '.join(decision.detection_ids) or 'missing'} · "
            f"colours {', '.join(decision.observed_colours) or 'missing'}"
            if signal_control
            else "Mapped rule: "
            + {decision.CONTROL_STOP: "Stop sign", decision.CONTROL_YIELD: "Yield"}.get(
                decision.control_kind, "None selected"
            )
        )
        self.decision.setText(
            f"Current decision: {decision.action or state.action}\n"
            f"Why: {decision.explanation or state.reason}\n"
            f"Evidence: group {decision.regulatory_id} · approach {decision.approach_lanelet_id} · "
            f"movement {decision.movement_lanelet_id} · line {decision.stop_line_id} · "
            f"{decision.signed_distance_m:.1f} m ahead{source_text}\n"
            f"{signal_text} · "
            f"evidence {'valid' if decision.evidence_valid else 'unverified or missing'}\n"
            f"Occupancy source: {decision.occupancy_stamp.sec}.{decision.occupancy_stamp.nanosec:09d} · "
            f"blockers {', '.join(decision.blocker_ids) or 'none reported'} · stop dwell {decision.stop_dwell_s:.1f} s\n"
            f"Constraint {decision.constraint_generation}: {'applied at consumer' if decision.constraint_applied else 'pending or held by execution guard'}\n"
            f"Planner: {decision.planning_reason or 'missing'} · execution: {decision.execution_reason or 'missing'}\n"
            f"Waiting for: {decision.waiting_for or 'backend decision'}"
        )
        self.map.show_state(state)
        self.update_buttons()

    def receive_event(self, event):
        phase = PHASES[event.phase] if event.phase < len(PHASES) else "Unknown"
        self.history.appendPlainText(
            f"{event.header.stamp.sec}.{event.header.stamp.nanosec:09d} · {phase} · {event.reason} · "
            f"group {event.decision.regulatory_id} line {event.decision.stop_line_id} · {event.command_id}"
        )

    def is_fresh(self):
        if self.state is None or time.monotonic() - self.last_received > 1.5:
            return False
        source = (
            self.state.header.stamp.sec * 1_000_000_000
            + self.state.header.stamp.nanosec
        )
        age = self.node.get_clock().now().nanoseconds - source
        return source > 0 and 0 <= age <= 2_000_000_000

    def update_buttons(self):
        fresh = self.is_fresh()
        state = self.state
        self.connection.setText(
            "Connected · authoritative state is fresh"
            if fresh
            else "STALE / DISCONNECTED · commands need fresh backend state"
        )
        for command, button in self.buttons.items():
            button.setEnabled(command == MissionCommand.Request.STOP or fresh)
        if not fresh:
            return
        self.buttons[MissionCommand.Request.CONFIRM].setEnabled(
            state.phase == MissionState.ROUTE_READY
            and bool(state.candidate_id)
            and not state.commit_pending
        )
        self.buttons[MissionCommand.Request.RESET].setEnabled(
            state.phase in (MissionState.STOPPED, MissionState.GOAL_REACHED)
        )
        self.buttons[MissionCommand.Request.SUBMIT_GOAL].setEnabled(
            state.phase
            in (
                MissionState.STANDBY,
                MissionState.PREPARING_ROUTE,
                MissionState.ROUTE_READY,
                MissionState.NAVIGATING,
                MissionState.REROUTING,
            )
            and not state.commit_pending
        )
        self.buttons[MissionCommand.Request.CANCEL_PREVIEW].setEnabled(
            state.phase
            in (
                MissionState.PREPARING_ROUTE,
                MissionState.ROUTE_READY,
                MissionState.REROUTING,
            )
            and not state.commit_pending
        )
        self.buttons[MissionCommand.Request.CANCEL_ACTIVE_ROUTE].setEnabled(
            state.has_destination
            and state.phase in (MissionState.NAVIGATING, MissionState.REROUTING)
        )

    def send_command(self, command):
        if command != MissionCommand.Request.STOP and not self.is_fresh():
            self.command.setText("Command rejected locally: backend state is stale")
            return
        if not self.client.service_is_ready():
            self.command.setText(
                "Command not submitted: backend service is unavailable"
            )
            return
        request = MissionCommand.Request()
        request.command_id = str(uuid.uuid4())
        request.command = command
        if self.state is not None:
            request.session = self.state.session
            request.epoch = self.state.epoch
            request.candidate_id = self.state.candidate_id
            request.observed_state_stamp = self.state.header.stamp
        request.goal.header.frame_id = self.frame.text().strip()
        request.goal.point.x, request.goal.point.y, request.goal.point.z = (
            self.x.value(),
            self.y.value(),
            self.z.value(),
        )
        if not all(
            math.isfinite(value)
            for value in (
                request.goal.point.x,
                request.goal.point.y,
                request.goal.point.z,
            )
        ):
            return
        future = self.client.call_async(request)
        self.pending[request.command_id] = future
        self.command.setText(
            f"Command {request.command_id}: submitted; awaiting acceptance"
        )

    def poll(self):
        for _ in range(10):
            rclpy.spin_once(self.node, timeout_sec=0)
        for command_id, future in list(self.pending.items()):
            if future.done():
                try:
                    reply = future.result()
                    status = (
                        "completed"
                        if reply.completed
                        else "accepted; awaiting effect"
                        if reply.accepted
                        else "rejected"
                    )
                    self.command.setText(
                        f"Command {command_id}: {status} · {reply.reason}"
                    )
                except Exception as error:
                    self.command.setText(
                        f"Command {command_id}: response unavailable · {error}"
                    )
                del self.pending[command_id]
        self.update_buttons()


def main(args=None):
    rclpy.init(args=args)
    node = Node("operator_ui")
    application = QtWidgets.QApplication(sys.argv[:1])
    window = OperatorWindow(node)
    window.show()
    try:
        return application.exec()
    finally:
        window.timer.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
