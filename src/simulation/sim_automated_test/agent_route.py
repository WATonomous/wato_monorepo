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
"""Where EVE has to drive. EVE's own stack does the driving, so a route is only a goal."""

import py_trees
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

GOAL_TOPIC = "/goal_point"
RESET_SERVICE = "/world_modeling/reset_bt"
WAYPOINT_STEP_M = 1.0
# The ways through a junction start out almost parallel, so they are compared this far ahead.
JUNCTION_LOOKAHEAD_M = 20.0


def lane_point(world_map, start, distance_m):
    """Return the waypoint at the centre of the lane, `distance_m` ahead of `start`."""
    waypoints = world_map.get_waypoint(start).next(distance_m)
    if not waypoints:
        raise ValueError(f"The lane ends before {distance_m} m")
    return waypoints[0]


def straight_lane_goal(world_map, start, distance_m, max_bend_deg):
    """Return the lane centre `distance_m` ahead of `start`; reject a bend or a junction."""
    first = world_map.get_waypoint(start)
    waypoint = first
    for _ in range(round(distance_m / WAYPOINT_STEP_M)):
        following = waypoint.next(WAYPOINT_STEP_M)
        if not following:
            raise ValueError(f"The lane ends before {distance_m} m")
        waypoint = following[0]
        yaw_change = waypoint.transform.rotation.yaw - first.transform.rotation.yaw
        bend_deg = abs((yaw_change + 180.0) % 360.0 - 180.0)
        if waypoint.is_junction or bend_deg > max_bend_deg:
            raise ValueError(f"The lane is not straight for {distance_m} m")
    return waypoint.transform.location


def straight_across_goal(world_map, start, distance_m):
    """Return the point `distance_m` ahead of `start`, going straight on at every junction."""
    waypoint = world_map.get_waypoint(start)
    for _ in range(round(distance_m / WAYPOINT_STEP_M)):
        following = waypoint.next(WAYPOINT_STEP_M)
        if not following:
            raise ValueError(f"The road ends before {distance_m} m")
        waypoint = max(following, key=lambda way: _straightness(waypoint, way))
    if waypoint.is_junction:
        raise ValueError(f"The point {distance_m} m ahead is inside a junction")
    return waypoint.transform.location


def _straightness(waypoint, way):
    """Return 1.0 if `way` still has the heading of `waypoint` further on, less if it turns."""
    further = (way.next(JUNCTION_LOOKAHEAD_M) or [way])[0]
    forward = waypoint.transform.get_forward_vector()
    return forward.dot(further.transform.get_forward_vector())


class RosBehaviour(py_trees.behaviour.Behaviour):
    """A behaviour with its own ROS node, which lives until the scenario ends."""

    def __init__(self, name):
        super().__init__(name)
        self._node = None

    def initialise(self):
        """Create the node."""
        if not rclpy.ok():
            # ScenarioRunner has its own Ctrl+C handler, which has to stay in place.
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self._node = rclpy.create_node(f"sim_automated_test_{self.name}")

    def terminate(self, new_status):
        """Remove the node once the scenario ends. Before that, a message may still be in transit."""
        if new_status == py_trees.common.Status.INVALID and self._node is not None:
            self._node.destroy_node()
            self._node = None


class ResetStack(RosBehaviour):
    """
    Make EVE's stack forget the goal of an earlier run.

    The stack only drops a goal once EVE reaches it. After a failed run it would keep driving
    there, also in a test that sends no goal.
    """

    def __init__(self, name="ResetStack"):
        super().__init__(name)
        self._client = None
        self._future = None

    def initialise(self):
        """Create the service client."""
        super().initialise()
        self._client = self._node.create_client(Trigger, RESET_SERVICE)
        self._future = None
        print(f"Waiting for {RESET_SERVICE}", flush=True)

    def update(self):
        """Call the service once it is there, and fail the test if the reset fails."""
        if self._future is None:
            if self._client.service_is_ready():
                self._future = self._client.call_async(Trigger.Request())
            return py_trees.common.Status.RUNNING
        rclpy.spin_once(self._node, timeout_sec=0)
        if not self._future.done():
            return py_trees.common.Status.RUNNING
        response = self._future.result()
        print(f"Reset EVE's stack: {response.message}", flush=True)
        if not response.success:
            return py_trees.common.Status.FAILURE
        return py_trees.common.Status.SUCCESS


class SendGoal(RosBehaviour):
    """Publish the goal once, as soon as EVE's stack listens for it."""

    def __init__(self, goal, name="SendGoal"):
        super().__init__(name)
        self._goal = goal
        self._publisher = None

    def initialise(self):
        """Create the publisher."""
        super().initialise()
        self._publisher = self._node.create_publisher(PointStamped, GOAL_TOPIC, 10)
        print(f"Waiting for a subscriber on {GOAL_TOPIC}", flush=True)

    def update(self):
        """Publish once a subscriber is there. A goal sent earlier would be lost."""
        if self._publisher.get_subscription_count() == 0:
            return py_trees.common.Status.RUNNING
        message = PointStamped()
        message.header.frame_id = "map"
        # CARLA's y axis points right, the ROS map frame's points left.
        message.point.x = self._goal.x
        message.point.y = -self._goal.y
        self._publisher.publish(message)
        print(
            f"Sent the goal: x {message.point.x:.2f}, y {message.point.y:.2f} (map frame)",
            flush=True,
        )
        return py_trees.common.Status.SUCCESS
