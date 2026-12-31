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

GOAL_TOPIC = "/goal_point"
WAYPOINT_STEP_M = 1.0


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


class SendGoal(py_trees.behaviour.Behaviour):
    """Publish the goal once, as soon as EVE's stack listens for it."""

    def __init__(self, goal, name="SendGoal"):
        super().__init__(name)
        self._goal = goal
        self._node = None
        self._publisher = None

    def initialise(self):
        """Create the publisher."""
        if not rclpy.ok():
            # ScenarioRunner has its own Ctrl+C handler, which has to stay in place.
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self._node = rclpy.create_node("sim_automated_test")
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

    def terminate(self, new_status):
        """Remove the ROS node once the scenario ends. Before that, the goal may still be in transit."""
        if new_status == py_trees.common.Status.INVALID and self._node is not None:
            self._node.destroy_node()
            self._node = None
