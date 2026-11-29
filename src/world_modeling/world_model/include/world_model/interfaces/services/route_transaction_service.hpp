// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef WORLD_MODEL__INTERFACES__SERVICES__ROUTE_TRANSACTION_SERVICE_HPP_
#define WORLD_MODEL__INTERFACES__SERVICES__ROUTE_TRANSACTION_SERVICE_HPP_

#include <lanelet2_core/geometry/Lanelet.h>

#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "behaviour_msgs/msg/execution_feedback.hpp"
#include "lanelet_msgs/srv/commit_route.hpp"
#include "lanelet_msgs/srv/prepare_route.hpp"
#include "lanelet_msgs/srv/route_control.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "world_model/interfaces/interface_base.hpp"

namespace world_model
{
class RouteTransactionService : public InterfaceBase
{
public:
  RouteTransactionService(rclcpp_lifecycle::LifecycleNode * node, LaneletHandler * handler, tf2_ros::Buffer * tf_buffer)
  : node_(node)
  , handler_(handler)
  , ego_(tf_buffer, node->get_parameter("map_frame").as_string(), node->get_parameter("base_frame").as_string())
  {
    feedback_sub_ = node_->create_subscription<behaviour_msgs::msg::ExecutionFeedback>(
      "/behaviour/execution_feedback", 10, [this](behaviour_msgs::msg::ExecutionFeedback::ConstSharedPtr msg) {
        feedback_ = msg;
      });
    prepare_ = node_->create_service<lanelet_msgs::srv::PrepareRoute>(
      "prepare_route",
      [this](
        const lanelet_msgs::srv::PrepareRoute::Request::SharedPtr request,
        lanelet_msgs::srv::PrepareRoute::Response::SharedPtr response) {
        std::string pose_reason;
        const auto start = currentLanelet(&pose_reason);
        if (!start) {
          response->reason = pose_reason;
          return;
        }
        const auto goal = handler_->findNearestLanelet(request->goal);
        if (
          !goal || !std::isfinite(request->goal.x) || !std::isfinite(request->goal.y) ||
          !std::isfinite(request->goal.z) ||
          lanelet::geometry::distance2d(*goal, lanelet::BasicPoint2d(request->goal.x, request->goal.y)) > 5.0)
        {
          response->reason = "goal_invalid_or_off_map";
          return;
        }
        *response = handler_->prepareRoute(*request, *start, goal->id());
      });
    commit_ = node_->create_service<lanelet_msgs::srv::CommitRoute>(
      "commit_route",
      [this](
        const lanelet_msgs::srv::CommitRoute::Request::SharedPtr request,
        lanelet_msgs::srv::CommitRoute::Response::SharedPtr response) {
        const auto current = currentLanelet();
        if (!current) {
          response->reason = "ego_pose_stale";
          response->route_revision = handler_->routeRevision();
          return;
        }
        *response = handler_->commitRoute(*request, *current);
      });
    control_ = node_->create_service<lanelet_msgs::srv::RouteControl>(
      "route_control",
      [this](
        const lanelet_msgs::srv::RouteControl::Request::SharedPtr request,
        lanelet_msgs::srv::RouteControl::Response::SharedPtr response) {
        if (
          request->operation == lanelet_msgs::srv::RouteControl::Request::CLEAR &&
          (!feedback_ || !feedback_->held || !feedback_->ready || feedback_->session != request->session ||
           feedback_->epoch != request->epoch || !fresh(feedback_->header.stamp)))
        {
          response->reason = "execution_hold_unverified";
          response->route_revision = handler_->routeRevision();
          return;
        }
        *response = handler_->controlRoute(*request);
      });
  }

private:
  bool fresh(const builtin_interfaces::msg::Time & stamp) const
  {
    const auto source = rclcpp::Time(stamp, node_->get_clock()->get_clock_type());
    const auto age = node_->now() - source;
    return source.nanoseconds() > 0 && age.nanoseconds() >= 0 && age.seconds() <= 0.5;
  }

  std::optional<int64_t> currentLanelet(std::string * reason = nullptr) const
  {
    const auto pose = ego_.getEgoPose();
    if (!pose || !fresh(pose->header.stamp)) {
      if (reason) *reason = !pose ? "ego_pose_unavailable" : "ego_pose_stale_or_future";
      return std::nullopt;
    }
    const auto & q = pose->pose.orientation;
    const auto & p = pose->pose.position;
    const auto nearest = handler_->findNearestLanelet(p);
    const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(norm_sq) ||
      std::abs(norm_sq - 1.0) > 0.01 || !nearest ||
      lanelet::geometry::distance2d(*nearest, lanelet::BasicPoint2d(p.x, p.y)) > 5.0)
    {
      if (reason) *reason = "ego_pose_invalid_or_off_map";
      return std::nullopt;
    }
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return handler_->findCurrentLaneletId(pose->pose.position, yaw, 5.0, 5.0);
  }

  rclcpp_lifecycle::LifecycleNode * node_;
  LaneletHandler * handler_;
  EgoPoseHelper ego_;
  behaviour_msgs::msg::ExecutionFeedback::ConstSharedPtr feedback_;
  rclcpp::Subscription<behaviour_msgs::msg::ExecutionFeedback>::SharedPtr feedback_sub_;
  rclcpp::Service<lanelet_msgs::srv::PrepareRoute>::SharedPtr prepare_;
  rclcpp::Service<lanelet_msgs::srv::CommitRoute>::SharedPtr commit_;
  rclcpp::Service<lanelet_msgs::srv::RouteControl>::SharedPtr control_;
};
}  // namespace world_model

#endif  // WORLD_MODEL__INTERFACES__SERVICES__ROUTE_TRANSACTION_SERVICE_HPP_
