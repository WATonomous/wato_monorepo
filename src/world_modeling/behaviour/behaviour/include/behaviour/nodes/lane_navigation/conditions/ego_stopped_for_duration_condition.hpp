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

#ifndef BEHAVIOUR__NODES__LANE_NAVIGATION__CONDITIONS__EGO_STOPPED_FOR_DURATION_CONDITION_HPP_
#define BEHAVIOUR__NODES__LANE_NAVIGATION__CONDITIONS__EGO_STOPPED_FOR_DURATION_CONDITION_HPP_

#include <behaviortree_cpp/condition_node.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "behaviour/mission/behaviour_core.hpp"
#include "behaviour/nodes/bt_logger_base.hpp"
#include "behaviour/utils/ports.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/clock.hpp"

namespace behaviour
{
/**
 * @class EgoStoppedForDurationCondition
 * @brief Returns SUCCESS only after ego has remained below the speed threshold for a duration.
 */
class EgoStoppedForDurationCondition : public BT::ConditionNode, protected BTLoggerBase
{
public:
  EgoStoppedForDurationCondition(
    const std::string & name,
    const BT::NodeConfig & config,
    const rclcpp::Logger & logger,
    rclcpp::Clock::SharedPtr clock)
  : BT::ConditionNode(name, config)
  , BTLoggerBase(logger)
  , clock_(std::move(clock))
  {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Odometry::SharedPtr>("ego_odom"),
      BT::InputPort<double>("threshold_velocity"),
      BT::InputPort<int>("duration_msec"),
    };
  }

  BT::NodeStatus tick() override
  {
    const auto missing_input_callback = [&](const char * port_name) {
      RCLCPP_DEBUG_STREAM(logger(), "Missing " << port_name << " input");
    };

    auto ego_odom = ports::tryGetPtr<nav_msgs::msg::Odometry>(*this, "ego_odom");
    if (!ports::require(ego_odom, "ego_odom", missing_input_callback)) {
      resetStopTimer();
      return BT::NodeStatus::FAILURE;
    }

    auto threshold_velocity = ports::tryGet<double>(*this, "threshold_velocity");
    if (!ports::require(threshold_velocity, "threshold_velocity", missing_input_callback)) {
      resetStopTimer();
      return BT::NodeStatus::FAILURE;
    }

    auto duration_msec = ports::tryGet<int>(*this, "duration_msec");
    if (!ports::require(duration_msec, "duration_msec", missing_input_callback)) {
      resetStopTimer();
      return BT::NodeStatus::FAILURE;
    }

    if (*duration_msec < 0 || !std::isfinite(*threshold_velocity) || *threshold_velocity < 0) {
      resetStopTimer();
      return BT::NodeStatus::FAILURE;
    }
    if (!tracker_ || duration_ != *duration_msec || threshold_ != *threshold_velocity) {
      duration_ = *duration_msec;
      threshold_ = *threshold_velocity;
      tracker_ =
        std::make_unique<mission::StandstillTracker>(static_cast<int64_t>(duration_) * 1000000, 500000000, threshold_);
    }
    const auto & source = ego_odom->header.stamp;
    const int64_t stamp = source.sec >= 0 && source.nanosec < 1000000000
                            ? static_cast<int64_t>(source.sec) * 1000000000 + source.nanosec
                            : 0;
    const double speed = std::hypot(ego_odom->twist.twist.linear.x, ego_odom->twist.twist.linear.y);
    return tracker_->observe(stamp, clock_->now().nanoseconds(), speed, true) ? BT::NodeStatus::SUCCESS
                                                                              : BT::NodeStatus::FAILURE;
  }

private:
  void resetStopTimer()
  {
    if (tracker_) tracker_->reset();
  }

  rclcpp::Clock::SharedPtr clock_;
  std::unique_ptr<mission::StandstillTracker> tracker_;
  int duration_{0};
  double threshold_{0};
};
}  // namespace behaviour

#endif  // BEHAVIOUR__NODES__LANE_NAVIGATION__CONDITIONS__EGO_STOPPED_FOR_DURATION_CONDITION_HPP_
