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

#pragma once

#include <gtsam/geometry/Pose3.h>

#include <atomic>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/plugin_registry.hpp"
#include "eidos/utils/types.hpp"

namespace eidos
{

/**
 * @brief Moves EidosNode from INITIALIZING through WARMING_UP and RELOCALIZING to TRACKING.
 *
 * EidosNode calls step() every periodic tick. On reaching TRACKING it calls the on_tracking callback.
 */
class InitSequencer
{
public:
  using TrackingCallback = std::function<void(const TrackingStart & start)>;

  /// What to do when relocalization_timeout passes without a relocalization lock.
  enum class TimeoutAction
  {
    WAIT,  ///< Stay in RELOCALIZING and keep polling the relocalization plugins (default).
    IDENTITY  ///< Start tracking at the origin of the prior map (INIT_TIMEOUT_IDENTITY).
  };

  /// @brief Parse relocalization_timeout_action: "wait" or "identity"; std::nullopt for anything else.
  static std::optional<TimeoutAction> parseTimeoutAction(const std::string & text);

  /**
   * @brief Call once before step().
   * @param relocalization_timeout s without a lock after which timeout_action applies.
   * @param on_tracking            Called on the transition to TRACKING.
   * @param clock                  Used to log the age of the relocalized pose; nullptr: not logged.
   */
  void configure(
    rclcpp::Logger logger,
    std::atomic<SlamState> * state,
    const PluginRegistry * registry,
    const MapManager * map_manager,
    double relocalization_timeout,
    TimeoutAction timeout_action,
    TrackingCallback on_tracking,
    rclcpp::Clock::SharedPtr clock = nullptr);

  /**
   * @brief Advance the state machine by one tick. WARMING_UP waits until every factor plugin is ready;
   *        RELOCALIZING polls the relocalization plugins and applies the timeout.
   * @param timestamp Current ROS time in s.
   * @return True if the state is now TRACKING.
   */
  bool step(double timestamp);

  /**
   * @brief Go back from TRACKING to RELOCALIZING with a new timeout window. The next lock, or the
   *        timeout action, starts a new tracking session.
   * @param timestamp Current ROS time in s.
   * @param last_pose Last trusted pose, a hint for the relocalization plugins.
   */
  void relocalize(double timestamp, const std::optional<gtsam::Pose3> & last_pose);

  /// @brief Go back to WARMING_UP. EidosNode calls it in on_activate().
  void reset();

  /// @brief Whether relocalization_timeout has passed in the current RELOCALIZING phase without a
  ///        lock. A later lock clears it.
  bool relocalizationTimedOut() const
  {
    return relocalization_timed_out_;
  }

private:
  void handleWarmingUp(double timestamp);
  void handleRelocalizing(double timestamp);
  void enterRelocalizing(double timestamp, const std::optional<gtsam::Pose3> & last_pose);

  rclcpp::Logger logger_{rclcpp::get_logger("init_sequencer")};
  std::atomic<SlamState> * state_ = nullptr;
  const PluginRegistry * registry_ = nullptr;
  const MapManager * map_manager_ = nullptr;
  double relocalization_timeout_ = 30.0;
  TimeoutAction timeout_action_ = TimeoutAction::WAIT;
  double relocalization_start_time_ = 0.0;
  bool relocalization_timed_out_ = false;
  TrackingCallback on_tracking_;
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace eidos
