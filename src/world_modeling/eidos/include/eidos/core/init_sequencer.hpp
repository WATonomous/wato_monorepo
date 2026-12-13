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
 * @brief Small state machine that manages the INIT → WARMUP → RELOCALIZING → TRACKING
 *        sequencing
 *
 * EidosNode calls step() each SLAM tick; once
 * InitSequencer reaches TRACKING, it calls the onTracking callback and
 * EidosNode takes over with handleSlamTracking / handleLocalizationTracking.
 */
class InitSequencer
{
public:
  /// Callback invoked when the sequencer transitions to TRACKING.
  using TrackingCallback = std::function<void(const TrackingStart & start)>;

  /// What to do when relocalization_timeout passes without a relocalization lock.
  enum class TimeoutAction
  {
    WAIT,  ///< Stay in RELOCALIZING and keep polling the relocalization plugins (default).
    IDENTITY  ///< Start tracking at the origin of the prior map (INIT_TIMEOUT_IDENTITY).
  };

  /**
   * @brief Parse a relocalization_timeout_action parameter value.
   * @param text "wait" or "identity".
   * @return The action, or std::nullopt for an unknown value.
   */
  static std::optional<TimeoutAction> parseTimeoutAction(const std::string & text);

  /**
   * @brief Configure the sequencer with external dependencies.
   *
   * Must be called once (during EidosNode::on_configure) before step().
   * @param logger                 ROS logger for status messages.
   * @param state                  Pointer to the shared atomic SLAM state.
   * @param registry               Pointer to the plugin registry (read-only).
   * @param map_manager            Pointer to the map manager (read-only, for
   *                               checking prior map availability).
   * @param relocalization_timeout Seconds without a lock after which timeout_action applies.
   * @param timeout_action         See TimeoutAction.
   * @param on_tracking            Callback invoked when transitioning to TRACKING.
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
   * @brief Advance the state machine by one tick.
   *
   * Handles the INITIALIZING -> WARMING_UP -> RELOCALIZING -> TRACKING
   * progression. While in WARMING_UP, waits for all factor plugins to
   * report ready. In RELOCALIZING, polls relocalization plugins and
   * enforces the timeout.
   * @param timestamp Current wall-clock time in seconds.
   * @return True if the state is now TRACKING (caller should switch to
   *         tracking handlers), false otherwise.
   */
  bool step(double timestamp);

  /**
   * @brief Go back from TRACKING to RELOCALIZING, with a new timeout window.
   *
   * The next lock (or the timeout action) starts a new tracking session.
   * @param timestamp Current ROS time (s).
   * @param last_pose Last trusted pose, a hint for the relocalization plugins.
   */
  void relocalize(double timestamp, const std::optional<gtsam::Pose3> & last_pose);

  /**
   * @brief Reset the state machine back to WARMING_UP.
   *
   * Typically called from on_activate() to restart the init sequence.
   */
  void reset();

  /// @brief Whether relocalization_timeout has passed in the current RELOCALIZING phase without a
  ///        lock (cleared again by a late lock).
  bool relocalizationTimedOut() const
  {
    return relocalization_timed_out_;
  }

private:
  /**
   * @brief Handle the WARMING_UP state: wait for all factor plugins to
   *        report ready, then transition to RELOCALIZING or TRACKING.
   * @param timestamp Current wall-clock time in seconds.
   */
  void handleWarmingUp(double timestamp);

  /**
   * @brief Handle the RELOCALIZING state: poll relocalization plugins for
   *        a match and enforce the relocalization timeout.
   * @param timestamp Current wall-clock time in seconds.
   */
  void handleRelocalizing(double timestamp);

  /// @brief Enter RELOCALIZING at timestamp and notify the relocalization plugins.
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
