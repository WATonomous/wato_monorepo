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

#include "eidos/core/init_sequencer.hpp"

#include <optional>
#include <string>
#include <utility>

namespace eidos
{

std::optional<InitSequencer::TimeoutAction> InitSequencer::parseTimeoutAction(const std::string & text)
{
  if (text == "wait") return TimeoutAction::WAIT;
  if (text == "identity") return TimeoutAction::IDENTITY;
  return std::nullopt;
}

void InitSequencer::configure(
  rclcpp::Logger logger,
  std::atomic<SlamState> * state,
  const PluginRegistry * registry,
  const MapManager * map_manager,
  double relocalization_timeout,
  TimeoutAction timeout_action,
  TrackingCallback on_tracking,
  rclcpp::Clock::SharedPtr clock)
{
  logger_ = logger;
  state_ = state;
  registry_ = registry;
  map_manager_ = map_manager;
  relocalization_timeout_ = relocalization_timeout;
  timeout_action_ = timeout_action;
  on_tracking_ = std::move(on_tracking);
  clock_ = std::move(clock);
}

void InitSequencer::reset()
{
  state_->store(SlamState::WARMING_UP, std::memory_order_release);
  relocalization_start_time_ = 0.0;
  relocalization_timed_out_ = false;
}

bool InitSequencer::step(double timestamp)
{
  switch (state_->load(std::memory_order_acquire)) {
    case SlamState::INITIALIZING:
      return false;
    case SlamState::WARMING_UP:
      handleWarmingUp(timestamp);
      return false;
    case SlamState::RELOCALIZING:
      handleRelocalizing(timestamp);
      return false;
    case SlamState::TRACKING:
      return true;
  }
  return false;
}

void InitSequencer::handleWarmingUp(double timestamp)
{
  // Wait for all factor plugins to report ready (e.g. IMU warmup complete).
  for (const auto & p : registry_->factor_plugins) {
    if (!p->isReady()) {
      const std::string reason = p->notReadyReason();
      RCLCPP_INFO_THROTTLE(
        logger_,
        *rclcpp::Clock::make_shared(),
        3000,
        "\033[33m[WARMING_UP]\033[0m Waiting for plugin '%s' to be ready%s%s",
        p->getName().c_str(),
        reason.empty() ? "" : ": ",
        reason.c_str());
      return;
    }
  }

  // If prior map loaded, enter relocalization
  if (map_manager_->hasPriorMap()) {
    RCLCPP_INFO(logger_, "\033[35m[RELOCALIZING]\033[0m Prior map loaded, entering relocalization");
    enterRelocalizing(timestamp, std::nullopt);
    return;
  }

  // No prior map — begin tracking from origin
  TrackingStart start;
  start.pose = gtsam::Pose3::Identity();
  start.source = InitSource::NO_PRIOR_MAP;
  on_tracking_(start);
}

void InitSequencer::relocalize(double timestamp, const std::optional<gtsam::Pose3> & last_pose)
{
  RCLCPP_WARN(logger_, "\033[35m[RELOCALIZING]\033[0m Tracking lost, relocalizing in the prior map");
  enterRelocalizing(timestamp, last_pose);
}

void InitSequencer::enterRelocalizing(double timestamp, const std::optional<gtsam::Pose3> & last_pose)
{
  relocalization_start_time_ = timestamp;
  relocalization_timed_out_ = false;
  for (auto & plugin : registry_->reloc_plugins) {
    plugin->onRelocalizationBegin(last_pose);
  }
  state_->store(SlamState::RELOCALIZING, std::memory_order_release);
}

void InitSequencer::handleRelocalizing(double timestamp)
{
  // Keep factor plugins warm
  for (auto & plugin : registry_->factor_plugins) {
    plugin->produceFactor(0, timestamp);
  }

  // Try each relocalization plugin
  for (auto & plugin : registry_->reloc_plugins) {
    auto result = plugin->tryRelocalize(timestamp);
    if (result.has_value()) {
      RCLCPP_INFO(
        logger_,
        "\033[35m[RELOCALIZING]\033[0m Succeeded via '%s' (fitness: %.3f, keyframe: %d)",
        plugin->getName().c_str(),
        result->fitness_score,
        result->matched_keyframe_index);
      if (result->stamp && clock_) {
        RCLCPP_INFO(
          logger_,
          "\033[35m[RELOCALIZING]\033[0m Relocalized pose is %.3f s old at hand-off",
          clock_->now().seconds() - *result->stamp);
      }
      relocalization_timed_out_ = false;  // reported only while still relocalizing
      TrackingStart start;
      start.pose = result->pose;
      start.pose_stamp = result->stamp;
      start.source = InitSource::RELOCALIZED;
      start.relocalization_plugin = plugin->getName();
      start.relocalization_fitness = result->fitness_score;
      start.relocalization_keyframe = result->matched_keyframe_index;
      on_tracking_(start);
      return;
    }
    // The node is deactivating: try no other plugin and do not start the timeout fallback.
    if (plugin->cancelRequested()) return;
  }

  // With use_sim_time, ROS time is 0 until the first /clock message. Start the timeout window at the
  // first real time: measured from 0, a bag's epoch time would expire it at once.
  if (timestamp <= 0.0) {
    RCLCPP_WARN_THROTTLE(
      logger_,
      *rclcpp::Clock::make_shared(),
      10000,
      "\033[35m[RELOCALIZING]\033[0m ROS time is 0 (use_sim_time without /clock?): the relocalization "
      "timeout is not counted");
    return;
  }
  if (relocalization_start_time_ <= 0.0) relocalization_start_time_ = timestamp;

  // The clock jumped backwards (looping bag, restarted simulation). Without a new window the timeout
  // would never expire.
  if (timestamp < relocalization_start_time_) {
    RCLCPP_WARN(
      logger_,
      "\033[35m[RELOCALIZING]\033[0m Clock jumped back by %.1f s, restarting the relocalization timeout",
      relocalization_start_time_ - timestamp);
    relocalization_start_time_ = timestamp;
  }

  const double elapsed = timestamp - relocalization_start_time_;
  if (elapsed <= relocalization_timeout_) return;

  if (timeout_action_ == TimeoutAction::IDENTITY) {
    RCLCPP_WARN(
      logger_,
      "\033[35m[RELOCALIZING]\033[0m Timed out after %.1f seconds, starting from the prior map's origin "
      "(relocalization_timeout_action: identity)",
      elapsed);
    TrackingStart start;
    start.pose = gtsam::Pose3::Identity();
    start.source = InitSource::TIMEOUT_IDENTITY;
    on_tracking_(start);
    return;
  }

  if (!relocalization_timed_out_) {
    relocalization_timed_out_ = true;
    RCLCPP_ERROR(
      logger_,
      "\033[35m[RELOCALIZING]\033[0m No relocalization lock after %.1f seconds; still trying "
      "(relocalization_timeout_action: wait)",
      elapsed);
  } else {
    RCLCPP_WARN_THROTTLE(
      logger_,
      *rclcpp::Clock::make_shared(),
      10000,
      "\033[35m[RELOCALIZING]\033[0m Still no relocalization lock after %.1f seconds",
      elapsed);
  }
}

}  // namespace eidos
