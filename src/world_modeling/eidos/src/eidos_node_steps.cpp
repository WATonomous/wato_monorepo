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

// When the EidosNode runs a tracking step, and what it checks around one.

#include <algorithm>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "eidos/core/eidos_node.hpp"

namespace eidos
{

namespace
{

std::string join(const std::set<std::string> & items)
{
  std::string out;
  for (const auto & item : items) out += (out.empty() ? "" : ", ") + item;
  return out;
}

/// Extra polls after a commit, to deliver what that commit produced (see pollWithFollowUps()).
constexpr int kStepFollowUpPolls = 2;

}  // namespace

void EidosNode::startTicking()
{
  // wall ignores /clock, so the number of ticks per second of data depends on the playback rate. The
  // other modes use the node's clock and get slam_rate ticks per second of data at any rate.
  {
    std::lock_guard<std::mutex> lock(tick_mtx_);
    ticking_enabled_ = true;
    last_tick_wall_ = std::chrono::steady_clock::now();
  }
  slam_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  if (tick_mode_ == TickMode::WALL) {
    slam_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / slam_rate_)),
      std::bind(&EidosNode::tick, this),
      slam_callback_group_);
  } else {
    slam_timer_ = rclcpp::create_timer(
      get_node_base_interface(),
      get_node_timers_interface(),
      get_clock(),
      rclcpp::Duration::from_seconds(1.0 / slam_rate_),
      std::bind(&EidosNode::tick, this),
      slam_callback_group_);
    watchdog_timer_ =
      create_wall_timer(std::chrono::seconds(1), std::bind(&EidosNode::tickWatchdog, this), slam_callback_group_);
  }
}

void EidosNode::cancelRelocalization()
{
  for (auto & plugin : registry_.reloc_plugins) plugin->requestCancel();
}

void EidosNode::haltTicking()
{
  cancelRelocalization();
  if (slam_timer_) slam_timer_->cancel();
  if (watchdog_timer_) watchdog_timer_->cancel();
  if (autosave_timer_) autosave_timer_->cancel();
  stopStepThread();
  std::lock_guard<std::mutex> lock(tick_mtx_);
  if (ticking_enabled_) flushLocked(false);
  ticking_enabled_ = false;
}

void EidosNode::stopStepThread()
{
  step_scheduler_.stop();
  if (step_thread_.joinable()) step_thread_.join();
}

void EidosNode::flushLocked(bool wait)
{
  StepScope step_scope(step_scheduler_);  // also serves a plugin that waits for its step
  if (state_.load(std::memory_order_acquire) != SlamState::TRACKING) return;
  latch_wait_ = wait;
  try {
    if (wait) {
      for (auto & plugin : registry_.factor_plugins) plugin->flush();
    }
    pollWithFollowUps([this]() { return handleTracking(now().seconds()); }, kStepFollowUpPolls);
  } catch (const std::exception & e) {
    ++tick_exceptions_;
    last_error_ = e.what();
    RCLCPP_ERROR(get_logger(), "\033[36m[FLUSH]\033[0m Exception while flushing plugins: %s", e.what());
  }
  latch_wait_ = true;
}

void EidosNode::step(bool periodic)
{
  // Serves the requests made before this point.
  StepScope step_scope(step_scheduler_);
  const double timestamp = now().seconds();

  try {
    // Only the periodic tick advances the state machine; a requested step just serves tracking.
    const bool tracking =
      periodic ? init_sequencer_.step(timestamp) : state_.load(std::memory_order_acquire) == SlamState::TRACKING;
    if (tracking) {
      updateTrackingHealth(timestamp);
      if (!relocalizeIfLost(timestamp)) {
        // A step that serves a request also delivers what its own commit produced before the waiting
        // plugin goes on. Leaving that to the next periodic tick would make the result depend on the
        // tick's phase against the data.
        pollWithFollowUps(
          [&]() { return handleTracking(timestamp); }, step_scope.servesRequest() ? kStepFollowUpPolls : 0);
      }
    }
  } catch (const std::exception & e) {
    // An exception leaving a timer callback would terminate the process and lose the unsaved map.
    ++tick_exceptions_;
    last_error_ = e.what();
    RCLCPP_ERROR_THROTTLE(
      get_logger(), steady_clock_, 1000, "\033[31m[TICK]\033[0m Exception in SLAM tick: %s", e.what());
  }
}

void EidosNode::stepLoop()
{
  while (step_scheduler_.waitForRequest()) {
    std::lock_guard<std::mutex> lock(tick_mtx_);
    if (!step_scheduler_.pending()) continue;  // a periodic tick took the request meanwhile
    if (!ticking_enabled_) {
      StepScope step_scope(step_scheduler_);  // mark it served
      continue;
    }
    step(false);
  }
}

void EidosNode::tickWatchdog()
{
  std::lock_guard<std::mutex> lock(tick_mtx_);
  if (!ticking_enabled_) return;
  const double idle = std::chrono::duration<double>(std::chrono::steady_clock::now() - last_tick_wall_).count();
  if (idle < std::max(2.0, 3.0 / slam_rate_)) return;
  RCLCPP_WARN_THROTTLE(
    get_logger(),
    steady_clock_,
    10000,
    "\033[31m[TICK]\033[0m No SLAM tick for %.0f s: ROS time is not advancing (use_sim_time without /clock, or the "
    "bag is paused or over). tick_mode '%s' follows ROS time; slam/status is published once a second meanwhile",
    idle,
    toString(tick_mode_));
  publishStatus();
}

void EidosNode::updateTrackingHealth(double timestamp)
{
  std::string reasons;
  for (auto & plugin : registry_.factor_plugins) {
    if (auto reason = plugin->trackingLost()) {
      reasons += (reasons.empty() ? "" : "; ") + plugin->getName() + ": " + *reason;
    }
  }
  const bool lost = !reasons.empty();
  if (lost && (!tracking_lost_ || timestamp < tracking_lost_since_)) tracking_lost_since_ = timestamp;
  if (lost && !tracking_lost_) {
    RCLCPP_WARN(
      get_logger(),
      "\033[31m[TRACKING]\033[0m Tracking lost (%s): slam/pose and slam/odometry are withheld",
      reasons.c_str());
  } else if (!lost && tracking_lost_) {
    RCLCPP_INFO(get_logger(), "\033[32m[TRACKING]\033[0m Tracking recovered");
  }
  tracking_lost_ = lost;
  tracking_lost_reason_ = reasons;
}

bool EidosNode::relocalizeIfLost(double timestamp)
{
  if (!tracking_lost_ || tracking_lost_relocalize_after_ <= 0.0) return false;
  if (!map_manager_.hasPriorMap() || registry_.reloc_plugins.empty()) return false;
  const double lost_for = timestamp - tracking_lost_since_;
  if (lost_for < tracking_lost_relocalize_after_) return false;
  if (std::none_of(registry_.reloc_plugins.begin(), registry_.reloc_plugins.end(), [](const auto & plugin) {
        return plugin->canRelocalize();
      }))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      steady_clock_,
      5000,
      "\033[31m[TRACKING]\033[0m Tracking lost for %.1f s (%s), but no relocalization plugin can run now (e.g. no "
      "usable GPS fix): staying in TRACKING, the front end keeps trying to match",
      lost_for,
      tracking_lost_reason_.c_str());
    return false;
  }

  ++lost_relocalizations_;
  RCLCPP_WARN(
    get_logger(),
    "\033[31m[TRACKING]\033[0m Tracking lost for %.1f s (%s): relocalizing in the prior map",
    lost_for,
    tracking_lost_reason_.c_str());
  // The last published pose is the last trusted one: nothing is published while tracking is lost.
  init_sequencer_.relocalize(
    timestamp, has_published_ ? std::optional<gtsam::Pose3>(last_published_pose_) : std::nullopt);
  tracking_start_ = TrackingStart{};
  tracking_lost_ = false;
  tracking_lost_reason_.clear();
  return true;
}

bool EidosNode::checkDeclaredStateCreators()
{
  // The core supports one state creator: several get keys in plugin order rather than time order, and
  // only latched factors and weak fallback links tie their chains together.
  const auto creators = registry_.stateCreators();
  declared_state_creators_ = std::set<std::string>(creators.begin(), creators.end());
  seen_state_creators_.clear();
  if (declared_state_creators_.size() > 1) {
    if (!allow_multiple_state_creators_) {
      RCLCPP_ERROR(
        get_logger(),
        "\033[36m[CONFIGURING]\033[0m %zu factor plugins create states (%s); Eidos supports one state creator. "
        "Remove all but one (latch the others onto its states), or set allow_multiple_state_creators: their "
        "chains are then tied together only by latched factors (e.g. a motion model) and weak fallback links",
        declared_state_creators_.size(),
        join(declared_state_creators_).c_str());
      return false;
    }
    RCLCPP_WARN(
      get_logger(),
      "\033[36m[CONFIGURING]\033[0m Several state creators (%s) with allow_multiple_state_creators: their chains "
      "are tied together only by latched factors and weak fallback links",
      join(declared_state_creators_).c_str());
  }
  return true;
}

void EidosNode::checkStateCreators(const std::vector<TickInput::State> & states)
{
  for (const auto & s : states) {
    if (!seen_state_creators_.insert(s.owner).second) continue;
    if (!declared_state_creators_.count(s.owner)) {
      RCLCPP_ERROR(
        get_logger(),
        "\033[32m[TRACKING]\033[0m '%s' creates states but its createsStates() is false, so the single-creator "
        "check at configure cannot see it (the plugin should override createsStates())",
        s.owner.c_str());
    }
    if (seen_state_creators_.size() > 1 && !allow_multiple_state_creators_) {
      RCLCPP_ERROR(
        get_logger(),
        "\033[32m[TRACKING]\033[0m Several plugins create states (%s); Eidos supports one state creator: their "
        "chains are tied together only by latched factors and weak fallback links",
        join(seen_state_creators_).c_str());
    }
  }
}

void EidosNode::waitForLatchData(double stamp)
{
  auto not_ready = [&]() -> const FactorPlugin * {
    for (const auto & plugin : registry_.factor_plugins) {
      if (!plugin->readyForLatch(stamp)) return plugin.get();
    }
    return nullptr;
  };
  const FactorPlugin * waiting = not_ready();
  if (waiting == nullptr) return;

  // Plus a wall-clock cap, in case ROS time stands still (paused or finished bag).
  const double ros_deadline = now().seconds() + on_data_latch_timeout_;
  const auto wall_deadline =
    std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                         std::chrono::duration<double>(std::max(1.0, 5.0 * on_data_latch_timeout_)));
  while (waiting != nullptr) {
    if (now().seconds() >= ros_deadline || std::chrono::steady_clock::now() >= wall_deadline) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        steady_clock_,
        5000,
        "\033[32m[TRACKING]\033[0m '%s' was still not ready to latch onto the state at %.3f after "
        "on_data_latch_timeout (%.2f s); latching what it has",
        waiting->getName().c_str(),
        stamp,
        on_data_latch_timeout_);
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    waiting = not_ready();
  }
}

}  // namespace eidos
