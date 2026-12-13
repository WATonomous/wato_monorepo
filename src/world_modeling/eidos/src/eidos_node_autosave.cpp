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

// Autosave of the EidosNode.

#include <chrono>
#include <mutex>
#include <string>

#include "eidos/core/autosave_files.hpp"
#include "eidos/core/eidos_node.hpp"

namespace eidos
{

namespace
{

/// Warn above this: ros2 launch kills a node 10 s after Ctrl-C by default (sigterm_timeout +
/// sigkill_timeout), so a slower autosave may be cut off.
constexpr double kSlowAutosaveSeconds = 5.0;

/// Periodic autosaves are at least this many times their own duration apart: at most 5 % of the time
/// goes to saving, however large the map.
constexpr double kAutosaveSpacing = 20.0;

}  // namespace

std::string EidosNode::autosavePath() const
{
  return autosaveBasePath(map_autosave_path_, map_save_directory_);
}

void EidosNode::startPeriodicAutosave()
{
  if (!(autosave_period_ > 0.0 && autosave_on_exit_ && !autosavePath().empty())) return;
  // Reentrant, because deactivateAll() waits for the running callbacks of exclusive groups.
  const int session = session_count_.load();
  {
    std::lock_guard<std::mutex> lock(autosave_mtx_);
    periodic_session_ = session;
  }
  autosave_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  autosave_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(autosave_period_)),
    [this, session]() { autosave("periodic", session); },
    autosave_callback_group_);
  RCLCPP_INFO(get_logger(), "\033[36m[ACTIVATING]\033[0m Autosave also every %.0f s", autosave_period_);
}

bool EidosNode::autosave(const std::string & reason, int periodic_session)
{
  std::lock_guard<std::mutex> lock(autosave_mtx_);
  if (periodic_session != 0) {
    // Checked first: a late timer callback may overlap a new configure, which writes the members below.
    if (periodic_session != periodic_session_) return false;
    const std::chrono::duration<double> since = std::chrono::steady_clock::now() - last_autosave_end_;
    if (since.count() < kAutosaveSpacing * last_autosave_seconds_) return false;
  } else {
    periodic_session_ = 0;  // this is the session's last save
  }
  const uint64_t generation = map_generation_.load();
  if (generation == saved_generation_.load()) return false;
  const std::string path = autosave_on_exit_ ? autosavePath() : "";
  const size_t states = session_states_.load();

  if (!path.empty()) {
    if (autosave_session_ != session_count_.load()) {
      // The session's first autosave: move the earlier sessions' files out of the way.
      autosave_session_ = session_count_.load();
      for (const auto & problem : rotateAutosaves(path, autosave_keep_)) {
        RCLCPP_WARN(get_logger(), "\033[36m[SAVE]\033[0m Autosave rotation: %s", problem.c_str());
      }
    }
    RCLCPP_INFO(
      get_logger(),
      "\033[36m[SAVE]\033[0m Autosaving map (%s; %zu keyframe(s) this session) to: %s",
      reason.c_str(),
      states,
      path.c_str());
    const auto start = std::chrono::steady_clock::now();
    const bool ok = map_manager_.saveMap(path);
    last_autosave_end_ = std::chrono::steady_clock::now();
    const double seconds = std::chrono::duration<double>(last_autosave_end_ - start).count();
    last_autosave_seconds_ = seconds;
    if (ok) {
      saved_generation_.store(generation);
      if (seconds > kSlowAutosaveSeconds) {
        RCLCPP_WARN(
          get_logger(),
          "\033[36m[SAVE]\033[0m Autosave took %.1f s. After Ctrl-C, ros2 launch kills the node after "
          "sigterm_timeout + sigkill_timeout (5 s + 5 s by default): raise them for eidos_node, or call "
          "slam/save_map before stopping. A save cut off leaves the previous file intact, but this session unsaved",
          seconds);
      } else {
        RCLCPP_INFO(get_logger(), "\033[36m[SAVE]\033[0m Autosave done in %.1f s", seconds);
      }
      return true;
    }
    RCLCPP_ERROR(get_logger(), "\033[36m[SAVE]\033[0m Autosave to %s failed after %.1f s", path.c_str(), seconds);
  }

  // Say so once per map state, while the session can still be saved by hand.
  if (unsaved_warned_generation_ != generation) {
    unsaved_warned_generation_ = generation;
    const char * why = !autosave_on_exit_ ? "map.autosave_on_exit is false"
                       : path.empty()     ? "neither map.autosave_path nor map.save_path is set"
                                          : "the autosave failed";
    RCLCPP_WARN(
      get_logger(),
      "\033[36m[SAVE]\033[0m %s: this session's map (%zu keyframe(s)) is not saved (%s)%s",
      reason.c_str(),
      states,
      why,
      reason == "deactivate"
        ? ". The next activation starts a new session and drops it: call slam/save_map (works while inactive) "
          "before activating to keep it"
        : "");
  }
  return false;
}

}  // namespace eidos
