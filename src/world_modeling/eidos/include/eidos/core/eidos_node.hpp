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

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include "eidos/core/graph_optimizer.hpp"
#include "eidos/core/init_sequencer.hpp"
#include "eidos/core/step_scheduler.hpp"
#include "eidos/core/tick_commit.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/plugin_registry.hpp"
#include "eidos/utils/types.hpp"
#include "eidos_msgs/msg/slam_status.hpp"
#include "eidos_msgs/srv/load_map.hpp"
#include "eidos_msgs/srv/save_map.hpp"

namespace eidos
{

/**
 * @brief SLAM and localization lifecycle node.
 *
 * Threading:
 * - SLAM loop: own callback group, a timer at slam_rate Hz. tick_mode selects its clock (wall: steady
 *   clock; ros_time / on_data: the node's ROS clock). With on_data a step thread also runs a tracking
 *   step whenever a factor plugin calls requestStep().
 * - Every step holds tick_mtx_ for its whole body. on_deactivate stops the timer and the step thread
 *   and then takes tick_mtx_, so no plugin is deactivated while one of its SLAM hooks runs.
 * - Each visualization plugin: own callback group and wall timer.
 */
class EidosNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  /**
   * @brief Construct the EidosNode in an unconfigured state.
   * @param options ROS 2 node options forwarded to LifecycleNode.
   */
  explicit EidosNode(const rclcpp::NodeOptions & options);

  ~EidosNode() override;

  /**
   * @brief Save the map to the autosave path if it changed since the last save. Thread-safe.
   *
   * Called on deactivate and shutdown, every map.autosave_period s, and by main() after the executor
   * stopped. Writes to autosaveBasePath(); the session's first autosave moves earlier sessions' files
   * out of the way (rotateAutosaves()). When the session stays unsaved (autosave off, no path, save
   * failed) it warns once per map state.
   * @param reason Logged with the save.
   * @param periodic_session Set by the periodic timer only: the session (session_count_) it was made
   *        for. Such a call does nothing once that session had its last save (any call without this
   *        argument), or while the last autosave is more recent than 20 times its duration.
   * @return True if a map was written.
   */
  bool autosave(const std::string & reason, int periodic_session = 0);

  /**
   * @brief Stop every SLAM step for good, after one last step that commits what the plugins already
   *        hold (a cached keyframe, a finished loop closure).
   *
   * Unlike deactivation it does not wait for background work: ros2 launch kills the process a few
   * seconds after Ctrl-C. Call it before autosave() and rclcpp::shutdown().
   */
  void haltTicking();

protected:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /// @brief Read parameters, set up GraphOptimizer, load plugins, create publishers and services.
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /// @brief Load the prior map if one is configured, activate publishers and plugins, start the SLAM timer.
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /// @brief Stop the SLAM timer, deactivate plugins and publishers.
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /// @brief Destroy plugins, publishers, services and timer, then the TF listener and buffer. Parameters
  ///        stay declared.
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  friend class EidosNodeTest;

  /// @brief SLAM timer callback: one periodic step(), then slam/status.
  void tick();

  /**
   * @brief One step: the state machine until TRACKING, then handleTracking(). Caller holds tick_mtx_.
   *
   * A step that serves a plugin's request polls the plugins again while a poll commits something
   * (pollWithFollowUps), so that results of that commit enter the graph within the same step.
   * @param periodic True for the timer tick, which also advances InitSequencer; false for a step a
   *        plugin requested (tick_mode on_data), which only runs while TRACKING.
   */
  void step(bool periodic);

  /// @brief Allow steps and create the SLAM timer (and the watchdog, unless tick_mode is wall).
  void startTicking();

  /// @brief tick_mode on_data: the step thread's loop, one step per batch of requests.
  void stepLoop();

  /// @brief Stop the on_data step thread (wakes waiting plugins) and join it.
  void stopStepThread();

  /// @brief Ask every relocalization plugin to abandon a running tryRelocalize().
  void cancelRelocalization();

  /// @brief Wall-clock timer callback: warn and keep publishing slam/status while ROS time stands still
  ///        (use_sim_time without /clock, a paused or finished bag).
  void tickWatchdog();

  /**
   * @brief tick_mode on_data: before latching onto a state at stamp, wait until every factor plugin is
   *        readyForLatch(stamp), at most on_data_latch_timeout s of ROS time.
   */
  void waitForLatchData(double stamp);

  /// @brief Configure check: false if several factor plugins create states and that is not allowed.
  bool checkDeclaredStateCreators();

  /// @brief Log configured parameters that neither the node nor a loaded plugin declares.
  void reportUnusedParameters();

  /// @brief Report state creators that did not declare createsStates(), and a second creator.
  void checkStateCreators(const std::vector<TickInput::State> & states);

  /**
   * @brief One tracking iteration: poll factor plugins, optimize, update keyframes, publish.
   * @param timestamp Current ROS time in s.
   * @return True if states or factors were committed to the graph (onOptimizationComplete ran).
   */
  bool handleTracking(double timestamp);

  /// @brief Poll every factor plugin's trackingLost() and update tracking_lost_.
  void updateTrackingHealth(double timestamp);

  /**
   * @brief Return to RELOCALIZING once tracking has been lost for tracking_lost_relocalize_after s
   *        (> 0), a prior map is loaded and some relocalization plugin can run now.
   * @return True if the node went back to RELOCALIZING (skip this tick's tracking step).
   */
  bool relocalizeIfLost(double timestamp);

  /**
   * @brief Start a tracking session in this order: empty graph, state keys above every key in the map,
   *        onTrackingBegin() on every plugin, then state TRACKING.
   * @param start Initial pose and how it was obtained, reported on slam/status.
   */
  void beginTracking(const TrackingStart & start);

  /**
   * @brief Current best pose and the sensor time it refers to.
   *
   * The optimized pose of the newest state; without a state (localization) the first factor plugin's
   * map pose that has a stamp.
   * @return std::nullopt while nothing has been measured in this tracking session.
   */
  std::optional<LockFreePose::Stamped> getCurrentPose() const;

  void publishStatus();

  /**
   * @brief Publish the current pose on slam/pose and slam/odometry, stamped with its sensor time.
   *
   * In localization each match is published once; nothing is published while tracking is lost.
   * @param only_if_changed Skip when stamp and pose equal the last published ones (idle ticks), so
   *        that consumers do not fuse the same measurement again.
   */
  void publishOutputs(bool only_if_changed);

  void publishPose(const gtsam::Pose3 & pose, const rclcpp::Time & stamp);

  /// @brief Publish on slam/odometry with the diagonal covariance odom_pose_cov_.
  void publishOdometry(const gtsam::Pose3 & pose, const rclcpp::Time & stamp);

  /// @brief Resolved autosave path ("" when autosave has nowhere to write).
  std::string autosavePath() const;

  void startPeriodicAutosave();

  /**
   * @brief While TRACKING: call every factor plugin's flush(), then run one tracking step that commits
   *        what they hold. Caller holds tick_mtx_.
   * @param wait False during shutdown: skip flush() and the wait for latch data.
   */
  void flushLocked(bool wait = true);

  /// @brief slam/save_map: save to the request's filepath, or map_save_directory_ when it is empty.
  void saveMapCallback(
    const std::shared_ptr<eidos_msgs::srv::SaveMap::Request> request,
    std::shared_ptr<eidos_msgs::srv::SaveMap::Response> response);

  /// @brief slam/load_map: accepted only while the node is inactive. The map becomes the prior map of
  ///        this and later activations, instead of map.load_path.
  void loadMapCallback(
    const std::shared_ptr<eidos_msgs::srv::LoadMap::Request> request,
    std::shared_ptr<eidos_msgs::srv::LoadMap::Response> response);

  StepScheduler step_scheduler_;  ///< Declared before registry_: the plugins hold a pointer to it.
  GraphOptimizer graph_optimizer_;
  InitSequencer init_sequencer_;
  MapManager map_manager_;
  PluginRegistry registry_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;  ///< Shared with the plugins.
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::atomic<SlamState> state_{SlamState::INITIALIZING};

  rclcpp::TimerBase::SharedPtr slam_timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;  ///< Wall clock; ros_time / on_data only.
  rclcpp::CallbackGroup::SharedPtr slam_callback_group_;
  std::thread step_thread_;  ///< on_data only: runs requested steps.
  std::mutex tick_mtx_;  ///< Held for a whole step; lifecycle transitions take it to wait one out.
  bool latch_wait_{true};  ///< waitForLatchData() may wait; false in the last step (tick_mtx_).
  bool ticking_enabled_{false};  ///< Set in on_activate, cleared in on_deactivate (tick_mtx_).
  std::chrono::steady_clock::time_point last_tick_wall_;  ///< End of the last periodic tick (tick_mtx_).
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};  ///< For throttling logs while ROS time stands still.

  rclcpp_lifecycle::LifecyclePublisher<eidos_msgs::msg::SlamStatus>::SharedPtr status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;

  rclcpp::Service<eidos_msgs::srv::SaveMap>::SharedPtr save_map_srv_;
  rclcpp::Service<eidos_msgs::srv::LoadMap>::SharedPtr load_map_srv_;

  bool has_published_{false};
  int64_t last_published_stamp_ns_{0};
  gtsam::Pose3 last_published_pose_;

  TrackingStart tracking_start_;  ///< How the current tracking session started.
  bool last_loop_closure_{false};  ///< Whether the latest optimization included a loop closure.
  uint64_t optimization_failures_{0};  ///< ISAM2 updates that threw and were rolled back.
  uint64_t dropped_factors_{0};  ///< Factors dropped because they named a key not in the graph.
  uint64_t tick_exceptions_{0};  ///< Exceptions caught in tick().
  std::string last_error_;  ///< Message of the latest optimization failure or tick exception.
  uint64_t bridged_states_{0};  ///< New states linked to the graph by a weak fallback factor.
  uint64_t graph_resets_{0};  ///< Failed updates after which the graph restarted empty.
  bool tracking_lost_{false};  ///< A factor plugin reports lost tracking; outputs are withheld.
  std::string tracking_lost_reason_;  ///< "<plugin>: <reason>" of each plugin reporting lost.
  double tracking_lost_since_{0.0};  ///< ROS time tracking_lost_ last became true.
  uint64_t lost_relocalizations_{0};  ///< Returns to RELOCALIZING after tracking was lost.
  MapManager::MemoryStats memory_stats_;  ///< Refreshed at most once a second.
  double process_rss_mb_{0.0};  ///< Process resident memory at the same refresh.
  std::chrono::steady_clock::time_point last_memory_refresh_{};

  std::set<std::string> declared_state_creators_;  ///< Plugins whose createsStates() is true.
  std::set<std::string> seen_state_creators_;  ///< Plugins that created a state since configure.

  bool anchor_next_state_{false};  ///< The next new state is the session's first: give it the prior.
  gtsam::SharedNoiseModel anchor_noise_;  ///< Prior on a session's first state (prior.pose_cov).

  gtsam::Key last_state_key_{0};
  double last_state_ts_{0.0};
  std::string last_state_owner_;
  bool has_last_state_{false};

  TickMode tick_mode_{TickMode::ROS_TIME};
  double on_data_latch_timeout_{0.2};  ///< s of ROS time a requested step waits for readyForLatch().
  bool allow_multiple_state_creators_{false};
  InitSequencer::TimeoutAction timeout_action_{InitSequencer::TimeoutAction::WAIT};
  double tracking_lost_relocalize_after_{0.0};  ///< s; 0 = stay TRACKING while lost.
  double slam_rate_;
  int update_iterations_;
  int correction_iterations_;
  int loop_closure_iterations_;
  std::string map_frame_;
  std::string base_link_frame_;
  std::string map_load_directory_;
  bool prior_map_fresh_{false};  ///< slam/load_map already loaded map_load_directory_.
  std::string map_save_directory_;
  bool autosave_on_exit_{true};
  std::string map_autosave_path_;
  std::atomic<uint64_t> map_generation_{0};  ///< Incremented whenever the map changes.
  std::atomic<uint64_t> saved_generation_{0};  ///< map_generation_ at the last successful save.
  std::atomic<int> session_count_{0};  ///< Activations so far (each starts a session).
  std::atomic<size_t> session_states_{0};  ///< States committed in the current session.
  int autosave_keep_{3};  ///< map.autosave_keep: session autosave files kept.
  double autosave_period_{0.0};  ///< map.autosave_period, s; 0 = off.
  rclcpp::CallbackGroup::SharedPtr autosave_callback_group_;
  rclcpp::TimerBase::SharedPtr autosave_timer_;
  std::mutex autosave_mtx_;  ///< Serialises map saves; guards the members below.
  std::chrono::steady_clock::time_point last_autosave_end_{};
  double last_autosave_seconds_{0.0};  ///< How long the last autosave took.
  int periodic_session_{0};  ///< Session that may still be saved periodically; 0 = none.
  int autosave_session_{0};  ///< Session whose autosave is at autosavePath().
  uint64_t unsaved_warned_generation_{0};  ///< map_generation_ of the last "not saved" warning.
  std::vector<double> odom_pose_cov_;
};

}  // namespace eidos
