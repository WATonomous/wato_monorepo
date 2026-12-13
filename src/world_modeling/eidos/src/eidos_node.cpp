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

#include "eidos/core/eidos_node.hpp"

#include <gtsam/inference/Symbol.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>

#include "eidos/core/autosave_files.hpp"
#include "eidos/core/parameters.hpp"
#include "eidos/core/process_memory.hpp"
#include "eidos/core/tick_commit.hpp"
#include "eidos/utils/conversions.hpp"

namespace eidos
{

using gtsam::symbol_shorthand::X;

namespace
{

/// Weak link for a new state that nothing else connects to the graph: sigmas 0.2 rad, 1 m.
gtsam::SharedNoiseModel bridgeNoise()
{
  return gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 0.2, 0.2, 0.2, 1.0, 1.0, 1.0).finished());
}

}  // namespace

EidosNode::EidosNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("eidos_node", options)
{
  RCLCPP_INFO(get_logger(), "EidosNode created (unconfigured)");
}

EidosNode::~EidosNode()
{
  stopStepThread();
}

// ==========================================================================
// Lifecycle
// ==========================================================================

EidosNode::CallbackReturn EidosNode::on_configure(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "\033[36m[CONFIGURING]\033[0m ...");

  // The listener's thread writes into the buffer, so an old listener (left by a failed configure)
  // must go before its buffer.
  tf_listener_.reset();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // No global "mode" param — plugin behavior is controlled by per-plugin config.
  declareParameterOnce(this, "slam_rate", 10.0);
  declareParameterOnce(this, "tick_mode", std::string("ros_time"));
  declareParameterOnce(this, "on_data_latch_timeout", 0.2);
  declareParameterOnce(this, "allow_multiple_state_creators", false);
  declareParameterOnce(this, "relocalization_timeout", 30.0);
  declareParameterOnce(this, "relocalization_timeout_action", std::string("wait"));
  declareParameterOnce(this, "tracking_lost_relocalize_after", 0.0);
  declareParameterOnce(this, "frames.map", std::string("map"));
  declareParameterOnce(this, "frames.base_link", std::string("base_footprint"));
  declareParameterOnce(this, "map.load_path", std::string(""));
  declareParameterOnce(this, "map.save_path", std::string(""));
  declareParameterOnce(this, "map.autosave_on_exit", true);
  declareParameterOnce(this, "map.autosave_path", std::string(""));
  declareParameterOnce(this, "map.autosave_keep", 3);
  declareParameterOnce(this, "map.autosave_period", 0.0);
  declareParameterOnce(this, "map.memory_budget_mb", 0);
  declareParameterOnce(this, "map.spill_directory", std::string(""));
  declareParameterOnce(this, "topics.odom_pose_cov", std::vector<double>{1.0, 1.0, 1.0, 0.1, 0.1, 0.1});

  // ISAM2 + prior params (read as locals, passed to GraphOptimizer::configure)
  declareParameterOnce(this, "isam2.relinearize_threshold", 0.1);
  declareParameterOnce(this, "isam2.relinearize_skip", 1);
  declareParameterOnce(this, "isam2.update_iterations", 2);
  declareParameterOnce(this, "isam2.correction_iterations", 5);
  declareParameterOnce(this, "isam2.loop_closure_iterations", 20);
  std::vector<double> prior_pose_cov;
  try {
    prior_pose_cov = declareNoiseParameter(
      this,
      "prior.pose_cov",
      std::vector<double>{1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2},
      "[x, y, z, roll, pitch, yaw] variances in m^2 and rad^2");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "\033[36m[CONFIGURING]\033[0m %s", e.what());
    return CallbackReturn::FAILURE;
  }
  // Prior on the first state of each session; GTSAM's Pose3 tangent order is [rot, trans].
  const auto & c = prior_pose_cov;
  anchor_noise_ =
    gtsam::noiseModel::Diagonal::Variances((gtsam::Vector(6) << c[3], c[4], c[5], c[0], c[1], c[2]).finished());

  // Plugin list params (read by PluginRegistry)
  declareParameterOnce(this, "factor_plugins", std::vector<std::string>{});
  declareParameterOnce(this, "relocalization_plugins", std::vector<std::string>{});
  declareParameterOnce(this, "visualization_plugins", std::vector<std::string>{});

  // Topic/service names
  declareParameterOnce(this, "topics.status", std::string("slam/status"));
  declareParameterOnce(this, "topics.odom", std::string("slam/odometry"));
  declareParameterOnce(this, "topics.pose", std::string("slam/pose"));
  declareParameterOnce(this, "topics.save_map_service", std::string("slam/save_map"));
  declareParameterOnce(this, "topics.load_map_service", std::string("slam/load_map"));

  // Read parameters

  get_parameter("slam_rate", slam_rate_);
  if (!std::isfinite(slam_rate_) || slam_rate_ <= 0.0) {
    RCLCPP_ERROR(get_logger(), "slam_rate must be a positive number of Hz, got %f", slam_rate_);
    return CallbackReturn::FAILURE;
  }
  std::string tick_mode_name;
  get_parameter("tick_mode", tick_mode_name);
  const auto tick_mode = parseTickMode(tick_mode_name);
  if (!tick_mode) {
    RCLCPP_ERROR(get_logger(), "tick_mode must be 'wall', 'ros_time' or 'on_data', got '%s'", tick_mode_name.c_str());
    return CallbackReturn::FAILURE;
  }
  tick_mode_ = *tick_mode;
  get_parameter("on_data_latch_timeout", on_data_latch_timeout_);
  get_parameter("allow_multiple_state_creators", allow_multiple_state_creators_);
  double relocalization_timeout;
  get_parameter("relocalization_timeout", relocalization_timeout);
  std::string timeout_action_name;
  get_parameter("relocalization_timeout_action", timeout_action_name);
  auto timeout_action = InitSequencer::parseTimeoutAction(timeout_action_name);
  if (!timeout_action) {
    RCLCPP_ERROR(
      get_logger(),
      "relocalization_timeout_action must be 'wait' or 'identity', got '%s'",
      timeout_action_name.c_str());
    return CallbackReturn::FAILURE;
  }
  get_parameter("tracking_lost_relocalize_after", tracking_lost_relocalize_after_);
  get_parameter("frames.map", map_frame_);
  get_parameter("frames.base_link", base_link_frame_);
  get_parameter("map.load_path", map_load_directory_);
  get_parameter("map.save_path", map_save_directory_);
  get_parameter("map.autosave_on_exit", autosave_on_exit_);
  get_parameter("map.autosave_path", map_autosave_path_);
  get_parameter("map.autosave_period", autosave_period_);
  {
    int64_t keep = 3;
    get_parameter("map.autosave_keep", keep);
    if (keep < 1 || keep > 1000) {
      RCLCPP_ERROR(
        get_logger(),
        "map.autosave_keep must be between 1 and 1000 (session autosave files kept), got %lld",
        static_cast<long long>(keep));  // NOLINT(runtime/int)
      return CallbackReturn::FAILURE;
    }
    autosave_keep_ = static_cast<int>(keep);
  }
  if (autosave_on_exit_) {
    const std::string autosave_path = autosavePath();
    if (autosave_path.empty()) {
      RCLCPP_INFO(get_logger(), "Map autosave off: neither map.autosave_path nor map.save_path is set");
    } else if (autosave_keep_ > 1) {
      RCLCPP_INFO(
        get_logger(),
        "Map autosave on deactivate/shutdown/exit to: %s (earlier sessions kept as %s ... %s)",
        autosave_path.c_str(),
        olderAutosavePath(autosave_path, 1).c_str(),
        olderAutosavePath(autosave_path, autosave_keep_ - 1).c_str());
    } else {
      RCLCPP_INFO(
        get_logger(),
        "Map autosave on deactivate/shutdown/exit to: %s (replaced by each session)",
        autosave_path.c_str());
    }
  }
  get_parameter("topics.odom_pose_cov", odom_pose_cov_);

  // Configure GraphOptimizer (ISAM2 relinearization + prior)
  double relinearize_threshold;
  int relinearize_skip;
  get_parameter("isam2.relinearize_threshold", relinearize_threshold);
  get_parameter("isam2.relinearize_skip", relinearize_skip);
  graph_optimizer_.configure(get_logger(), relinearize_threshold, relinearize_skip, prior_pose_cov);
  map_manager_.configure(get_logger());

  // Set before any loadMap(), so that a prior map is loaded on demand. Session data beyond the budget
  // goes to a temporary file in map.spill_directory.
  int64_t memory_budget_mb = 0;
  get_parameter("map.memory_budget_mb", memory_budget_mb);
  if (memory_budget_mb < 0) {
    RCLCPP_ERROR(
      get_logger(),
      "map.memory_budget_mb must be >= 0 (0 = no budget), got %lld",
      static_cast<long long>(memory_budget_mb));  // NOLINT(runtime/int)
    return CallbackReturn::FAILURE;
  }
  std::string spill_directory;
  get_parameter("map.spill_directory", spill_directory);
  map_manager_.setMemoryBudget(static_cast<std::size_t>(memory_budget_mb) * 1024 * 1024, spill_directory);

  // Iteration counts (owned by the node, passed to optimizer per call)
  get_parameter("isam2.update_iterations", update_iterations_);
  get_parameter("isam2.correction_iterations", correction_iterations_);
  get_parameter("isam2.loop_closure_iterations", loop_closure_iterations_);

  // Load the plugins. An invalid plugin configuration fails the transition.
  step_scheduler_.setEnabled(tick_mode_ == TickMode::ON_DATA);
  registry_.setStepScheduler(&step_scheduler_);
  if (!registry_.loadAll(
        shared_from_this(),
        tf_buffer_.get(),
        &map_manager_,
        &graph_optimizer_.getOptimizedPose(),
        &state_,
        &graph_optimizer_.getOptimizedValues()))
  {
    RCLCPP_ERROR(get_logger(), "\033[36m[CONFIGURING]\033[0m Invalid plugin configuration (see errors above)");
    return CallbackReturn::FAILURE;
  }

  if (!checkDeclaredStateCreators()) {
    registry_.clear();
    return CallbackReturn::FAILURE;
  }

  // Configure InitSequencer
  init_sequencer_.configure(
    get_logger(),
    &state_,
    &registry_,
    &map_manager_,
    relocalization_timeout,
    *timeout_action,
    [this](const TrackingStart & start) { beginTracking(start); },
    get_clock());
  timeout_action_ = *timeout_action;

  // Publishers
  std::string status_topic, odom_topic, pose_topic;
  get_parameter("topics.status", status_topic);
  get_parameter("topics.odom", odom_topic);
  get_parameter("topics.pose", pose_topic);

  status_pub_ = create_publisher<eidos_msgs::msg::SlamStatus>(status_topic, 10);
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);
  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic, 10);

  // Services
  std::string save_svc, load_svc;
  get_parameter("topics.save_map_service", save_svc);
  get_parameter("topics.load_map_service", load_svc);

  save_map_srv_ = create_service<eidos_msgs::srv::SaveMap>(
    save_svc, std::bind(&EidosNode::saveMapCallback, this, std::placeholders::_1, std::placeholders::_2));
  load_map_srv_ = create_service<eidos_msgs::srv::LoadMap>(
    load_svc, std::bind(&EidosNode::loadMapCallback, this, std::placeholders::_1, std::placeholders::_2));

  reportUnusedParameters();

  RCLCPP_INFO(get_logger(), "\033[36m[CONFIGURED]\033[0m");
  return CallbackReturn::SUCCESS;
}

void EidosNode::reportUnusedParameters()
{
  // ROS silently ignores configured parameters that nothing declares: report them. The block of a
  // plugin that is configured but not listed is expected to be unused and only gets an INFO line.
  std::vector<std::string> unused_keys;
  for (const auto & entry : get_node_parameters_interface()->get_parameter_overrides()) {
    if (!has_parameter(entry.first)) unused_keys.push_back(entry.first);
  }
  std::set<std::string> loaded;
  for (const auto & p : registry_.factor_plugins) loaded.insert(p->getName());
  for (const auto & p : registry_.reloc_plugins) loaded.insert(p->getName());
  for (const auto & p : registry_.vis_plugins) loaded.insert(p->getName());
  const UnusedParameters unused = classifyUnusedParameters(unused_keys, loaded);
  if (!unused.unloaded_blocks.empty()) {
    std::string blocks;
    for (const auto & [block, count] : unused.unloaded_blocks) {
      blocks += (blocks.empty() ? "" : ", ") + block + " (" + std::to_string(count) + " parameters)";
    }
    RCLCPP_INFO(
      get_logger(),
      "\033[36m[CONFIGURING]\033[0m Configured but not loaded (not listed in factor_plugins, "
      "relocalization_plugins or visualization_plugins): %s",
      blocks.c_str());
  }
  if (!unused.unknown.empty()) {
    std::string keys;
    for (const auto & key : unused.unknown) keys += (keys.empty() ? "" : ", ") + key;
    RCLCPP_WARN(
      get_logger(),
      "\033[36m[CONFIGURING]\033[0m %zu configured parameter(s) are not used by eidos_node or its plugins "
      "(misspelled or obsolete?): %s",
      unused.unknown.size(),
      keys.c_str());
  }
}

EidosNode::CallbackReturn EidosNode::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "\033[36m[ACTIVATING]\033[0m ...");

  // A configured map that cannot be loaded fails the activation: continuing would start localization
  // at the origin of a map the vehicle is not in.
  if (!map_load_directory_.empty() && !prior_map_fresh_) {
    if (!map_manager_.loadMap(map_load_directory_)) {
      RCLCPP_ERROR(
        get_logger(),
        "\033[36m[ACTIVATING]\033[0m Failed to load prior map (missing or unreadable): %s",
        map_load_directory_.c_str());
      return CallbackReturn::FAILURE;
    }
    RCLCPP_INFO(get_logger(), "\033[36m[ACTIVATING]\033[0m Loaded prior map from: %s", map_load_directory_.c_str());
  } else if (map_load_directory_.empty() && map_manager_.hasPriorMap()) {
    map_manager_.reset();  // left from an earlier configuration
  }
  prior_map_fresh_ = false;
  if (map_manager_.hasPriorMap() && map_manager_.numKeyframes() == 0) {
    RCLCPP_ERROR(
      get_logger(), "\033[36m[ACTIVATING]\033[0m Prior map has no keyframes: %s", map_load_directory_.c_str());
    return CallbackReturn::FAILURE;
  }
  // Let plugins reject combinations that would track with no usable output.
  {
    const bool prior_map = map_manager_.hasPriorMap();
    std::vector<std::string> problems;
    for (auto & p : registry_.factor_plugins) {
      for (auto & msg : p->checkConfiguration(prior_map)) problems.push_back(p->getName() + ": " + msg);
    }
    for (auto & p : registry_.reloc_plugins) {
      for (auto & msg : p->checkConfiguration(prior_map)) problems.push_back(p->getName() + ": " + msg);
    }
    if (!problems.empty()) {
      for (const auto & msg : problems) {
        RCLCPP_ERROR(get_logger(), "\033[36m[ACTIVATING]\033[0m Invalid configuration: %s", msg.c_str());
      }
      return CallbackReturn::FAILURE;
    }
  }
  if (map_manager_.hasPriorMap() && registry_.reloc_plugins.empty()) {
    if (timeout_action_ == InitSequencer::TimeoutAction::WAIT) {
      RCLCPP_ERROR(
        get_logger(),
        "\033[36m[ACTIVATING]\033[0m A prior map is loaded but no relocalization plugin is configured: "
        "with relocalization_timeout_action 'wait' tracking would never start");
      return CallbackReturn::FAILURE;
    }
    RCLCPP_WARN(
      get_logger(),
      "\033[36m[ACTIVATING]\033[0m A prior map is loaded but no relocalization plugin is configured: "
      "tracking will start at the map origin after relocalization_timeout");
  }

  // Every activation starts a new tracking session in a new frame. Drop the keyframes of the previous
  // session (prior-map keyframes stay), so that submaps, loop closures and saves do not mix two frames.
  if (map_generation_.load() != saved_generation_.load()) {
    RCLCPP_ERROR(
      get_logger(),
      "\033[36m[ACTIVATING]\033[0m The previous session's map changes were never saved and are discarded now "
      "(enable map.autosave_on_exit with a save path, or call slam/save_map before activating)");
  }
  const size_t dropped_keyframes = map_manager_.clearSession();
  if (dropped_keyframes > 0) {
    RCLCPP_INFO(
      get_logger(),
      "\033[36m[ACTIVATING]\033[0m New session: dropped %zu keyframe(s) of the previous one (%d prior-map "
      "keyframe(s) kept)",
      dropped_keyframes,
      map_manager_.numKeyframes());
  }
  saved_generation_.store(map_generation_.load());  // nothing of this session to save yet
  session_states_.store(0);
  ++session_count_;

  tracking_start_ = TrackingStart{};
  last_loop_closure_ = false;
  init_sequencer_.reset();
  RCLCPP_INFO(get_logger(), "\033[33m[WARMING_UP]\033[0m Waiting for plugins...");

  // Activate publishers
  status_pub_->on_activate();
  pose_pub_->on_activate();
  odom_pub_->on_activate();

  // Re-arm relocalization that an earlier deactivation cancelled.
  for (auto & plugin : registry_.reloc_plugins) plugin->clearCancel();
  registry_.activateAll();

  startTicking();
  startPeriodicAutosave();
  if (tick_mode_ == TickMode::ON_DATA) {
    stopStepThread();  // a joinable std::thread must not be overwritten
    step_scheduler_.start();
    step_thread_ = std::thread(&EidosNode::stepLoop, this);
  }
  RCLCPP_INFO(
    get_logger(),
    "\033[36m[ACTIVATING]\033[0m SLAM tick: %s, %.1f Hz%s",
    toString(tick_mode_),
    slam_rate_,
    tick_mode_ == TickMode::ON_DATA ? " plus a step on every plugin request" : "");

  RCLCPP_INFO(get_logger(), "\033[36m[ACTIVATED]\033[0m");
  return CallbackReturn::SUCCESS;
}

EidosNode::CallbackReturn EidosNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  const auto wait_start = std::chrono::steady_clock::now();
  cancelRelocalization();
  slam_timer_->cancel();
  if (watchdog_timer_) watchdog_timer_->cancel();
  if (autosave_timer_) autosave_timer_->cancel();
  stopStepThread();
  {
    // cancel() does not wait for a tick that is already running. Wait for it here, so that plugin
    // deactivate() never overlaps another plugin hook.
    std::lock_guard<std::mutex> lock(tick_mtx_);
    const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - wait_start).count();
    if (waited > 0.1) {
      RCLCPP_INFO(get_logger(), "\033[36m[DEACTIVATING]\033[0m Waited %.3f s for the running SLAM tick", waited);
    }
    if (ticking_enabled_) flushLocked();  // commit finished background work before the autosave
    ticking_enabled_ = false;
  }
  // Plugins stop before the save: their callbacks and workers no longer compete for the map store's
  // lock, and nothing they produce now could be saved.
  registry_.deactivateAll();
  autosave("deactivate");

  status_pub_->on_deactivate();
  pose_pub_->on_deactivate();
  odom_pub_->on_deactivate();

  RCLCPP_INFO(get_logger(), "\033[36m[DEACTIVATED]\033[0m");
  return CallbackReturn::SUCCESS;
}

EidosNode::CallbackReturn EidosNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  // Dependency order: the plugins hold raw pointers to the TF buffer and the map store, and the TF
  // listener's thread writes into the buffer.
  stopStepThread();
  slam_timer_.reset();
  watchdog_timer_.reset();
  slam_callback_group_.reset();
  autosave_timer_.reset();
  autosave_callback_group_.reset();
  registry_.clear();
  save_map_srv_.reset();
  load_map_srv_.reset();
  status_pub_.reset();
  odom_pub_.reset();
  pose_pub_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  prior_map_fresh_ = false;  // the next configure reads map.load_path again
  RCLCPP_INFO(get_logger(), "\033[36m[CLEANED UP]\033[0m");
  return CallbackReturn::SUCCESS;
}

EidosNode::CallbackReturn EidosNode::on_shutdown(const rclcpp_lifecycle::State & previous)
{
  // Shutdown can come straight from ACTIVE.
  haltTicking();
  if (previous.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    registry_.deactivateAll();
    status_pub_->on_deactivate();
    pose_pub_->on_deactivate();
    odom_pub_->on_deactivate();
  }
  autosave("shutdown");
  RCLCPP_INFO(get_logger(), "\033[36m[SHUTDOWN]\033[0m");
  return CallbackReturn::SUCCESS;
}

// ==========================================================================
// SLAM Loop + State Machine
// ==========================================================================

void EidosNode::tick()
{
  std::lock_guard<std::mutex> lock(tick_mtx_);
  if (!ticking_enabled_) return;  // timer fired just before on_deactivate cancelled it
  step(true);
  publishStatus();
  last_tick_wall_ = std::chrono::steady_clock::now();
}

// ==========================================================================
// Tracking Transition
// ==========================================================================

void EidosNode::beginTracking(const TrackingStart & start)
{
  const gtsam::Pose3 & initial_pose = start.pose;
  tracking_start_ = start;
  RCLCPP_INFO(
    get_logger(),
    "\033[32m[TRACKING]\033[0m Beginning at pos=(%.2f,%.2f,%.2f) rpy=(%.2f,%.2f,%.2f)°",
    initial_pose.translation().x(),
    initial_pose.translation().y(),
    initial_pose.translation().z(),
    initial_pose.rotation().roll() * 180.0 / M_PI,
    initial_pose.rotation().pitch() * 180.0 / M_PI,
    initial_pose.rotation().yaw() * 180.0 / M_PI);

  graph_optimizer_.reset();

  // State keys are never reused: the index only grows within the process and starts above every
  // prior-map key, so no stored keyframe and no stale plugin factor can alias a key of this session.
  uint64_t first_free_index = 0;
  for (auto key : map_manager_.getKeyList()) {
    const gtsam::Symbol symbol(key);
    if (symbol.chr() == 'x') first_free_index = std::max<uint64_t>(first_free_index, symbol.index() + 1);
  }
  graph_optimizer_.reserveStateIndices(first_free_index);
  anchor_next_state_ = true;
  has_last_state_ = false;
  last_state_key_ = 0;
  last_state_ts_ = 0.0;
  last_state_owner_.clear();
  has_published_ = false;
  tracking_lost_ = false;
  tracking_lost_reason_.clear();

  // Lets relocalization plugins stop their searches and release their memory.
  for (auto & plugin : registry_.reloc_plugins) {
    plugin->onRelocalizationEnd();
  }

  // Publish TRACKING last: plugin callbacks gate on state_ == TRACKING with an acquire load, so this
  // release store makes everything onTrackingBegin() wrote visible to them.
  for (auto & plugin : registry_.factor_plugins) {
    plugin->onTrackingBegin(start);
  }
  state_.store(SlamState::TRACKING, std::memory_order_release);
}

bool EidosNode::handleTracking(double timestamp)
{
  // A state whose creator gives no initial estimate starts at the latest optimized pose, or at the
  // session's start pose before the first optimization.
  const gtsam::Pose3 fallback_pose = graph_optimizer_.getOptimizedPose().load().value_or(tracking_start_.pose);
  std::function<void(const TickInput::State &)> before_latch;
  if (tick_mode_ == TickMode::ON_DATA && on_data_latch_timeout_ > 0.0 && latch_wait_) {
    before_latch = [this](const TickInput::State & state) { waitForLatchData(state.timestamp); };
  }
  CollectedTick collected =
    collectTick(registry_.factor_plugins, graph_optimizer_, timestamp, fallback_pose, before_latch);
  TickInput & input = collected.input;
  for (const auto & [owner, key] : collected.replaced_initial) {
    RCLCPP_WARN(
      get_logger(),
      "\033[32m[TRACKING]\033[0m '%s' gave a non-finite initial pose for %s; using the latest estimate",
      owner.c_str(),
      gtsam::DefaultKeyFormatter(key).c_str());
  }
  checkStateCreators(input.states);

  // Nothing to optimize. Publish only if the output changed: repeating the last pose with its old stamp
  // makes a consumer rewind and fuse the same measurement again.
  if (input.states.empty() && input.factors.empty()) {
    publishOutputs(true);
    return false;
  }

  // commitTick() drops factors with unknown keys, anchors the session's first state, connects every new
  // state, and retries with fewer factors when an update fails.
  TickPolicy policy;
  policy.anchor_due = anchor_next_state_;
  policy.anchor_noise = anchor_noise_;
  policy.bridge_noise = bridgeNoise();
  if (has_last_state_) policy.last_state = last_state_key_;
  policy.update_iterations = update_iterations_;
  policy.correction_iterations = correction_iterations_;
  policy.loop_closure_iterations = loop_closure_iterations_;
  TickOutcome outcome = commitTick(graph_optimizer_, input, policy);

  for (const auto & [owner, key] : outcome.dropped) {
    ++dropped_factors_;
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "\033[32m[TRACKING]\033[0m Dropping a factor from '%s': key %s is not in the graph (%lu dropped so far)",
      owner.c_str(),
      gtsam::DefaultKeyFormatter(key).c_str(),
      static_cast<unsigned long>(dropped_factors_));  // NOLINT(runtime/int)
  }
  if (!outcome.errors.empty()) {
    optimization_failures_ += outcome.errors.size();
    last_error_ = outcome.errors.back();
  }
  if (outcome.graph_cleared) {
    // Not even the graph from before the failed update could be rebuilt. Every earlier key is gone: the
    // next committed state anchors a new graph at its own estimate.
    ++graph_resets_;
    anchor_next_state_ = true;
    has_last_state_ = false;
    RCLCPP_ERROR(
      get_logger(),
      "\033[31m[TRACKING]\033[0m The graph had to be cleared after a failed update; tracking continues in a new "
      "graph from the current estimate (earlier keyframes are no longer optimized): %s",
      last_error_.c_str());
  }
  if (outcome.nothing_to_commit) {
    publishOutputs(true);
    return false;
  }
  if (!outcome.optimized) {
    // Only a tick without new states gets here: a new state is always committed, at worst by a bridge.
    RCLCPP_ERROR(
      get_logger(),
      "\033[32m[TRACKING]\033[0m Optimization failed; this tick's %zu factor(s) were dropped: %s",
      input.factors.size(),
      last_error_.c_str());
    return false;
  }
  if (outcome.committed == TickOutcome::Commit::CREATORS) {
    RCLCPP_WARN(
      get_logger(),
      "\033[32m[TRACKING]\033[0m Optimization failed; kept the state creators' factors and dropped this tick's "
      "latched/standalone ones: %s",
      last_error_.c_str());
  } else if (outcome.committed == TickOutcome::Commit::BRIDGES) {
    RCLCPP_ERROR(
      get_logger(),
      "\033[32m[TRACKING]\033[0m Optimization failed even with the state creators' factors only; linked the %zu new "
      "state(s) to the previous one with weak fallback factors: %s",
      input.states.size(),
      last_error_.c_str());
  }
  if (outcome.bridged_states > 0) {
    bridged_states_ += outcome.bridged_states;
    if (outcome.committed != TickOutcome::Commit::BRIDGES) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "\033[32m[TRACKING]\033[0m %zu new state(s) had no factor connecting them to the graph; linked to the "
        "previous state with a weak fallback factor (%lu so far)",
        outcome.bridged_states,
        static_cast<unsigned long>(bridged_states_));  // NOLINT(runtime/int)
    }
  }
  if (outcome.anchored) anchor_next_state_ = false;
  last_loop_closure_ = outcome.loop_closure;
  const gtsam::Values & optimized = *outcome.optimized;

  // One call, because slam/save_map may run meanwhile and must not see a half-updated map.
  std::vector<MapManager::NewKeyframe> keyframes;
  for (const auto & s : input.states) {
    gtsam::Pose3 pose = optimized.exists(s.key) ? optimized.at<gtsam::Pose3>(s.key) : gtsam::Pose3::Identity();
    keyframes.push_back({s.key, gtsamPose3ToPoseType(pose, s.timestamp), s.owner});
  }
  map_manager_.applyOptimization(outcome.factors, outcome.owners, optimized, keyframes);
  session_states_.fetch_add(input.states.size());
  map_generation_.fetch_add(1);

  // Notify plugins of optimization result (re-anchor GICP guess, rebuild submap, etc.)
  for (auto & plugin : registry_.factor_plugins) {
    plugin->onOptimizationComplete(optimized, outcome.loop_closure || outcome.correction);
  }

  // Track latest state for cross-plugin bridging
  if (!input.states.empty()) {
    const auto & last = input.states.back();
    last_state_key_ = last.key;
    last_state_ts_ = last.timestamp;
    last_state_owner_ = last.owner;
    has_last_state_ = true;
  }

  const gtsam::Key latest_key = input.states.empty() ? last_state_key_ : input.states.back().key;
  if (optimized.exists(latest_key)) {
    const gtsam::Point3 p = optimized.at<gtsam::Pose3>(latest_key).translation();
    RCLCPP_INFO(
      get_logger(),
      "\033[32m[TRACKING]\033[0m states=%zu factors=%zu pos=(%.3f, %.3f, %.3f)",
      input.states.size(),
      outcome.factors.size(),
      p.x(),
      p.y(),
      p.z());
  }

  publishOutputs(false);
  return true;
}

// ==========================================================================
// Publishing
// ==========================================================================

void EidosNode::publishStatus()
{
  if (!status_pub_->is_activated()) return;

  eidos_msgs::msg::SlamStatus msg;
  msg.header.stamp = now();
  msg.state = static_cast<uint8_t>(state_.load(std::memory_order_acquire));
  msg.current_state_index = static_cast<int>(graph_optimizer_.getNextStateIndex());
  msg.num_keyframes = map_manager_.numKeyframes();
  msg.num_factors = graph_optimizer_.numFactors();
  msg.loop_closure_detected = last_loop_closure_;

  msg.init_source = static_cast<uint8_t>(tracking_start_.source);
  msg.prior_map_loaded = map_manager_.hasPriorMap();
  msg.relocalization_timed_out = init_sequencer_.relocalizationTimedOut();
  msg.relocalization_plugin = tracking_start_.relocalization_plugin;
  msg.relocalization_fitness = tracking_start_.relocalization_fitness;
  msg.relocalization_keyframe = tracking_start_.relocalization_keyframe;

  msg.optimization_failures = static_cast<uint32_t>(optimization_failures_);
  msg.dropped_factors = static_cast<uint32_t>(dropped_factors_);
  msg.tick_exceptions = static_cast<uint32_t>(tick_exceptions_);
  msg.last_error = last_error_;
  msg.bridged_states = static_cast<uint32_t>(bridged_states_);
  msg.graph_resets = static_cast<uint32_t>(graph_resets_);
  msg.tracking_lost = tracking_lost_;
  msg.tracking_lost_reason = tracking_lost_reason_;
  msg.lost_relocalizations = static_cast<uint32_t>(lost_relocalizations_);

  // memoryStats() walks the whole store under its lock: at most once a second.
  const auto wall_now = std::chrono::steady_clock::now();
  if (wall_now - last_memory_refresh_ >= std::chrono::seconds(1)) {
    last_memory_refresh_ = wall_now;
    memory_stats_ = map_manager_.memoryStats();
    process_rss_mb_ = static_cast<double>(processResidentBytes().value_or(0)) / (1024.0 * 1024.0);
  }
  msg.keyframe_data_mb = static_cast<double>(memory_stats_.resident_bytes) / (1024.0 * 1024.0);
  msg.keyframe_data_entries = static_cast<uint32_t>(memory_stats_.data_entries);
  msg.keyframe_data_evicted = static_cast<uint32_t>(memory_stats_.evicted_entries);
  msg.process_rss_mb = process_rss_mb_;

  for (auto & p : registry_.factor_plugins) msg.active_factor_plugins.push_back(p->getName());
  for (auto & p : registry_.reloc_plugins) msg.active_relocalization_plugins.push_back(p->getName());

  status_pub_->publish(msg);
}

std::optional<LockFreePose::Stamped> EidosNode::getCurrentPose() const
{
  if (has_last_state_) {
    if (auto pose = graph_optimizer_.getOptimizedPose().load()) return LockFreePose::Stamped{*pose, last_state_ts_};
  }
  for (auto & p : registry_.factor_plugins) {
    auto map_pose = p->getMapPoseStamped();
    if (map_pose && map_pose->stamp) return map_pose;
  }
  return std::nullopt;
}

void EidosNode::publishOutputs(bool only_if_changed)
{
  if (tracking_lost_) return;
  const auto current = getCurrentPose();
  if (!current) return;

  const rclcpp::Time stamp(static_cast<int64_t>(*current->stamp * 1e9), RCL_ROS_TIME);

  // A plugin's measurement is published once: without a new match there is no new output.
  if (
    (only_if_changed || !has_last_state_) && has_published_ && stamp.nanoseconds() == last_published_stamp_ns_ &&
    current->pose.equals(last_published_pose_, 0.0))
  {
    return;
  }

  publishPose(current->pose, stamp);
  publishOdometry(current->pose, stamp);
  has_published_ = true;
  last_published_stamp_ns_ = stamp.nanoseconds();
  last_published_pose_ = current->pose;
}

void EidosNode::publishPose(const gtsam::Pose3 & pose, const rclcpp::Time & stamp)
{
  if (!pose_pub_->is_activated()) return;

  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = map_frame_;

  auto q = pose.rotation().toQuaternion();
  msg.pose.position.x = pose.translation().x();
  msg.pose.position.y = pose.translation().y();
  msg.pose.position.z = pose.translation().z();
  msg.pose.orientation.x = q.x();
  msg.pose.orientation.y = q.y();
  msg.pose.orientation.z = q.z();
  msg.pose.orientation.w = q.w();

  pose_pub_->publish(msg);
}

void EidosNode::publishOdometry(const gtsam::Pose3 & pose, const rclcpp::Time & stamp)
{
  if (!odom_pub_->is_activated()) return;

  nav_msgs::msg::Odometry msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = map_frame_;
  msg.child_frame_id = base_link_frame_;

  auto q = pose.rotation().toQuaternion();
  msg.pose.pose.position.x = pose.translation().x();
  msg.pose.pose.position.y = pose.translation().y();
  msg.pose.pose.position.z = pose.translation().z();
  msg.pose.pose.orientation.x = q.x();
  msg.pose.pose.orientation.y = q.y();
  msg.pose.pose.orientation.z = q.z();
  msg.pose.pose.orientation.w = q.w();

  for (size_t i = 0; i < odom_pose_cov_.size() && i < 6; i++) {
    msg.pose.covariance[i * 7] = odom_pose_cov_[i];
  }

  odom_pub_->publish(msg);
}

// ==========================================================================
// Services
// ==========================================================================

void EidosNode::saveMapCallback(
  const std::shared_ptr<eidos_msgs::srv::SaveMap::Request> request,
  std::shared_ptr<eidos_msgs::srv::SaveMap::Response> response)
{
  std::string path = request->filepath.empty() ? map_save_directory_ : request->filepath;
  if (path.empty()) {
    response->success = false;
    response->message = "No path given: request.filepath is empty and map.save_path is not set";
    RCLCPP_ERROR(get_logger(), "\033[36m[SAVE]\033[0m %s", response->message.c_str());
    return;
  }
  RCLCPP_INFO(get_logger(), "\033[36m[SAVE]\033[0m Saving map to: %s", path.c_str());

  try {
    {
      // Commit finished background work, e.g. a loop closure that no further keyframe would deliver.
      std::lock_guard<std::mutex> lock(tick_mtx_);
      if (ticking_enabled_) flushLocked();
    }
    std::lock_guard<std::mutex> lock(autosave_mtx_);  // after a running periodic autosave
    const uint64_t generation = map_generation_.load();
    const bool ok = map_manager_.saveMap(path, request->allow_empty);
    if (ok) saved_generation_.store(generation);
    response->success = ok;
    response->message = ok ? "Map saved to " + path
                           : "Failed to save map to " + path +
                               (map_manager_.numKeyframes() == 0 && !request->allow_empty
                                  ? " (the map has no keyframe; set allow_empty to save it anyway)"
                                  : " (see the node log)");
  } catch (const std::exception & e) {
    response->success = false;
    response->message = std::string("Failed to save map: ") + e.what();
    RCLCPP_ERROR(get_logger(), "\033[36m[SAVE]\033[0m %s", response->message.c_str());
  }
}

void EidosNode::loadMapCallback(
  const std::shared_ptr<eidos_msgs::srv::LoadMap::Request> request,
  std::shared_ptr<eidos_msgs::srv::LoadMap::Response> response)
{
  // Loading replaces the keyframe store, of which an active node's tick, workers and plugin threads
  // hold indices and snapshots.
  if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    response->success = false;
    response->num_keyframes = map_manager_.numKeyframes();
    response->message = "load_map is only accepted while the node is inactive: deactivate it, load, then activate";
    RCLCPP_WARN(
      get_logger(),
      "\033[36m[LOAD]\033[0m Refused (node is %s): %s",
      get_current_state().label().c_str(),
      request->filepath.c_str());
    return;
  }
  // The file would replace the only copy of the session (e.g. after a failed autosave on deactivate).
  if (map_generation_.load() != saved_generation_.load()) {
    response->success = false;
    response->num_keyframes = map_manager_.numKeyframes();
    response->message = "The last session's map is not saved and would be lost: call slam/save_map first";
    RCLCPP_ERROR(
      get_logger(), "\033[36m[LOAD]\033[0m Refused %s: %s", request->filepath.c_str(), response->message.c_str());
    return;
  }

  RCLCPP_INFO(get_logger(), "\033[36m[LOAD]\033[0m Loading map from: %s", request->filepath.c_str());

  try {
    // MapManager keeps the current store when the file cannot be loaded.
    const bool ok = map_manager_.loadMap(request->filepath) && map_manager_.numKeyframes() > 0;
    if (ok) {
      map_load_directory_ = request->filepath;
      prior_map_fresh_ = true;
    }
    response->success = ok;
    response->num_keyframes = map_manager_.numKeyframes();
    response->message = ok ? "Map loaded; it is used from the next activation"
                           : "Failed to load map (missing, unreadable or no keyframes); the current map is kept";
  } catch (const std::exception & e) {
    response->success = false;
    response->num_keyframes = map_manager_.numKeyframes();
    response->message = std::string("Failed to load map: ") + e.what();
    RCLCPP_ERROR(get_logger(), "\033[36m[LOAD]\033[0m %s", response->message.c_str());
  }
}

}  // namespace eidos
