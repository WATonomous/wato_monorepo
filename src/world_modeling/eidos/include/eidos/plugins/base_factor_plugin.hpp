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
#include <gtsam/nonlinear/Values.h>
#include <tf2_ros/buffer.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "eidos/core/parameters.hpp"
#include "eidos/core/step_scheduler.hpp"
#include "eidos/utils/lock_free_pose.hpp"
#include "eidos/utils/types.hpp"

namespace eidos
{

class MapManager;

/**
 * @brief Base class for plugins that turn sensor data into GTSAM factors.
 *
 * A plugin owns its subscriptions, publishers and state; EidosNode passes no sensor data between plugins.
 * Subclasses write poses with setMapPose() and setOdomPose() from their callbacks; getMapPose() and
 * getOdomPose() read them from any thread without blocking.
 *
 * Callback groups: each plugin gets one MutuallyExclusive group (callback_group_), so a slow callback such
 * as scan matching holds up a high-rate one such as IMU in it, and messages beyond the subscription's QoS
 * depth are lost. Give a high-rate subscription that only buffers data its own MutuallyExclusive group,
 * with a mutex on the buffer.
 */
class FactorPlugin
{
public:
  virtual ~FactorPlugin() = default;

  /// @brief Plugin instance name from the YAML configuration.
  const std::string & getName() const
  {
    return name_;
  }

  /**
   * @brief Store the shared resources, then call onInitialize(). PluginRegistry calls it once per plugin.
   *
   * @param tf Not owned; outlives the plugin.
   * @param callback_group MutuallyExclusive group for this plugin's subscriptions.
   * @param map_manager Not owned; outlives the plugin.
   * @param estimator_pose GraphOptimizer's latest optimized pose.
   * @param state EidosNode's current SlamState.
   */
  void initialize(
    const std::string & name,
    rclcpp_lifecycle::LifecycleNode::SharedPtr node,
    tf2_ros::Buffer * tf,
    rclcpp::CallbackGroup::SharedPtr callback_group,
    MapManager * map_manager,
    const LockFreePose * estimator_pose,
    const std::atomic<SlamState> * state)
  {
    name_ = name;
    node_ = node;
    tf_ = tf;
    callback_group_ = callback_group;
    map_manager_ = map_manager;
    estimator_pose_ = estimator_pose;
    state_ = state;
    onInitialize();
  }

  /// @brief Set the node's step scheduler for requestStep(). PluginRegistry calls it before initialize().
  void setStepScheduler(StepScheduler * scheduler)
  {
    step_scheduler_ = scheduler;
  }

  /**
   * @brief Declare parameters, create subscriptions and publishers. Called once, from initialize().
   *
   * Declare parameters with declareParameterOnce(): every configure creates the plugins anew, while node
   * parameters stay declared and node_->declare_parameter() would throw.
   */
  virtual void onInitialize() = 0;

  /// @brief Start processing. Called on activation, before the first SLAM step.
  virtual void activate() = 0;

  /**
   * @brief Stop publishing and processing. Called on deactivation.
   *
   * rclcpp cannot pause a subscription, so callbacks keep being dispatched afterwards. Every callback must
   * return at once while the plugin is inactive: check an atomic flag that deactivate() clears first. The
   * node then waits until no plugin callback is running.
   */
  virtual void deactivate() = 0;

  /**
   * @brief Release everything that can still call into this plugin, before it is destroyed.
   *
   * Reset every subscription, timer, service client and callback group the plugin created and join its
   * worker threads: a callback that is bound to a raw `this` and starts later would run on freed memory.
   * Called once, after deactivate() or after a failed configure, while no plugin callback that passed its
   * active check is running. Publishers and buffers may be released here too. The plugin is destroyed after
   * another wait for running callbacks.
   */
  virtual void onCleanup()
  {}

  /**
   * @brief Called every SLAM step. Return an empty result when there is nothing new.
   *
   * - With result.timestamp, a sensor time, set, the node creates a state with key at that time. A plugin
   *   that does this must also return true from createsStates().
   * - Without a timestamp the factors are added between existing keys and optimized at once. Use this for
   *   results that become ready in the background, such as a loop closure.
   *
   * While RELOCALIZING the node calls produceFactor(0, timestamp) to keep plugins running and discards the
   * result: deliver pending factors only while TRACKING.
   *
   * @param key Key the new state gets if this result creates one.
   * @param timestamp Current ROS time of the step, in s.
   */
  virtual StampedFactorResult produceFactor(gtsam::Key /*key*/, double /*timestamp*/)
  {
    return {};
  }

  /**
   * @brief Return factors on a new state, such as a GPS unary factor, or an empty result.
   *
   * Runs only in steps that create a state. Return results that do not concern the new state from
   * produceFactor() instead.
   *
   * @param timestamp Sensor time of the new state, in s.
   */
  virtual StampedFactorResult latchFactor(gtsam::Key /*key*/, double /*timestamp*/)
  {
    return {};
  }

  /**
   * @brief The overload the node calls; forwards to latchFactor(ctx.key, ctx.timestamp) by default.
   *
   * Override it when the factor depends on where the new state is: estimator_pose_ still holds the previous
   * state's pose during the latch, ctx.initial_pose is the new state's own initial estimate.
   */
  virtual StampedFactorResult latchFactor(const LatchContext & ctx)
  {
    return latchFactor(ctx.key, ctx.timestamp);
  }

  /**
   * @brief Whether this plugin's produceFactor() creates states.
   *
   * Called after onInitialize(), so it may depend on parameters. Eidos supports one state creator:
   * configuring fails with more than one, unless allow_multiple_state_creators is set.
   */
  virtual bool createsStates() const
  {
    return false;
  }

  /**
   * @brief Whether no message still on its way could change the factor this plugin would latch onto a
   *        state at `timestamp`.
   *
   * Only used with tick_mode on_data: before the latch the step waits until every plugin returns true, at
   * most on_data_latch_timeout s of ROS time, so that the latch does not depend on how far the subscriptions
   * had got. For example a GPS plugin returns true once it holds a fix stamped at or after `timestamp`, or
   * when no fix is expected. Must not block.
   *
   * @param timestamp Sensor time of the new state, in s.
   */
  virtual bool readyForLatch(double /*timestamp*/) const
  {
    return true;
  }

  /**
   * @brief Finish background work, so that the next produceFactor() or latchFactor() delivers its result.
   *
   * Called before the extra tracking step that precedes a map save. May block briefly.
   */
  virtual void flush()
  {}

  /**
   * @brief Report settings that contradict how the node is being started.
   *
   * Called on activation, after any prior map is loaded and before any plugin is activated. Return a
   * description of each contradiction that would leave the node tracking without usable output, for
   * example a front end that cannot use a prior map while one is loaded. The activation then fails with
   * these messages.
   */
  virtual std::vector<std::string> checkConfiguration(bool /*prior_map_loaded*/) const
  {
    return {};
  }

  /// @brief Whether the plugin has warmed up, for example detected that the IMU is stationary. WARMING_UP
  ///        lasts until every factor plugin returns true.
  virtual bool isReady() const
  {
    return true;
  }

  /// @brief Short reason why isReady() is false, for the log, such as "IMU stationary 0.4/1.0 s".
  virtual std::string notReadyReason() const
  {
    return "";
  }

  /**
   * @brief Why this plugin can no longer place the vehicle; std::nullopt while tracking is fine.
   *
   * Polled every step while TRACKING. A front end returns a reason once its estimate cannot be trusted, such
   * as after several failed scan matches in a row. While any plugin reports lost, the node publishes neither
   * slam/pose nor slam/odometry and shows the reasons on slam/status. Must not block.
   */
  virtual std::optional<std::string> trackingLost() const
  {
    return std::nullopt;
  }

  /**
   * @brief Called when a tracking session starts, with or without relocalization in a prior map.
   *
   * Every session has a new, empty graph. State keys are never reused, so drop per-key state here, such as
   * key maps and pending results: the node drops factors that name keys of an earlier session. The state
   * becomes TRACKING only after every plugin's onTrackingBegin() has returned.
   *
   * @param pose Start pose in the map frame.
   */
  virtual void onTrackingBegin(const gtsam::Pose3 & /*pose*/)
  {}

  /**
   * @brief The overload the node calls; forwards to onTrackingBegin(start.pose) by default.
   *
   * Override it to account for the motion between start.pose_stamp and the first scan after the hand-off.
   */
  virtual void onTrackingBegin(const TrackingStart & start)
  {
    onTrackingBegin(start.pose);
  }

  /**
   * @brief Called after every optimization that committed something.
   * @param values All optimized values.
   * @param graph_corrected The update held a loop closure or a correction such as GPS, so poses may have
   *        moved far.
   */
  virtual void onOptimizationComplete(const gtsam::Values & /*values*/, bool /*graph_corrected*/)
  {}

  /// @brief Latest map-frame pose, such as a scan match result. Any thread, non-blocking.
  std::optional<gtsam::Pose3> getMapPose() const
  {
    return map_pose_.load();
  }

  /// @brief Latest map-frame pose with the sensor time it was measured at, if the plugin gave one.
  std::optional<LockFreePose::Stamped> getMapPoseStamped() const
  {
    return map_pose_.loadStamped();
  }

  /// @brief Latest odom-frame pose, such as scan-to-scan odometry. Any thread, non-blocking.
  std::optional<gtsam::Pose3> getOdomPose() const
  {
    return odom_pose_.load();
  }

protected:
  /**
   * @brief Write the map-frame pose measured by the sensor data stamped @p stamp (s). Any thread.
   *
   * While the graph holds no state (localization), the node publishes it on slam/pose and slam/odometry,
   * once per stamp. Give it measurements only, never a start pose or a prediction.
   */
  void setMapPose(const gtsam::Pose3 & pose, double stamp)
  {
    map_pose_.store(pose, stamp);
  }

  /// @brief Write a map-frame pose without a stamp: the node never publishes it.
  void setMapPose(const gtsam::Pose3 & pose)
  {
    map_pose_.store(pose);
  }

  /// @brief Forget the map-frame pose, for example at the start of a tracking session.
  void clearMapPose()
  {
    map_pose_.clear();
  }

  /// @brief Write the odom-frame pose. Any thread.
  void setOdomPose(const gtsam::Pose3 & pose)
  {
    odom_pose_.store(pose);
  }

  /**
   * @brief Whether requestStep() is served (tick_mode on_data). Fixed for the life of the plugin.
   *
   * A plugin may then wait for what it would otherwise leave to timing, such as a submap rebuild before
   * the next scan, so that a bag replay gives the same result at any playback rate.
   */
  bool stepsOnData() const
  {
    return step_scheduler_ != nullptr && step_scheduler_->enabled();
  }

  /**
   * @brief Ask the node for a tracking step now instead of at the next periodic tick. Any thread.
   *
   * Call it right after the result to deliver is in place, such as the keyframe cached for produceFactor().
   * Only tick_mode on_data serves requests; in the other modes the next periodic tick picks the result up.
   *
   * @return Ticket for waitForStep(); 0 when the request is not served.
   */
  uint64_t requestStep()
  {
    return step_scheduler_ ? step_scheduler_->request() : 0;
  }

  /**
   * @brief Wait until the step requested with `ticket` has finished: the result was consumed and optimized,
   *        and onOptimizationComplete() returned.
   *
   * Do not hold a lock that any of the plugin's SLAM hooks takes: the step calls them on another thread. The
   * timeout also bounds how long the calling callback stalls.
   *
   * @return True if the step finished; false for ticket 0, on timeout, or when the node stops.
   */
  bool waitForStep(uint64_t ticket, std::chrono::milliseconds timeout)
  {
    return step_scheduler_ != nullptr && step_scheduler_->waitDone(ticket, timeout);
  }

  std::string name_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  tf2_ros::Buffer * tf_ = nullptr;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  MapManager * map_manager_ = nullptr;
  const LockFreePose * estimator_pose_ = nullptr;  ///< GraphOptimizer's latest optimized pose.
  const std::atomic<SlamState> * state_ = nullptr;

private:
  LockFreePose map_pose_;
  LockFreePose odom_pose_;
  StepScheduler * step_scheduler_ = nullptr;  ///< Owned by the node; outlives the plugin.
};

}  // namespace eidos
