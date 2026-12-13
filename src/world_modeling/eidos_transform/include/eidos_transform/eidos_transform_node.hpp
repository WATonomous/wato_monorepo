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
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <array>
#include <atomic>
#include <deque>
#include <Eigen/Core>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>

#include "eidos_msgs/srv/predict_relative_transform.hpp"
#include "eidos_transform/ekf_model_plugin.hpp"
#include "eidos_transform/measurement_utils.hpp"
#include "eidos_transform/pose_history.hpp"

namespace eidos_transform
{

/**
 * @brief Unified measurement source descriptor.
 *
 * Supports both nav_msgs/Odometry and sensor_msgs/Imu topics via the
 * `type` field. Can appear in odom_sources, map_sources, or both.
 */
struct MeasurementSource
{
  std::string name;
  std::string type = "odom";  ///< "odom" or "imu"
  std::string topic;

  // ---- Common: per-DOF masks and noise ----
  std::array<bool, 6> pose_mask = {false, false, false, false, false, false};
  std::array<bool, 6> twist_mask = {false, false, false, false, false, false};
  gtsam::Vector6 pose_noise = gtsam::Vector6::Ones();
  gtsam::Vector6 twist_noise = gtsam::Vector6::Ones();
  UpdateOptions update_options;  ///< outlier_threshold (opt-in robust update), applied to every update of this source
  /// With outlier_threshold: this many consecutive outlier poses that agree are a jump, fused without the gate
  /// (0: never)
  int outlier_accept_after = 0;
  ConsecutiveOutliers pose_outliers;  ///< Current run of outlier poses
  bool use_message_covariance = false;  ///< Take each message's covariance as its noise (configured noise as fallback)
  /// Odom type: the twist is the mean velocity since the source's previous message (a pose difference), so it is
  /// compared with the EKF's velocity at the middle of that interval
  bool twist_interval_mean = false;

  // ---- Odom-type state ----
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
  nav_msgs::msg::Odometry::SharedPtr latest_odom;
  nav_msgs::msg::Odometry::SharedPtr last_used_odom;  ///< Last message turned into a record, to skip repeats
  double last_received_odom_stamp = -1.0;  ///< Stamp of the last message received, spikes excluded (<0: none)
  double latest_odom_interval = 0.0;  ///< latest_odom's stamp minus the previous usable message's (0: unknown)
  double previous_odom_interval = 0.0;  ///< The interval before that one (0: unknown)

  /// Odom sources: transform from the source's frame to the local EKF's. Identity until the source starts a new
  /// segment; then fitted to the EKF's pose (yawTranslationOffset), so that odom->base_link takes only its motion
  gtsam::Pose3 odom_ref;
  /// Publisher of the last message (all zero: none yet, or intra-process delivery, which carries no id)
  std::array<uint8_t, RMW_GID_STORAGE_SIZE> publisher_gid{};
  /// A message that starts a new segment (marked so, from another publisher, or contradicting its own twist) arrived
  /// since the last record. Latched, because only the latest message is kept between ticks
  bool restart_latched = false;
  /// The last message was dropped for an implausible linear speed (kMaxLinearSpeed)
  bool spike_dropped = false;
  /// latest_odom follows a dropped message and its twist is the difference to that pose: the twist is not fused
  bool follows_spike = false;

  // ---- IMU-type config ----
  std::string imu_frame = "imu_link";
  bool use_orientation = true;
  bool use_angular_velocity = true;
  bool use_linear_acceleration = false;
  bool use_absolute_yaw = false;  ///< Fuse the IMU's yaw; otherwise only roll and pitch of its orientation
  double gravity = 9.80511;
  bool gravity_compensated = false;
  gtsam::Vector6 orientation_noise = gtsam::Vector6::Ones();
  gtsam::Vector6 angular_velocity_noise = gtsam::Vector6::Ones();
  gtsam::Vector6 linear_velocity_noise = gtsam::Vector6::Ones();  ///< Deprecated: [3..5] = accelerometer noise
  Eigen::Vector3d linear_acceleration_noise = Eigen::Vector3d::Constant(0.1);  ///< Accelerometer sigma (m/s^2)

  // ---- IMU-type state ----
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  sensor_msgs::msg::Imu::SharedPtr latest_imu;
  Eigen::Matrix3d R_base_imu = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_base_imu = Eigen::Vector3d::Zero();  ///< IMU position in base_link (lever arm)
  bool has_imu_tf = false;
  double imu_tf_wait_since = -1.0;  ///< ROS time of the first failed base_link<-imu_frame lookup (<0: none)
  double last_imu_time = 0.0;
  double last_used_imu_stamp = -1.0;  ///< Stamp of the last message turned into a record (to skip re-publications)

  // ---- Common state ----
  bool has_new_data = false;
  bool logged_first_msg = false;
  bool frame_warned = false;  ///< A frame_id mismatch was already reported
  /// Odom type: the source fills its twist covariance, so an all-zero twist with an all-zero covariance is unset
  /// (twistUnset) and not a measured standstill. Cleared by a new publisher and by an EKF reset
  bool twist_covariance_seen = false;
  bool unset_twist_logged = false;  ///< An unset twist from this source was reported
  /// Fuse the next record without outlier_threshold, because it re-initialises the state: after activation, an EKF
  /// reset or a velocity hold. A record without a twist leaves it set for the next one
  bool ungate_next = true;
  /// The EKF held its linear velocity, skipped a tick or was reset since this source's last record, so it did not
  /// follow the source there. Cleared by every record, with or without a twist
  bool interrupted = true;
};

/**
 * @brief Dual-EKF lifecycle node for multi-source odometry fusion and TF broadcasting.
 *
 * Architecture (robot_localization style):
 * - Local EKF (odom frame): fuses odom_sources, broadcasts odom->base_link, publishes /odom
 * - Global EKF (map frame): fuses odom_sources + map_sources, derives map->odom via TF lookup
 *
 * map->odom is computed as: global_ekf_pose * inv(odom->base_link from TF)
 * This eliminates timestamp matching issues -- TF provides time-indexed lookups.
 *
 * The tick, the predict service and the subscriptions run in different callback groups. tick_mutex_ is held for a whole
 * tick and by on_deactivate, on_cleanup and on_shutdown, sources_mutex_ for the sources' received messages and the
 * local EKF. Lock order: tick_mutex_ before sources_mutex_.
 */
class EidosTransformNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit EidosTransformNode(const rclcpp::NodeOptions & options);
  ~EidosTransformNode() override;

protected:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  /** @brief Warn about sources that contradict each other (two map poses, two absolute yaws). */
  void warnConflictingSources();

  /** @brief Warn about configured parameters that nothing declares. */
  void warnUnusedParameters();

  /** @brief Main tick: predict both EKFs, fuse sources, broadcast TF, publish odom. */
  void tick();

  /** @brief Broadcast odom->base_link; if an odom source fuses positions, not before the first one. */
  void broadcastOdomToBaseTF(const rclcpp::Time & stamp);

  /** @brief Broadcast map->odom from both EKFs; false if it is withheld (no current map data). */
  bool broadcastMapToOdomTF(const rclcpp::Time & stamp);

  /** @brief Publish fused odometry from the local EKF. */
  void publishOdometry(const rclcpp::Time & stamp);

  /** @brief Publish the global EKF state (map frame) while map->odom is broadcast. */
  void publishMapOdometry(const rclcpp::Time & stamp);

  /** @brief Publish whether map->odom is being broadcast (latched, on every change). */
  void publishMapValid(bool valid);

  /**
   * @brief Republish utm->map on /tf_static.
   *
   * GpsFactor's "no utm->map" marker (empty child_frame_id) and non-finite messages withdraw an earlier utm->map
   * instead: map is re-parented to the unconnected frame "<utm>_unanchored".
   */
  void utmToMapCallback(const geometry_msgs::msg::TransformStamped::SharedPtr msg);

  /** @brief PredictRelativeTransform service callback. */
  void predictRelativeTransformCallback(
    const std::shared_ptr<eidos_msgs::srv::PredictRelativeTransform::Request> request,
    std::shared_ptr<eidos_msgs::srv::PredictRelativeTransform::Response> response);

  static gtsam::Pose3 odomMsgToPose3(const nav_msgs::msg::Odometry & msg);
  static gtsam::Vector6 odomMsgToTwist(const nav_msgs::msg::Odometry & msg);

  // ---- Dual EKF (loaded via pluginlib) ----
  pluginlib::ClassLoader<EKFModelPlugin> ekf_loader_;
  std::shared_ptr<EKFModelPlugin> local_ekf_;  ///< Odom frame: odom→base_link
  std::shared_ptr<EKFModelPlugin> global_ekf_;  ///< Map frame: derives map→odom

  // ---- Measurement sources ----
  std::vector<MeasurementSource> odom_sources_;  ///< Fed to BOTH EKFs
  std::vector<MeasurementSource> map_sources_;  ///< Fed to global EKF ONLY
  std::mutex sources_mutex_;

  // ---- Rewind-replay for delayed measurements (global EKF only) ----

  /**
   * @brief One received message with its source, replayable into either EKF.
   *
   * With src == nullptr it is a velocity hold of the global EKF (reset_velocity at time), recorded so that a replay
   * holds too. Every decision that depends on the arrival is fixed in the record, so that a replay repeats it.
   */
  struct MeasurementRecord
  {
    double time = 0.0;
    const MeasurementSource * src = nullptr;
    bool odom_frame = false;  ///< From odom_sources: global EKF skips its odom-frame absolute pose/yaw
    /// Map source: fused with full gain, so that it drives the velocity, because no twist or gyro observed the global
    /// motion when it arrived; otherwise pose_only
    bool pose_drives_motion = false;
    /// Velocity DOFs to re-initialise before applying it: those whose rate source timed out, on the first map pose
    /// that drives the motion
    std::array<bool, 6> reset_velocity = {false, false, false, false, false, false};
    /// Velocity those DOFs take: the local EKF's when the record was made (0 while that is held)
    gtsam::Vector6 reset_to = gtsam::Vector6::Zero();
    /// Fuse without the source's outlier_threshold: the first record after a reset, hold or map outage, or a jump the
    /// source confirmed (outlier_accept_after). A map-source pose is then fused pose_only
    bool ungated = false;
    /// Odom source, local EKF: its pose starts a new segment. The source's odom_ref is fitted to the EKF's pose first,
    /// so position and yaw do not change and the pose does not observe the motion
    bool rereference = false;
    /// Odom source, local EKF: no twist, but the pose is connected to the one before. Its innovation is motion and
    /// corrects the velocity through the pose-velocity covariance, also when fused ungated
    bool connected_pose = false;
    /// Map source, before map->odom (re)starts and if nothing else observes the linear motion: the mean velocity since
    /// the previous map pose (velocityFromMapPoses), fused before the pose for the DOFs in reset_velocity
    std::optional<gtsam::Vector6> pose_velocity;
    /// Odom: the twist is not fused and observes nothing: unset (twistUnset), measured from a dropped message's pose
    /// (follows_spike), or too late to re-initialise the velocity
    bool twist_unset = false;
    /// Odom with twist_interval_mean: middle of the interval the twist is the mean of (<0: velocity at the stamp)
    double twist_time = -1.0;
    double twist_interval = 0.0;  ///< Odom with a twist: time since the source's previous message (0: unknown)
    nav_msgs::msg::Odometry::SharedPtr odom;
    sensor_msgs::msg::Imu::SharedPtr imu;
    double imu_dt = 0.0;  ///< Time since the source's previous IMU message (for acceleration integration)
  };

  /**
   * @brief Start a new segment of an odom source (restart_latched) if its pose step contradicts its twists. After a
   *        dropped message only the twist before it is used.
   */
  void checkReset(
    MeasurementSource & src, const nav_msgs::msg::Odometry & previous, const nav_msgs::msg::Odometry & msg);

  /** @brief Warn once if an odometry message's frames differ from the frames the source is fused in. */
  void checkFrames(MeasurementSource & src, const nav_msgs::msg::Odometry & msg, bool odom_frame);

  /**
   * @brief Decide how an odom source's new record is fused: ungated, re-referenced, with or without its twist.
   * @return Whether the next map pose has to re-anchor the global pose. Requires sources_mutex_.
   */
  bool decideOdomRecord(MeasurementSource & src, MeasurementRecord & rec, double now_sec);

  /** @brief Decide whether a map source's new record is fused without its gate. Requires sources_mutex_. */
  void decideMapRecord(MeasurementSource & src, MeasurementRecord & rec);

  /**
   * @brief Decide what this tick's records are to the global EKF (whether map poses drive its velocity) and count them
   *        in its liveness.
   */
  void decideGlobalUpdates(std::vector<MeasurementRecord> & records, double now_sec);

  /**
   * @brief Replace the recorded message of the same source and stamp by rec, a re-publication with a changed value
   *        (e.g. a corrected pose), instead of fusing both.
   * @return false if there is none.
   */
  bool replaceRepublished(MeasurementRecord & rec);

  /**
   * @brief Whether this record completes a run of outlier_accept_after consistent outlier poses of a gated source, i.e.
   *        confirms that the source jumped.
   * @param ekf_time Time of the EKF's state, which is moved to the record's stamp along its velocity for the test.
   */
  bool confirmsJump(
    MeasurementSource & src,
    const MeasurementRecord & rec,
    const EKFModelPlugin & ekf,
    double ekf_time,
    const char * label);

  /** @brief Build a record from a source's latest message. Returns false if nothing new and usable. */
  bool makeRecord(MeasurementSource & src, bool odom_frame, MeasurementRecord & rec);

  /**
   * @brief Apply a measurement record to an EKF.
   * @param latency Seconds from the record's stamp to the EKF's current time; poses are carried forward over it by the
   *        EKF's own motion. 0 in a replay, which applies every record at its stamp.
   * @param odom_ref The source's odom_ref (local EKF only), applied to its pose and fitted first if rec.rereference.
   */
  void applyMeasurement(
    std::shared_ptr<EKFModelPlugin> & ekf,
    const MeasurementRecord & rec,
    bool global,
    double latency,
    gtsam::Pose3 * odom_ref = nullptr);

  /** @brief Fuse an odom source's record into the local EKF, its latency compensated. Requires sources_mutex_. */
  void fuseIntoLocal(MeasurementSource & src, const MeasurementRecord & rec, double now_sec);

  /** @brief Fuse the twist of an odometry record. */
  void fuseOdometryTwist(
    EKFModelPlugin & ekf, const MeasurementRecord & rec, bool global, const UpdateOptions & options) const;

  /**
   * @brief How much an EKF's velocity changed by motion from time t to now (motionChange).
   *
   * Local EKF: the accumulated accelerometer-driven change, so that a measurement correction is not counted twice.
   * Global EKF: the difference to its snapshot, which a replay applies at the stamp.
   *
   * @return false if t is outside the history or before a velocity reset, hold or re-initialisation.
   */
  bool velocityChangeSince(bool global, const gtsam::Vector6 & v_now, double t, gtsam::Vector6 & change) const;

  /**
   * @brief Restart the global EKF's history from its present state, dated history_window back: the first messages are
   *        stamped before the first tick and must be fused like any late one.
   */
  void restartGlobalHistory(double now_sec);

  /** @brief Whether a record is older than the global EKF can replay (counted, with a throttled warning). */
  bool dropBeyondHistory(const MeasurementRecord & rec, double now_sec);

  /** @brief Rewind the global EKF and replay with delayed measurement inserted. */
  void rewindAndReplay(double delayed_time);

  std::deque<StateSnapshot> global_state_history_;
  std::deque<MeasurementRecord> global_measurement_history_;
  double global_ekf_time_ = 0.0;
  double history_window_ = 5.0;
  size_t dropped_measurements_ = 0;

  // ---- TF ----
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;  ///< utm->map (latched /tf_static)
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  bool has_map_source_data_ = false;  ///< A map-source measurement was taken since activation
  double last_map_source_time_ = -1.0;  ///< ROS time of the last fresh map-source measurement (<0: never)
  double stall_end_time_ = -1.0;  ///< ROS time of the last skipped tick (<0: none)
  double map_quiet_since_ = -1.0;  ///< End of a stall that was predicted over; no map output yet (<0: none)
  bool map_to_odom_withheld_ = false;  ///< Not broadcast: the map sources timed out or a tick was skipped
  /// map->odom was broadcast since activation or a time jump. Until then the velocity may be unknown
  bool map_started_ = false;
  int map_poses_since_outage_ = 0;  ///< Fresh map poses, stamps advancing, since map->odom was withheld
  std::optional<MeasurementRecord> last_start_pose_;  ///< The newest of them (odom unset: its segment has ended)
  bool map_reanchored_ = false;  ///< One of them was fused while the global linear velocity was observed

  // ---- Source liveness ----
  /** @brief When an EKF last fused a measurement that observes its motion (ROS time, <0: never). */
  struct MotionLiveness
  {
    double linear = -1.0;  ///< Arrival of the last one that observes the linear motion
    double angular = -1.0;
    double linear_interval = 0.0;  ///< Message interval of the twist that observed it (0: unknown, or no twist)
    double angular_interval = 0.0;
    /// Newest stamps of those measurements (at most now). They decide whether the velocity is known when map->odom
    /// (re)starts, since a twist delivered late does not tell the velocity now
    double linear_stamp = -1.0;
    double angular_stamp = -1.0;
    double inertial = -1.0;  ///< Last IMU message: carries the linear velocity up to dead_reckoning_timeout
    bool linear_held = false;  ///< Velocity held at zero, the sources having timed out after being live
    bool angular_held = false;
  };

  /**
   * @brief Record that a measurement was fused into an EKF.
   * @param motion_only Count only its rates (twist, gyro): its pose is skipped or fused pose_only and so cannot observe
   *        the velocity.
   */
  static void markObserved(MotionLiveness & live, const MeasurementRecord & rec, bool motion_only, double now_sec);

  /** @brief Liveness with the stamps in place of the arrival times. */
  static MotionLiveness byStamp(MotionLiveness live);

  /** @brief odom_source_timeout, extended for a source whose messages are about that far apart (kSlowTwistMargin). */
  double observationTimeout(double interval) const;

  /** @brief Whether the linear motion of an EKF with this liveness is stale (see linearMotionStale). */
  bool linearStale(const MotionLiveness & live, double now_sec) const;

  /** @brief Whether the angular motion of an EKF with this liveness is stale. */
  bool angularStale(const MotionLiveness & live, double now_sec) const;

  /**
   * @brief Withhold map->odom if no fresh map-source measurement was fused for map_source_timeout_. Called before the
   *        tick reads its records, so that a pose arriving after a stall does not hide the outage.
   */
  void checkMapOutage(double now_sec);

  /** @brief Withhold map->odom until the conditions of noteMapPoses are met. */
  void withholdMap();

  /**
   * @brief Note this tick's fresh map poses while map->odom is withheld or not started.
   *
   * It (re)starts with a pose fused while the global linear velocity is observed, or with the
   * kOutageReanchorPoses-th pose with an advancing stamp.
   *
   * @param records Records the global EKF takes this tick, already counted in global_liveness_.
   */
  void noteMapPoses(const std::vector<MeasurementRecord> & records, double now_sec);

  /**
   * @brief Set rec.pose_velocity from the source's previous map pose, if the two are connected (same segment, at most
   *        map_source_timeout_ and a plausible speed apart).
   * @param linear,angular The motion that no twist or gyro observes now.
   */
  void velocityFromMapPoses(MeasurementRecord & rec, bool linear, bool angular);

  /** @brief Forget the map sources' liveness: map->odom starts again as after activation. */
  void restartMapOutput();

  /** @brief Drop every source's received messages and stamps. Requires sources_mutex_. */
  void dropPendingMessages();

  /**
   * @brief Bounded dead reckoning: zero the velocity DOFs no source has observed for odom_source_timeout_ (linear:
   *        dead_reckoning_timeout_ while an IMU is live).
   * @return The velocity DOFs it zeroed.
   */
  std::array<bool, 6> holdStaleVelocity(
    EKFModelPlugin & ekf, MotionLiveness & live, double now_sec, const char * label);

  /** @brief Hold the local EKF's stale velocity and extend its motion history. Requires sources_mutex_. */
  void holdLocalVelocity(double now_sec);

  /** @brief Hold the global EKF's stale velocity, recorded for replays. */
  void holdGlobalVelocity(double now_sec);

  /**
   * @brief Clear the recorded velocity holds from a stamp on: a late record observes the motion there, and a replay
   *        must not zero the velocity again after it.
   */
  void releaseRecordedHolds(double stamp, bool linear, bool angular);

  /** @brief Whether map output still pauses after a stall that was predicted over (map_quiet_since_). */
  bool mapOutputQuiet(const std::vector<MeasurementRecord> & records, double now_sec);

  /** @brief Skip a tick that comes more than kMaxTickStep after the previous one: no prediction over the gap. */
  void skipStalledTick(const rclcpp::Time & now, double dt);

  /** @brief Reset both EKFs, their histories and the received messages. Locks sources_mutex_. */
  void resetEstimates();

  /** @brief Reset both EKFs and all histories after ROS time jumped backwards (bag loop/seek, sim reset). */
  void resetAfterTimeJump(double jump_back);

  /** @brief Fuse the next record of every odom source (and map source) without its gate. */
  void ungateNextRecords(bool map_sources_too);

  /** @brief The local pose is no reference (activation, reset): take the next odom-frame pose as it is. */
  void dropLocalPose();

  /** @brief Recover an EKF whose state became non-finite, for plugins without their own guard. */
  void recoverNonFiniteState();

  /// An odom-frame pose was fused since the last local EKF reset: a source that starts a new segment is then
  /// referenced to the EKF's pose (MeasurementSource::odom_ref) instead of moving odom->base_link to its own
  bool local_pose_valid_ = false;
  MotionLiveness local_liveness_;  ///< Guarded by sources_mutex_ (read by the predict service)
  PoseHistory pose_history_{120.0, 0.25};  ///< Local EKF pose per tick, guarded by sources_mutex_ (predict service)
  /// Running sum of the local EKF's per-tick motion uncertainty (odom-frame left perturbation, [rot, trans]), stored
  /// with each history sample. Reset with pose_history_, guarded by sources_mutex_
  gtsam::Matrix6 motion_cov_ = gtsam::Matrix6::Zero();
  /// Local EKF: velocity change accumulated by the accelerometer steps only
  gtsam::Vector6 local_motion_ = gtsam::Vector6::Zero();
  /// local_motion_ per tick, for interval-mean twists and late poses. Cleared whenever the velocity is reset, held or
  /// re-initialised, so that no comparison spans such a step
  std::deque<VelocitySample> local_motion_history_;
  /// Global EKF: its snapshots' velocity is compared only from this time on, for the same reason
  double global_velocity_valid_since_ = -1.0;
  MotionLiveness global_liveness_;  ///< Includes map poses fused with full gain
  MotionLiveness global_rate_liveness_;  ///< Global EKF, rate observers only (twist, gyro)
  bool map_pose_drives_motion_ = false;  ///< The last map-source pose was fused with full gain
  bool map_pose_fallback_warned_ = false;  ///< That switch was reported (not at start-up)
  std::atomic<bool> active_{false};  ///< Lifecycle ACTIVE (tick running); the predict service refuses otherwise
  /// Held for a whole tick and by the transitions that stop it: a tick still in flight when the timer is cancelled must
  /// not use the EKFs, sources and publishers that on_cleanup destroys. Lock before sources_mutex_
  std::mutex tick_mutex_;

  // ---- Timer ----
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::CallbackGroup::SharedPtr tick_callback_group_;
  rclcpp::Time last_tick_time_;
  bool first_tick_ = true;

  // ---- Publishers ----
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr map_odom_pub_;  ///< Global EKF, map frame
  /// Whether map->odom is broadcast (latched)
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr map_valid_pub_;
  int map_valid_state_ = -1;  ///< Last value published on map_valid_pub_ (-1: none yet)

  // ---- Subscribers ----
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr utm_to_map_sub_;
  /// TF listeners may hold a utm->map sent since the last withdrawal, or by this node before it was reconfigured or
  /// restarted
  bool utm_to_map_may_be_latched_ = true;
  bool utm_to_map_nonfinite_warned_ = false;

  // ---- Service ----
  rclcpp::Service<eidos_msgs::srv::PredictRelativeTransform>::SharedPtr predict_srv_;
  rclcpp::CallbackGroup::SharedPtr predict_callback_group_;  ///< Own group: does not wait for subscriptions

  // ---- Parameters ----
  double tick_rate_;
  bool tick_on_ros_time_ = true;  ///< tick_mode ros_time: tick timer on the ROS clock; wall: steady-clock timer
  double odom_source_timeout_ = 0.5;  ///< Seconds without an observing source before an EKF's motion is stale
  /// Seconds a live IMU carries the linear velocity after the last linear observation (>= odom_source_timeout_)
  double dead_reckoning_timeout_ = 2.0;
  double map_source_timeout_ = 2.0;  ///< Seconds without a fresh map-source measurement before map->odom stops (0: off)
  std::string odom_frame_;
  std::string base_link_frame_;
  std::string map_frame_;
  std::string utm_frame_;
  std::string odom_topic_;
  std::string map_odom_topic_;
  std::string map_valid_topic_;
  std::string utm_to_map_topic_;
  std::string ekf_plugin_name_;
};

}  // namespace eidos_transform
