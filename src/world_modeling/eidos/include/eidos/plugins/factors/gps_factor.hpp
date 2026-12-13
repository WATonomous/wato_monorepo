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

#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <atomic>
#include <deque>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include "eidos/plugins/base_factor_plugin.hpp"
#include "eidos/utils/gps_utils.hpp"
#include "eidos/utils/types.hpp"
#include "eidos/utils/utm.hpp"

namespace eidos
{

class GpsFactorTest;

/**
 * @brief GPS factor plugin (latching, unary GPSFactor).
 *
 * Each NavSatFix is converted to the anchor's local frame (gps_utils.hpp: the UTM grid, or a tangent
 * plane in true metres), mapped into the map frame through the anchor, and matched to a new state in
 * latchFactor().
 *
 * Publishes utm->map on a transient-local topic whenever the anchor is set; eidos_transform puts it
 * on TF.
 *
 * GPS never creates its own states in the graph.
 *
 * Optional tracking-consistency check (consistency.pose_topic, for localization, where no GPS factor
 * enters the graph): the tracked pose is compared with the fixes; trackingLost() reports a lasting
 * disagreement and the node relocalizes.
 */
class GpsFactor : public FactorPlugin
{
public:
  GpsFactor() = default;
  ~GpsFactor() override = default;

  /// @brief Declare ROS parameters, create GPS/IMU subscriptions and UTM publisher.
  void onInitialize() override;

  /// @brief Enable processing and publish the utm->map offset if the map already has one.
  void activate() override;

  /// @brief Stop processing and forget the session's offset, fixes and pending factors.
  void deactivate() override;

  /// @brief Release the GPS and IMU subscriptions before EidosNode destroys the plugin.
  void onCleanup() override;

  /**
   * @brief Tracking (re)starts on a new graph: drop pending fixes and factors.
   *
   * With a prior map the stored anchor is reloaded and republished; without one the next fix anchors
   * anew.
   */
  void onTrackingBegin(const gtsam::Pose3 & pose) override;

  /**
   * @brief Match a buffered GPS fix to a newly created state.
   *
   * Only validates and records the fix. The factor is built in onOptimizationComplete(), from the
   * state's optimized pose, and delivered by produceFactor() on the next tick.
   *
   * @param ctx Key and timestamp of the new state, and the variance of its link if that is loose.
   * @return Always empty.
   */
  StampedFactorResult latchFactor(const LatchContext & ctx) override;

  /**
   * @brief Anchor utm->map (first fix) and build GPS factors for the states latched this tick.
   * @param values Optimized values, including the latched states.
   */
  void onOptimizationComplete(const gtsam::Values & values, bool graph_corrected) override;

  /**
   * @brief Deliver GPS factors built after the previous optimization (timestamp-less, correction).
   * @return Factors on existing states, or empty.
   */
  StampedFactorResult produceFactor(gtsam::Key key, double timestamp) override;

  /**
   * @brief tick_mode on_data: whether the fix latchFactor() would match to a state at
   *        @p timestamp is final.
   *
   * True once a fix stamped at or after @p timestamp has arrived, or when none is expected (inactive,
   * no fix ever, or none for kGpsSilentAfter seconds before it). The node bounds the wait.
   */
  bool readyForLatch(double timestamp) const override;

  /// @brief The consistency check's verdict: a reason once the tracked pose has disagreed with GPS over
  ///        consistency.lost_distance of driving.
  std::optional<std::string> trackingLost() const override;

private:
  friend class GpsFactorTest;  // the tests drive the callbacks directly

  static constexpr double kGpsTimeWindow = 0.2;  ///< max |fix stamp - state or pose stamp| of a match (s)
  static constexpr double kRefineOutlierChi2 = 13.8;  ///< 2-DOF 99.9 %: used when innovation_gate is off

  /**
   * @brief Buffer incoming GPS fixes for later consumption by latchFactor().
   * @param msg Incoming NavSatFix message.
   */
  void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);

  /**
   * @brief Track IMU heading for initial GPS-to-map orientation alignment.
   * @param msg Incoming IMU message.
   */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /**
   * @brief IMU base-frame ENU yaw nearest a timestamp.
   * @param timestamp Time to look up (seconds, header time base).
   * @param[out] yaw Yaw of base_link in ENU (rad).
   * @return False if there is no sample within imu_max_age of the timestamp.
   */
  bool imuYawAt(double timestamp, double & yaw);

  /// @brief Publish the utm->map transform (utm_anchor_) on a topic for eidos_transform to consume.
  void publishUtmToMap();

  /**
   * @brief Publish the marker "no utm->map" (child_frame_id empty, NaN transform) if an earlier
   *        transform may still be latched, so that eidos_transform drops it. Caller holds gps_lock_.
   */
  void invalidateUtmToMap();

  /// @brief Queue a valid fix for the consistency check and run the check. Caller holds gps_lock_.
  void queueConsistencyFix(const sensor_msgs::msg::NavSatFix & msg, double stamp);

  /// @brief Queue a tracked pose (map frame, stamped at its sensor time) until the fixes around it are in.
  void consistencyPoseCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  /**
   * @brief Learn or clear the GPS bias from one consistency check (see gps_bias_).
   * @param offset This check's offset (fix minus tracked antenna, map frame).
   * @param raw_disagrees The check disagrees with GPS itself.
   * @note Caller must hold gps_lock_.
   */
  void learnGpsBias(const Eigen::Vector2d & offset, bool raw_disagrees);

  /// @brief Compare every queued tracked pose whose fixes have arrived with GPS. Caller holds gps_lock_.
  void checkConsistency();

  /// @brief Clear queued fixes, pending factors, the gate state and the offset. Caller holds gps_lock_.
  void resetSession();

  /**
   * @brief Load the prior map's anchor (storedGpsAnchor()).
   * @return False if there is no finite stored anchor. Caller holds gps_lock_.
   */
  bool loadStoredOffset();

  /**
   * @brief Take the queued fix nearest to a state's time, and drop it and the older ones from the queue.
   * @return std::nullopt if there is none within kGpsTimeWindow.
   * @note Caller must hold gps_lock_.
   */
  std::optional<sensor_msgs::msg::NavSatFix> takeFixFor(double timestamp);

  /// @brief A validated fix matched to a state, waiting for that state's optimized pose.
  struct PendingFix
  {
    gtsam::Key key = 0;
    double latitude = 0.0;
    double longitude = 0.0;
    double altitude = 0.0;  ///< 0 when the fix has no altitude
    bool has_altitude = false;
    Eigen::Vector3d variance = Eigen::Vector3d::Zero();  ///< sensor variances (0 when unknown)
    bool has_enu_heading = false;  ///< set when the fix may anchor utm->map
    double enu_heading = 0.0;  ///< base ENU heading at the state's time
    Eigen::Vector3d lever = Eigen::Vector3d::Zero();  ///< antenna position in base_link
  };

  /// @brief A new state, and the fix matched to it if any (latched, waiting for its optimized pose).
  struct LatchedState
  {
    gtsam::Key key = 0;
    std::optional<PendingFix> fix;
    double loose_link_variance = 0.0;  ///< LatchContext::loose_link_variance
  };

  /// @brief A fix expressed against its state: everything needed to add its factor later.
  struct GpsMeasurement
  {
    gtsam::Key key = 0;
    Eigen::Vector3d measurement = Eigen::Vector3d::Zero();  ///< antenna position in map (factor target)
    Eigen::Vector3d lever = Eigen::Vector3d::Zero();
    Eigen::Vector3d noise = Eigen::Vector3d::Ones();  ///< variances (m^2)
    Eigen::Vector4d utm_data = Eigen::Vector4d::Zero();  ///< stored as gps_factor/utm_position
    Eigen::Vector2d antenna_xy = Eigen::Vector2d::Zero();  ///< predicted antenna position (state's estimate)
    double path = 0.0;  ///< path driven since the last accepted fix (m)
  };

  /**
   * @brief Antenna (fix reference point) position in base_link, from TF base_link -> gps frame.
   * @param fix_frame The NavSatFix header.frame_id (used when gps_frame is empty).
   * @return Zero if the frame is empty or base_link; the TF translation once it resolves. Without
   *         the TF: std::nullopt when gps_frame is set (the fix must not be used yet), zero when
   *         the frame came from the message (warns, retries next fix).
   * @note Caller must hold gps_lock_.
   */
  std::optional<Eigen::Vector3d> leverArm(const std::string & fix_frame);

  /**
   * @brief Throttled WARN with the reasons if fixes arrive but many states in a row got no usable one.
   * @note Caller must hold gps_lock_.
   */
  void warnUnusableFixes();

  /**
   * @brief Add the factor and the stored data of a fix that passed the gates, and restart the gate.
   * @note Caller must hold gps_lock_.
   */
  void acceptFix(const GpsMeasurement & m);

  /**
   * @brief Record a fix the innovation gate rejected. Re-acquire GPS once the streak of rejected fixes
   *        covers innovation_reacquire_distance and agrees with the odometry up to a rigid motion.
   * @note Caller must hold gps_lock_.
   */
  void onGateRejected(const GpsMeasurement & m, double innovation, double chi2);

  /**
   * @brief End the rejection streak if the car drove a long way without a fix (an outage): the old
   *        rejected fixes are dropped and the held drift allowance grows by the gap.
   * @param gap Path driven since the previous usable fix, including those min_radius skipped (m).
   * @note Caller must hold gps_lock_.
   */
  void endRejectionStreakAfterGap(double gap);

  /// @brief Whether driving @p gap metres without a usable fix counts as a GPS outage.
  bool isOutage(double gap) const;

  /**
   * @brief Whether this fix confirms the states after a loose link (a state placed at a guess).
   *
   * True once kLooseLinkFixes fixes in a row pass the innovation gate, widened by the links' variance,
   * and agree on one offset. That fix is then used whatever min_radius says. Must be called for every
   * fix, because it also updates last_fix_passed_.
   * @note Caller must hold gps_lock_.
   */
  bool confirmsLooseLink(const GpsMeasurement & m);

  /**
   * @brief Record an accepted fix whose height the height gate dropped.
   * @return True once the streak of such fixes covers innovation_reacquire_distance and their height
   *         offsets agree: the height is then used, and later ones up to that offset too, until one
   *         passes the gate again.
   * @note Caller must hold gps_lock_.
   */
  bool onHeightGated(const GpsMeasurement & m, double dz, double variance);

  /**
   * @brief Build the GPS factor for a fix at the state's optimized pose (anchoring first if needed).
   * @param values Optimized values (all states), for the anchor fit.
   * @note Caller must hold gps_lock_.
   */
  void processFix(const PendingFix & fix, const gtsam::Pose3 & T_map_base, const gtsam::Values & values);

  /**
   * @brief Anchor fit (anchor_refine_distance): record a fix; once the recorded states reach that far,
   *        replace the provisional anchor by the rigid motion that best maps the GPS track onto the
   *        states' optimized track.
   * @param local_pos The fix in the anchor's local frame (east, north, up).
   * @param values Optimized values, for the states' current positions.
   * @return True once the anchor is final, false while still collecting.
   * @note Caller must hold gps_lock_.
   */
  bool refineAnchor(const PendingFix & fix, const Eigen::Vector3d & local_pos, const gtsam::Values & values);

  /**
   * @brief The graph agrees with GPS here (a fix was accepted, or an anchor made): the path, the
   *        rejection streak and the loose links start over. Caller must hold gps_lock_.
   */
  void restartGate();

  /**
   * @brief Set, publish and store the anchor. anchor_frame_, the UTM zone and the hemisphere must be
   *        set already. Caller holds gps_lock_.
   */
  void setAnchor(const GpsAnchor & anchor);

  /// @brief The UTM-grid anchor matching an ENU anchor at its origin (anchor_frame_, utm_zone_ set).
  GpsAnchor utmApproximationOf(const GpsAnchor & enu_anchor) const;

  /**
   * @brief Make the anchor that maps this fix onto the given state.
   * @return False if the anchor is not finite.
   * @note Caller must hold gps_lock_.
   */
  bool anchorAt(const PendingFix & fix, const UtmCoordinate & utm, const gtsam::Pose3 & T_map_base);

  /**
   * @brief A fix in the anchor's local frame (ENU, or the UTM grid: then @p utm itself).
   * @note Caller must hold gps_lock_; the anchor frame must be set.
   */
  Eigen::Vector3d localPosition(const PendingFix & fix, const UtmCoordinate & utm) const;

  /**
   * @brief Project a fix to UTM, in the map's zone and hemisphere once those are known.
   * @note Caller must hold gps_lock_.
   */
  UtmCoordinate projectFix(double lat_deg, double lon_deg, double alt);

  // Subscriptions + publishers
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr utm_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TransformStamped>::SharedPtr utm_to_map_pub_;

  // GPS queue (bounded by time: kGpsQueueSeconds behind the newest fix)
  std::deque<sensor_msgs::msg::NavSatFix> gps_queue_;
  double queue_trimmed_until_ = 0.0;  ///< stamp of the newest fix the time bound dropped unused
  bool queue_trimmed_ = false;
  mutable std::mutex gps_lock_;
  double last_fix_stamp_ = 0.0;  ///< header stamp of the newest fix received (readyForLatch), under gps_lock_
  bool has_fix_stamp_ = false;

  // States latched since the last optimization, and factors for the next tick (under gps_lock_)
  std::vector<LatchedState> latched_;
  std::vector<gtsam::NonlinearFactor::shared_ptr> ready_factors_;

  // States since the last usable fix whose queued fixes were refused, by reason (under gps_lock_)
  struct UnusableFixes
  {
    size_t no_match = 0;  ///< no fix within kGpsTimeWindow of the state, with fixes queued
    size_t status = 0;  ///< status below STATUS_FIX
    size_t covariance = 0;  ///< variance above max_cov
    double last_dt = 0.0;  ///< nearest fix stamp - state stamp of the last no_match (s)
    double last_variance = 0.0;  ///< variance of the last covariance refusal (m^2)
  };

  UnusableFixes unusable_;

  // Innovation gate and min_radius (under gps_lock_): whether a fix was accepted (or a provisional anchor
  // made) this session, the path driven since, and the current streak of rejected fixes
  bool has_last_gps_ = false;
  Eigen::Vector2d path_pos_ = Eigen::Vector2d::Zero();
  bool has_path_pos_ = false;
  double path_since_accept_ = 0.0;
  std::deque<GpsMeasurement> rejected_;
  // While the gate rejects, its drift allowance is held at the path of the streak's first fix, so that a
  // long burst of consistent outliers cannot open the gate by the driving it lasts. Grows by the length
  // of an outage, follows the re-acquisition window when that slides, cleared by an accepted fix.
  std::optional<double> gate_path_hold_;

  // Loose links since the last accepted fix: their summed translation variance (m^2), and the fixes in a
  // row that pass the gate widened by it (under gps_lock_)
  struct LooseLinkFix
  {
    Eigen::Vector2d innovation = Eigen::Vector2d::Zero();
    Eigen::Vector2d variance = Eigen::Vector2d::Ones();  ///< the fix's own
  };

  double loose_variance_ = 0.0;
  std::deque<LooseLinkFix> loose_fixes_;
  // The last usable fix passed the (widened) gate, or an outage followed it. If not, GPS was already off
  // when the next loose link comes.
  bool last_fix_passed_ = true;

  // Height gate (under gps_lock_): the path of the states this session, the streak of accepted fixes whose
  // height was dropped, and the height offset re-acquired from such a streak
  struct HeightGated
  {
    double odometer = 0.0;  ///< odometer_ at the fix (m)
    double dz = 0.0;  ///< fix height - predicted antenna height (m)
    double variance = 0.0;  ///< the fix's z variance (m^2)
  };

  double odometer_ = 0.0;
  double last_fix_odometer_ = 0.0;  ///< odometer_ at the last usable fix, also one min_radius skips (m)
  std::deque<HeightGated> height_gated_;
  std::optional<double> height_offset_;
  std::atomic<bool> active_{false};
  /// Subscribers may hold a utm->map from before this session, possibly from an earlier instance of the
  /// plugin (hence initially true). Under gps_lock_.
  bool utm_to_map_may_be_latched_ = true;

  // Tracking-consistency check (consistency.*), under gps_lock_
  struct ConsistencyFix
  {
    double stamp = 0.0;
    double latitude = 0.0;
    double longitude = 0.0;
    double altitude = 0.0;
    Eigen::Vector2d variance = Eigen::Vector2d::Zero();  ///< sensor x/y variances (0 when unknown)
  };

  struct TrackedPose
  {
    double stamp = 0.0;
    gtsam::Pose3 pose;
  };

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr consistency_sub_;
  std::deque<ConsistencyFix> consistency_fixes_;  ///< recent valid fixes, kept kConsistencyFixSeconds
  std::deque<TrackedPose> consistency_poses_;  ///< tracked poses waiting for the fixes around their stamp
  std::optional<TrackedPose> last_check_;  ///< the last tracked pose that was compared with GPS
  double consistency_path_ = 0.0;  ///< path of the tracked pose this session while GPS was there to check it (m)
  GpsDisagreementStreak disagreement_;
  double last_deviation_ = 0.0;  ///< horizontal distance of the latest check (m)
  double last_deviation_chi2_ = 0.0;
  // GPS bias: a lost report keeps the streak's mean offset (tracked antenna -> fix). If the first checks
  // after the relocalization show the same offset, the prior map confirmed the tracked pose, so GPS is
  // off: later checks disagree only when off both from GPS and from GPS minus that bias. Kept by
  // resetSession() (a relocalization is a new session), cleared by activate() and deactivate().
  Eigen::Vector2d streak_offset_sum_ = Eigen::Vector2d::Zero();  ///< sum of the streak's offsets
  size_t streak_offset_n_ = 0;
  std::optional<Eigen::Vector2d> reported_offset_;  ///< mean offset when this session reported lost
  std::optional<Eigen::Vector2d> lost_offset_;  ///< offset of the previous session's lost report
  Eigen::Vector2d confirm_sum_ = Eigen::Vector2d::Zero();  ///< offsets of this session's first checks
  size_t confirm_n_ = 0;
  std::optional<Eigen::Vector2d> gps_bias_;  ///< learned GPS bias (map frame, m)
  std::optional<double> bias_agree_since_;  ///< path where checks started agreeing with raw GPS again

  // IMU heading
  std::mutex imu_orientation_lock_;
  double latest_imu_yaw_ = 0.0;
  std::deque<std::pair<double, double>> imu_yaw_history_;  ///< (header stamp, base yaw in ENU)
  std::atomic<bool> has_imu_orientation_{false};
  Eigen::Matrix3d R_base_imu_ = Eigen::Matrix3d::Identity();
  bool has_imu_tf_ = false;

  // Anchor: fix (local frame) -> map, under gps_lock_
  bool offset_initialized_ = false;
  bool anchor_has_elevation_ = true;  ///< false: a loaded anchor whose map z is not tied to GPS altitude
  GpsAnchorFrame anchor_frame_;  ///< local frame of the fixes (ENU at the anchoring fix, or the UTM grid)
  GpsAnchor anchor_;  ///< local frame -> map: the GPS factors' measurements
  /// UTM grid -> map (gps_factor/utm_to_map, the utm->map TF): anchor_ itself for the UTM grid, its
  /// approximation at the origin (utmApproximation()) for ENU
  GpsAnchor utm_anchor_;
  /// Lever arm the anchor was made with (gps_factor/anchor_lever; zero if the map stores none). Every fix
  /// is applied with it, so that the factors agree with the anchor.
  Eigen::Vector3d anchor_lever_ = Eigen::Vector3d::Zero();
  bool lever_mismatch_warned_ = false;
  int utm_zone_ = 0;
  bool utm_is_north_ = true;

  // Anchor fit to the GPS track (anchor_refine_distance), under gps_lock_
  struct RefineSample
  {
    gtsam::Key key = 0;
    Eigen::Vector3d local_pos = Eigen::Vector3d::Zero();  ///< the fix (up: 0 without has_altitude)
    bool has_altitude = false;
    Eigen::Vector2d variance = Eigen::Vector2d::Ones();  ///< horizontal variances after the floor (m^2)
  };

  bool refine_pending_ = false;  ///< the anchor is provisional (first fix, IMU heading): not fitted yet
  std::deque<RefineSample> refine_samples_;

  // Frame names
  std::string map_frame_ = "map";
  std::string utm_frame_ = "utm";
  std::string base_link_frame_ = "base_link";
  std::string imu_frame_ = "imu_link";
  std::string gps_frame_;  ///< Frame of the fix position; empty = NavSatFix header.frame_id

  // GPS antenna lever arm (base_link -> gps frame translation), resolved once per frame
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
  std::string lever_frame_;
  bool has_lever_ = false;

  // Parameters
  double max_cov_ = 2.0;
  double min_radius_ = 5.0;  ///< Path driven between two GPS factors (m)
  bool use_elevation_ = false;
  std::vector<double> gps_cov_;
  bool add_factors_ = true;
  bool trust_flagged_orientation_ = false;  ///< Use IMU orientation even if orientation_covariance[0] < 0
  double imu_max_age_ = 0.5;  ///< Max |IMU stamp - state stamp| for the anchor heading (s); <= 0 disables
  std::string robust_kernel_ = "none";  ///< none | huber | cauchy, applied to the GPS noise model
  double robust_k_ = 1.345;  ///< Robust kernel threshold (whitened units)
  double innovation_gate_ = 0.0;  ///< 2-DOF chi-square gate on the horizontal innovation; <= 0 disables
  double innovation_drift_ratio_ = 0.01;  ///< Prediction sd per metre driven since the last accepted fix
  double innovation_reacquire_distance_ = 300.0;  ///< Re-acquire after rejections over this path (m); <= 0 off
  double anchor_refine_distance_ = 0.0;  ///< Fit the anchor to the GPS track over this distance (m); <= 0 off
  int anchor_convention_ = kGpsAnchorUtmGrid;  ///< anchor_frame: convention of new anchors ("utm" | "enu")
  std::string consistency_pose_topic_;  ///< consistency.pose_topic; empty = check off
  double consistency_max_deviation_ = 7.0;  ///< consistency.max_deviation (m)
  double consistency_lost_distance_ = 50.0;  ///< consistency.lost_distance (m)
};

}  // namespace eidos
