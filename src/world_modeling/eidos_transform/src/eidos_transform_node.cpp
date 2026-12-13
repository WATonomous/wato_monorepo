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

#include "eidos_transform/eidos_transform_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "eidos_transform/measurement_utils.hpp"
#include "eidos_transform/parameters.hpp"
#include "eidos_transform/pose_history.hpp"
#include "eidos_transform/source_checks.hpp"

namespace eidos_transform
{

/// A backwards ROS-time step larger than this (s) is a time jump (bag loop/seek, sim reset) and resets the EKFs;
/// smaller steps (clock jitter) are waited out.
static constexpr double kMaxTimeStepBack = 1.0;

/// Largest spacing (s) between consecutive local-pose history samples that PredictRelativeTransform answers across. A
/// stalled tick is predicted over at the velocity before it, so the answer's error grows with the stall: on F1TENTH
/// wheel odometry at most 33 cm at 0.5 s, 79 cm at 1 s.
static constexpr double kMaxHistoryGap = 0.5;

/// Seconds of IMU data without its base_link<-imu_frame TF after which the missing TF is an error; until then it is an
/// INFO, because in a bag replay /tf_static can arrive more than 20 s after the IMU.
static constexpr double kImuTfErrorAfter = 30.0;

/// After an outage map->odom resumes with the first fresh map pose fused while the global linear velocity is observed,
/// or with this many fresh map poses if it is not.
static constexpr int kOutageReanchorPoses = 2;

/// Sigma (m/s, rad/s) of a velocity taken from the difference of two map poses or from the local EKF, small against the
/// sigma of 1 of a reset velocity.
static constexpr double kPosePairVelocitySigma = 0.1;

/// Tick periods by which PredictRelativeTransform continues the last tick's motion past the newest tick: a request for
/// "now" is up to one period (plus timer jitter) ahead of it.
static constexpr double kPredictExtrapolationTicks = 2.0;

/// A linear velocity change (m/s) above this over the latency of a measurement is a reset or hold of the EKF's
/// velocity, not motion: the velocity history is then not used.
static constexpr double kMaxTwistLagChange = 3.0;

// ---------------------------------------------------------------------------
// Constructor / Destructor
// ---------------------------------------------------------------------------

EidosTransformNode::EidosTransformNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("eidos_transform_node", options)
, ekf_loader_("eidos_transform", "eidos_transform::EKFModelPlugin")
{
  RCLCPP_INFO(get_logger(), "EidosTransformNode created.");
}

EidosTransformNode::~EidosTransformNode() = default;

// ---------------------------------------------------------------------------
// Helper: parse a list of MeasurementSource entries from parameters
// ---------------------------------------------------------------------------

/// Linear speed (m/s) of an odometry message over the axes a source fuses.
static double fusedLinearSpeed(const nav_msgs::msg::Odometry & msg, const std::array<bool, 6> & twist_mask)
{
  const auto & l = msg.twist.twist.linear;
  return std::hypot(twist_mask[3] ? l.x : 0.0, twist_mask[4] ? l.y : 0.0, twist_mask[5] ? l.z : 0.0);
}

/// Read a 6-entry noise list ([rx, ry, rz, tx, ty, tz] sigmas); false (with an ERROR naming it) if it has the wrong
/// size or a non-finite or non-positive entry on an axis the source fuses (`used`).
static bool readNoiseParam(
  rclcpp_lifecycle::LifecycleNode * node,
  const std::string & param,
  gtsam::Vector6 & out,
  const std::vector<double> & defaults,
  const std::array<bool, 6> & used)
{
  declareParameterOnce(node, param, defaults);
  std::vector<double> v;
  node->get_parameter(param, v);
  const std::string bad = invalidNoiseList(v, std::vector<bool>(used.begin(), used.end()));
  if (!bad.empty()) {
    RCLCPP_ERROR(node->get_logger(), "%s %s", param.c_str(), bad.c_str());
    return false;
  }
  for (int i = 0; i < 6; ++i) out(i) = v[static_cast<size_t>(i)];
  return true;
}

/// Read the noise parameters of an IMU source; false (with an ERROR) if one is unusable.
static bool readImuNoise(rclcpp_lifecycle::LifecycleNode * node, MeasurementSource & src, const std::string & label)
{
  // A wrong size, or an unusable sigma on an axis this source fuses, fails configure
  const bool o = src.use_orientation, w = src.use_angular_velocity, a = src.use_linear_acceleration;
  declareParameterOnce(node, src.name + ".linear_acceleration_noise", std::vector<double>{});
  std::vector<double> acc_noise;
  node->get_parameter(src.name + ".linear_acceleration_noise", acc_noise);
  const bool acc_fallback = a && acc_noise.empty();
  if (
    !readNoiseParam(
      node,
      src.name + ".orientation_noise",
      src.orientation_noise,
      {1e-2, 1e-2, 1e-2, 1.0, 1.0, 1.0},
      {o, o, o, false, false, false}) ||
    !readNoiseParam(
      node,
      src.name + ".angular_velocity_noise",
      src.angular_velocity_noise,
      {1e-4, 1e-4, 1e-4, 1.0, 1.0, 1.0},
      {w, w, w, false, false, false}) ||
    !readNoiseParam(
      node,
      src.name + ".linear_velocity_noise",
      src.linear_velocity_noise,
      {1.0, 1.0, 1.0, 1e-1, 1e-1, 1e-1},
      {false, false, false, acc_fallback, acc_fallback, acc_fallback}))
  {
    return false;
  }
  // Accelerometer noise; falls back to the deprecated linear_velocity_noise[3..5]
  if (!acc_noise.empty()) {
    const std::string bad = invalidNoiseList(acc_noise, {a, a, a});
    if (!bad.empty()) {
      RCLCPP_ERROR(node->get_logger(), "%s.linear_acceleration_noise %s", src.name.c_str(), bad.c_str());
      return false;
    }
  }
  if (acc_noise.size() == 3) {
    src.linear_acceleration_noise = Eigen::Vector3d(acc_noise[0], acc_noise[1], acc_noise[2]);
  } else {
    src.linear_acceleration_noise = src.linear_velocity_noise.tail<3>();
    if (src.use_linear_acceleration) {
      RCLCPP_WARN(
        node->get_logger(),
        "%s source '%s': linear_acceleration_noise (3 values) not set; using the deprecated "
        "linear_velocity_noise[3..5] as accelerometer noise.",
        label.c_str(),
        src.name.c_str());
    }
  }
  return true;
}

/// Take a received message as the source's latest one, noting whether it starts a new segment; a message with an
/// implausible speed is dropped. Requires sources_mutex_.
static void receiveOdometry(
  MeasurementSource & src,
  const nav_msgs::msg::Odometry::SharedPtr & msg,
  const rclcpp::MessageInfo & info,
  const rclcpp::Logger & logger,
  const rclcpp::Clock::SharedPtr & clock)
{
  // Interval since the previous usable message, also one no tick took: a pose-difference twist is the mean
  // velocity over it
  const double stamp = rclcpp::Time(msg->header.stamp).seconds();
  const double speed = fusedLinearSpeed(*msg, src.twist_mask);
  const bool spike = speed > kMaxLinearSpeed && !(msg->twist.covariance[0] < 0.0);
  if (!spike) {
    src.previous_odom_interval = src.latest_odom_interval;
    src.latest_odom_interval = src.last_received_odom_stamp >= 0.0 ? stamp - src.last_received_odom_stamp : 0.0;
    src.last_received_odom_stamp = stamp;
  }
  if (startsNewSegment(msg->twist.covariance)) src.restart_latched = true;
  // A restarted producer starts in a new frame, even if its marked first message was lost
  std::array<uint8_t, RMW_GID_STORAGE_SIZE> gid;
  std::copy_n(info.get_rmw_message_info().publisher_gid.data, gid.size(), gid.begin());
  if (gid != src.publisher_gid) {
    if (src.publisher_gid != std::array<uint8_t, RMW_GID_STORAGE_SIZE>{}) {
      RCLCPP_INFO(
        logger,
        "\033[34m[Transform]\033[0m Source '%s' has a new publisher: its pose starts a new segment",
        src.name.c_str());
      src.restart_latched = true;
      src.latest_odom_interval = 0.0;
      src.twist_covariance_seen = false;  // the new one may never fill it
    }
    src.publisher_gid = gid;
  }
  if (spike) {
    // A scan-matcher slip has no usable pose either: an odom_ref fitted to it would carry the slip into every
    // later pose. Drop the whole message, as if it had been lost
    src.spike_dropped = true;
    RCLCPP_WARN_THROTTLE(
      logger,
      *clock,
      1000,
      "\033[34m[Transform]\033[0m Source '%s' sent an implausible linear speed of %.1f m/s at %.3f: message "
      "dropped",
      src.name.c_str(),
      speed,
      stamp);
    return;
  }
  src.follows_spike = std::exchange(src.spike_dropped, false) && src.twist_interval_mean;
  src.latest_odom = msg;
  src.has_new_data = true;
}

/// Declare and read the sources named in `list_param`, subscribe to them and append them to `out`. The callbacks write
/// the latest message into `out` under `mtx`. False (with an ERROR) if a source is configured wrongly.
static bool parseSources(
  rclcpp_lifecycle::LifecycleNode * node,
  const std::string & list_param,
  std::vector<MeasurementSource> & out,
  std::mutex & mtx,
  const std::string & label)
{
  declareParameterOnce(node, list_param, std::vector<std::string>{});
  std::vector<std::string> names;
  node->get_parameter(list_param, names);

  for (const auto & src_name : names) {
    MeasurementSource src;
    src.name = src_name;

    declareParameterOnce(node, src_name + ".type", std::string("odom"));
    declareParameterOnce(node, src_name + ".topic", std::string(""));
    node->get_parameter(src_name + ".type", src.type);
    node->get_parameter(src_name + ".topic", src.topic);

    if (src.type != "odom" && src.type != "imu") {
      RCLCPP_ERROR(
        node->get_logger(),
        "%s source '%s' has unknown type '%s' (expected \"odom\" or \"imu\").",
        label.c_str(),
        src_name.c_str(),
        src.type.c_str());
      return false;
    }
    if (src.topic.empty()) {
      RCLCPP_WARN(node->get_logger(), "%s source '%s' has no topic, skipping.", label.c_str(), src_name.c_str());
      continue;
    }
    declareParameterOnce(node, src_name + ".outlier_threshold", 0.0);
    node->get_parameter(src_name + ".outlier_threshold", src.update_options.outlier_threshold);
    src.outlier_accept_after =
      static_cast<int>(declareParameterOnce(node, src_name + ".outlier_accept_after", static_cast<int64_t>(0)));
    src.use_message_covariance = declareParameterOnce(node, src_name + ".use_message_covariance", false);

    size_t idx = out.size();

    if (src.type == "imu") {
      // IMU-specific params
      declareParameterOnce(node, src_name + ".imu_frame", std::string("imu_link"));
      declareParameterOnce(node, src_name + ".use_orientation", true);
      declareParameterOnce(node, src_name + ".use_angular_velocity", true);
      declareParameterOnce(node, src_name + ".use_linear_acceleration", false);
      declareParameterOnce(node, src_name + ".use_absolute_yaw", false);
      declareParameterOnce(node, src_name + ".gravity", 9.80511);
      declareParameterOnce(node, src_name + ".gravity_compensated", false);

      node->get_parameter(src_name + ".imu_frame", src.imu_frame);
      node->get_parameter(src_name + ".use_orientation", src.use_orientation);
      node->get_parameter(src_name + ".use_angular_velocity", src.use_angular_velocity);
      node->get_parameter(src_name + ".use_linear_acceleration", src.use_linear_acceleration);
      node->get_parameter(src_name + ".use_absolute_yaw", src.use_absolute_yaw);
      node->get_parameter(src_name + ".gravity", src.gravity);
      node->get_parameter(src_name + ".gravity_compensated", src.gravity_compensated);

      if (!readImuNoise(node, src, label)) return false;

      src.imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
        src.topic, rclcpp::SensorDataQoS(), [&out, &mtx, idx](const sensor_msgs::msg::Imu::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mtx);
          if (idx < out.size()) {
            out[idx].latest_imu = msg;
            out[idx].has_new_data = true;
          }
        });

      RCLCPP_INFO(
        node->get_logger(),
        "%s source '%s' [imu] on '%s' frame '%s'",
        label.c_str(),
        src_name.c_str(),
        src.topic.c_str(),
        src.imu_frame.c_str());

    } else {
      // Odom-type params
      declareParameterOnce(node, src_name + ".pose_mask", std::vector<bool>{false, false, false, false, false, false});
      declareParameterOnce(node, src_name + ".twist_mask", std::vector<bool>{false, false, false, false, false, false});

      std::vector<bool> pm, tm;
      node->get_parameter(src_name + ".pose_mask", pm);
      node->get_parameter(src_name + ".twist_mask", tm);
      for (size_t i = 0; i < 6 && i < pm.size(); ++i) src.pose_mask[i] = pm[i];
      for (size_t i = 0; i < 6 && i < tm.size(); ++i) src.twist_mask[i] = tm[i];
      src.twist_interval_mean = declareParameterOnce(node, src_name + ".twist_interval_mean", false);

      if (
        !readNoiseParam(
          node, src_name + ".pose_noise", src.pose_noise, {1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2}, src.pose_mask) ||
        !readNoiseParam(
          node, src_name + ".twist_noise", src.twist_noise, {1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2}, src.twist_mask))
      {
        return false;
      }

      src.odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
        src.topic,
        rclcpp::SensorDataQoS(),
        [&out, &mtx, idx, logger = node->get_logger(), clock = node->get_clock()](
          const nav_msgs::msg::Odometry::SharedPtr msg, const rclcpp::MessageInfo & info) {
          std::lock_guard<std::mutex> lock(mtx);
          if (idx < out.size()) {
            receiveOdometry(out[idx], msg, info, logger, clock);
          }
        });

      RCLCPP_INFO(
        node->get_logger(), "%s source '%s' [odom] on '%s'", label.c_str(), src_name.c_str(), src.topic.c_str());
    }

    out.push_back(std::move(src));
  }
  return true;
}

static bool finite3(const geometry_msgs::msg::Vector3 & v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

/// Why an odometry message cannot be fused with this source's masks (nullptr if it can).
static const char * invalidOdometryField(const nav_msgs::msg::Odometry & msg, const MeasurementSource & src)
{
  const auto & m = src.pose_mask;
  const auto & p = msg.pose.pose.position;
  const auto & q = msg.pose.pose.orientation;
  if (
    (m[0] || m[1] || m[2] || m[3] || m[4] || m[5]) && !(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)))
  {
    return "non-finite position";
  }
  if (m[0] || m[1] || m[2]) {
    const double n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!std::isfinite(n2) || n2 < 0.5) return "non-finite or degenerate orientation quaternion";
  }
  const auto & a = msg.twist.twist.angular;
  const auto & l = msg.twist.twist.linear;
  const double twist[6] = {a.x, a.y, a.z, l.x, l.y, l.z};
  for (int i = 0; i < 6; ++i) {
    if (src.twist_mask[static_cast<size_t>(i)] && !std::isfinite(twist[i])) return "non-finite twist";
  }
  return nullptr;
}

/// Same stamp, pose and twist.
static bool sameOdometry(const nav_msgs::msg::Odometry & a, const nav_msgs::msg::Odometry & b)
{
  return a.header.stamp == b.header.stamp && a.pose.pose == b.pose.pose && a.twist.twist == b.twist.twist;
}

// ---------------------------------------------------------------------------
// Lifecycle: on_configure
// ---------------------------------------------------------------------------

EidosTransformNode::CallbackReturn EidosTransformNode::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring...");

  // Parameters
  declareParameterOnce(this, "tick_rate", 200.0);
  declareParameterOnce(this, "tick_mode", std::string("ros_time"));
  declareParameterOnce(this, "history_window", 5.0);
  declareParameterOnce(this, "odom_source_timeout", 0.5);
  declareParameterOnce(this, "dead_reckoning_timeout", 2.0);
  declareParameterOnce(this, "predict_history", 120.0);
  declareParameterOnce(this, "map_source_timeout", 2.0);
  declareParameterOnce(this, "frames.odom", std::string("odom"));
  declareParameterOnce(this, "frames.base_link", std::string("base_footprint"));
  declareParameterOnce(this, "frames.map", std::string("map"));
  declareParameterOnce(this, "frames.utm", std::string("utm"));
  declareParameterOnce(this, "topics.odom", std::string("transform/odometry"));
  declareParameterOnce(this, "topics.map_odom", std::string("transform/map_odometry"));
  declareParameterOnce(this, "topics.map_valid", std::string("transform/map_valid"));
  declareParameterOnce(this, "topics.utm_to_map", std::string(""));
  declareParameterOnce(this, "topics.predict_service", std::string("transform/predict_relative"));
  declareParameterOnce(this, "ekf.plugin", std::string("eidos_transform::HolonomicEKF"));
  declareParameterOnce(this, "ekf.name", std::string("holonomic_ekf"));

  get_parameter("tick_rate", tick_rate_);
  std::string tick_mode;
  get_parameter("tick_mode", tick_mode);
  if (tick_mode != "ros_time" && tick_mode != "wall") {
    RCLCPP_ERROR(get_logger(), "tick_mode must be 'ros_time' or 'wall', got '%s'", tick_mode.c_str());
    return CallbackReturn::FAILURE;
  }
  tick_on_ros_time_ = tick_mode == "ros_time";
  get_parameter("history_window", history_window_);
  get_parameter("odom_source_timeout", odom_source_timeout_);
  get_parameter("dead_reckoning_timeout", dead_reckoning_timeout_);
  if (!(dead_reckoning_timeout_ >= odom_source_timeout_)) {
    RCLCPP_WARN(
      get_logger(),
      "dead_reckoning_timeout %.2f is below odom_source_timeout %.2f; using %.2f",
      dead_reckoning_timeout_,
      odom_source_timeout_,
      odom_source_timeout_);
    dead_reckoning_timeout_ = odom_source_timeout_;
  }
  double predict_history = 120.0;
  get_parameter("predict_history", predict_history);
  get_parameter("map_source_timeout", map_source_timeout_);
  pose_history_ = PoseHistory(predict_history, kMaxHistoryGap, kPredictExtrapolationTicks / tick_rate_);
  get_parameter("frames.odom", odom_frame_);
  get_parameter("frames.base_link", base_link_frame_);
  get_parameter("frames.map", map_frame_);
  get_parameter("frames.utm", utm_frame_);
  get_parameter("topics.odom", odom_topic_);
  get_parameter("topics.map_odom", map_odom_topic_);
  get_parameter("topics.map_valid", map_valid_topic_);
  get_parameter("topics.utm_to_map", utm_to_map_topic_);

  std::string predict_service_topic;
  get_parameter("topics.predict_service", predict_service_topic);
  get_parameter("ekf.plugin", ekf_plugin_name_);

  std::string ekf_name;
  get_parameter("ekf.name", ekf_name);

  // Load dual EKF plugins (same type, separate instances)
  try {
    local_ekf_ = ekf_loader_.createSharedInstance(ekf_plugin_name_);
    local_ekf_->initialize(ekf_name, shared_from_this());

    global_ekf_ = ekf_loader_.createSharedInstance(ekf_plugin_name_);
    global_ekf_->initialize(ekf_name + "_global", shared_from_this());

    RCLCPP_INFO(
      get_logger(), "\033[34m[Transform]\033[0m Loaded dual EKF: %s (local + global)", ekf_plugin_name_.c_str());
  } catch (const pluginlib::PluginlibException & ex) {
    RCLCPP_ERROR(get_logger(), "Failed to load EKF plugin '%s': %s", ekf_plugin_name_.c_str(), ex.what());
    return CallbackReturn::FAILURE;
  }

  if (
    !parseSources(this, "odom_sources", odom_sources_, sources_mutex_, "Odom") ||
    !parseSources(this, "map_sources", map_sources_, sources_mutex_, "Map"))
  {
    odom_sources_.clear();
    map_sources_.clear();
    return CallbackReturn::FAILURE;
  }

  warnConflictingSources();

  // TF
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Odom publisher
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
  if (!map_odom_topic_.empty()) map_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(map_odom_topic_, 10);
  if (!map_valid_topic_.empty()) {
    map_valid_pub_ = create_publisher<std_msgs::msg::Bool>(map_valid_topic_, rclcpp::QoS(1).transient_local());
  }

  // UTM to map subscriber
  if (!utm_to_map_topic_.empty()) {
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    utm_to_map_may_be_latched_ = true;  // by this node before a cleanup or a restart
    utm_to_map_nonfinite_warned_ = false;
    utm_to_map_sub_ = create_subscription<geometry_msgs::msg::TransformStamped>(
      utm_to_map_topic_,
      rclcpp::QoS(1).transient_local(),
      std::bind(&EidosTransformNode::utmToMapCallback, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "UTM-to-map on topic '%s'", utm_to_map_topic_.c_str());
  }

  // PredictRelativeTransform service, in its own callback group: eidos waits for the answer, which must not queue
  // behind the source subscriptions
  predict_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  predict_srv_ = create_service<eidos_msgs::srv::PredictRelativeTransform>(
    predict_service_topic,
    std::bind(
      &EidosTransformNode::predictRelativeTransformCallback, this, std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS(),
    predict_callback_group_);

  // Tick callback group
  tick_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  warnUnusedParameters();

  RCLCPP_INFO(get_logger(), "Configuration complete.");
  return CallbackReturn::SUCCESS;
}

void EidosTransformNode::warnConflictingSources()
{
  // A front end's scan-matched pose and the optimised graph's keyframe pose disagree after every graph correction until
  // the front end re-anchors, so fusing both makes map->odom flip-flop
  std::vector<std::string> map_pose_sources;
  for (const auto & src : map_sources_) {
    if (std::any_of(src.pose_mask.begin(), src.pose_mask.end(), [](bool b) { return b; })) {
      map_pose_sources.push_back(src.name);
    }
  }
  if (map_pose_sources.size() > 1) {
    std::string names;
    for (const auto & n : map_pose_sources) names += (names.empty() ? "'" : ", '") + n + "'";
    RCLCPP_WARN(
      get_logger(),
      "Map sources %s all fuse a map-frame pose. If they come from different graph epochs (e.g. liso/odometry and "
      "slam/odometry), map->odom will jump back and forth after every graph correction; fuse only one.",
      names.c_str());
  }

  // An IMU's absolute yaw contradicts an odom source's own yaw
  for (const auto & imu : odom_sources_) {
    if (imu.type != "imu" || !imu.use_orientation || !imu.use_absolute_yaw) continue;
    for (const auto & other : odom_sources_) {
      if (other.type != "imu" && other.pose_mask[2]) {
        RCLCPP_WARN(
          get_logger(),
          "Odom sources '%s' (IMU, use_absolute_yaw) and '%s' (pose yaw) both set the odom-frame heading; "
          "they will fight unless both report yaw in the same frame.",
          imu.name.c_str(),
          other.name.c_str());
      }
    }
  }
}

void EidosTransformNode::warnUnusedParameters()
{
  // ROS silently ignores configured parameters that nothing declares: name them
  std::string unused;
  size_t num_unused = 0;
  for (const auto & entry : get_node_parameters_interface()->get_parameter_overrides()) {
    if (has_parameter(entry.first)) continue;
    unused += (unused.empty() ? "" : ", ") + entry.first;
    ++num_unused;
  }
  if (num_unused > 0) {
    RCLCPP_WARN(
      get_logger(),
      "%zu configured parameter(s) are not used (misspelled, obsolete, or a source not listed in odom_sources / "
      "map_sources?): %s",
      num_unused,
      unused.c_str());
  }
}

// ---------------------------------------------------------------------------
// Lifecycle: on_activate / on_deactivate / on_cleanup / on_shutdown
// ---------------------------------------------------------------------------

EidosTransformNode::CallbackReturn EidosTransformNode::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating...");

  odom_pub_->on_activate();
  if (map_odom_pub_) map_odom_pub_->on_activate();
  if (map_valid_pub_) map_valid_pub_->on_activate();
  map_valid_state_ = -1;
  publishMapValid(false);
  local_ekf_->activate();
  global_ekf_->activate();

  first_tick_ = true;
  resetEstimates();  // also after a deactivation: start anew, from messages received from now on

  // On the ROS clock a replay gets tick_rate ticks per second of data at any playback rate (at most one per /clock
  // update); on the wall clock the ticks per second of data depend on the playback rate
  if (tick_on_ros_time_) {
    tick_timer_ = rclcpp::create_timer(
      get_node_base_interface(),
      get_node_timers_interface(),
      get_clock(),
      rclcpp::Duration::from_seconds(1.0 / tick_rate_),
      std::bind(&EidosTransformNode::tick, this),
      tick_callback_group_);
  } else {
    tick_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / tick_rate_)),
      std::bind(&EidosTransformNode::tick, this),
      tick_callback_group_);
  }

  active_ = true;
  RCLCPP_INFO(
    get_logger(), "Active. Tick rate: %.1f Hz on the %s clock", tick_rate_, tick_on_ros_time_ ? "ROS" : "wall");
  return CallbackReturn::SUCCESS;
}

EidosTransformNode::CallbackReturn EidosTransformNode::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating...");
  active_ = false;
  // Waits for a tick in flight; one the executor has already taken starts after this and returns at once (inactive)
  std::lock_guard<std::mutex> tick_lock(tick_mutex_);
  if (tick_timer_) {
    tick_timer_->cancel();
    tick_timer_.reset();
  }
  local_ekf_->deactivate();
  global_ekf_->deactivate();
  publishMapValid(false);
  odom_pub_->on_deactivate();
  if (map_odom_pub_) map_odom_pub_->on_deactivate();
  if (map_valid_pub_) map_valid_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

EidosTransformNode::CallbackReturn EidosTransformNode::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning up...");
  std::lock_guard<std::mutex> tick_lock(tick_mutex_);
  tick_timer_.reset();
  local_ekf_.reset();
  global_ekf_.reset();
  odom_sources_.clear();
  map_sources_.clear();
  odom_pub_.reset();
  map_odom_pub_.reset();
  map_valid_pub_.reset();
  utm_to_map_sub_.reset();
  predict_srv_.reset();
  predict_callback_group_.reset();
  tf_broadcaster_.reset();
  static_tf_broadcaster_.reset();
  tf_listener_.reset();  // before the buffer it writes into
  tf_buffer_.reset();
  return CallbackReturn::SUCCESS;
}

EidosTransformNode::CallbackReturn EidosTransformNode::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Shutting down...");
  // Shutdown from ACTIVE skips on_deactivate: stop the tick here
  active_ = false;
  std::lock_guard<std::mutex> tick_lock(tick_mutex_);
  if (tick_timer_) tick_timer_->cancel();
  return CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------
// Tick loop
// ---------------------------------------------------------------------------

void EidosTransformNode::tick()
{
  // Excludes on_deactivate / on_cleanup; after deactivation the members used here may be gone
  std::lock_guard<std::mutex> tick_lock(tick_mutex_);
  if (!active_) return;
  rclcpp::Time now = this->now();
  if (now.nanoseconds() == 0) return;

  double dt = 0.0;
  if (first_tick_) {
    first_tick_ = false;
    last_tick_time_ = now;
    global_ekf_time_ = now.seconds();
    restartGlobalHistory(global_ekf_time_);
    RCLCPP_INFO(get_logger(), "\033[34m[Transform]\033[0m First tick");
    return;
  }
  dt = (now - last_tick_time_).seconds();
  if (dt < -kMaxTimeStepBack) {
    resetAfterTimeJump(-dt);
    return;
  }
  if (dt <= 0.0) return;
  if (dt > kMaxTickStep) {
    skipStalledTick(now, dt);
    return;
  }
  last_tick_time_ = now;
  double now_sec = now.seconds();
  checkMapOutage(now_sec);
  // This stall is predicted over, but the velocity is stale by now and the messages under way are from before it
  if (dt > odom_source_timeout_ && has_map_source_data_ && map_source_timeout_ > 0.0) map_quiet_since_ = now_sec;

  // Local EKF fuses odom sources immediately; the global EKF gets both odom and map sources via records.
  // local_ekf_ is only touched under sources_mutex_ since the predict service reads it from another thread.
  std::vector<MeasurementRecord> new_measurements;
  {
    std::lock_guard<std::mutex> lock(sources_mutex_);
    // Sum the pose uncertainty the motion model adds over this tick in odom-frame coordinates: the difference of the
    // sum between two times is the covariance PredictRelativeTransform reports
    const gtsam::Matrix6 cov_before = local_ekf_->poseCovariance();
    local_ekf_->predict(dt);
    const gtsam::Matrix6 Ad = local_ekf_->pose().AdjointMap();
    motion_cov_ += Ad * psdPart(local_ekf_->poseCovariance() - cov_before) * Ad.transpose();

    bool reanchor_map = false;
    for (auto & src : odom_sources_) {
      if (!src.has_new_data) continue;
      src.has_new_data = false;
      MeasurementRecord rec;
      if (!makeRecord(src, true, rec)) continue;
      if (decideOdomRecord(src, rec, now_sec)) reanchor_map = true;
      fuseIntoLocal(src, rec, now_sec);
      // A re-referenced pose carries no motion, but for a source without a twist it has to end the hold
      markObserved(local_liveness_, rec, rec.rereference && observesLinearTwist(src), now_sec);
      if (!dropBeyondHistory(rec, now_sec)) new_measurements.push_back(rec);
      if (!src.logged_first_msg) {
        RCLCPP_INFO(
          get_logger(),
          "\033[34m[Transform]\033[0m First odom source '%s' on '%s'",
          src.name.c_str(),
          src.topic.c_str());
        src.logged_first_msg = true;
      }
    }
    if (reanchor_map) {
      for (auto & src : map_sources_) src.ungate_next = true;
    }

    for (auto & src : map_sources_) {
      if (!src.has_new_data) continue;
      src.has_new_data = false;
      MeasurementRecord rec;
      if (!makeRecord(src, false, rec)) continue;
      // A pose the global EKF never gets must neither count as map data nor use up ungate_next
      if (dropBeyondHistory(rec, now_sec)) continue;
      decideMapRecord(src, rec);
      has_map_source_data_ = true;
      // A re-published old pose (e.g. of an idle keyframe) does not keep the map frame live
      if (now_sec - rec.time <= map_source_timeout_) {
        last_map_source_time_ = now_sec;
      }
      new_measurements.push_back(rec);
      if (!src.logged_first_msg) {
        RCLCPP_INFO(
          get_logger(),
          "\033[34m[Transform]\033[0m First map source '%s' on '%s'",
          src.name.c_str(),
          src.topic.c_str());
        src.logged_first_msg = true;
      }
    }

    holdLocalVelocity(now_sec);
    const bool observed = local_liveness_.linear >= 0.0 &&
                          now_sec - local_liveness_.linear <= observationTimeout(local_liveness_.linear_interval);
    pose_history_.push(now_sec, local_ekf_->pose(), observed, motion_cov_);
  }

  // ---- Global EKF: delayed measurement handling (rewind-replay) ----
  decideGlobalUpdates(new_measurements, now_sec);
  global_ekf_->predict(dt);
  global_ekf_time_ = now_sec;
  // Before this tick's snapshot, so that replays from it start without the stale velocity
  holdGlobalVelocity(now_sec);

  // Snapshots hold the state at their time including every measurement stamped at or before it,
  // so anything stamped at or before the latest snapshot must be replayed from an earlier one.
  const double latest_snapshot_time = global_state_history_.back().time;
  std::vector<MeasurementRecord> immediate;
  double oldest_delayed = now_sec;
  bool needs_rewind = false;
  for (auto & rec : new_measurements) {
    rec.time = std::min(rec.time, now_sec);
    if (rec.time <= latest_snapshot_time) {
      needs_rewind = true;
      oldest_delayed = std::min(oldest_delayed, rec.time);
      if (replaceRepublished(rec)) continue;
    } else {
      immediate.push_back(rec);
    }
    global_measurement_history_.push_back(rec);
  }

  if (needs_rewind) {
    rewindAndReplay(oldest_delayed);
  } else {
    std::stable_sort(
      immediate.begin(), immediate.end(), [](const auto & a, const auto & b) { return a.time < b.time; });
    // Stamped inside this tick: the global EKF is already at now, so compensate the latency as in the local EKF
    for (const auto & rec : immediate) {
      applyMeasurement(global_ekf_, rec, true, std::clamp(now_sec - rec.time, 0.0, kMaxLatencyCompensation));
    }
    global_state_history_.push_back(global_ekf_->snapshot(now_sec));
  }

  // Bound history to a time window; anything older can no longer be replayed. One snapshot at or before the window's
  // start stays, to replay any measurement inside it from
  const double cutoff = now_sec - history_window_;
  while (global_state_history_.size() > 1 && global_state_history_[1].time <= cutoff) {
    global_state_history_.pop_front();
  }
  while (!global_measurement_history_.empty() && global_measurement_history_.front().time < cutoff) {
    global_measurement_history_.pop_front();
  }

  recoverNonFiniteState();

  // Broadcast TF and publish odom
  broadcastOdomToBaseTF(now);
  const bool map_valid = !mapOutputQuiet(new_measurements, now_sec) && broadcastMapToOdomTF(now);
  publishOdometry(now);
  publishMapValid(map_valid);
  if (map_valid) publishMapOdometry(now);
}

void EidosTransformNode::fuseIntoLocal(MeasurementSource & src, const MeasurementRecord & rec, double now_sec)
{
  // The local EKF is already at now: compensate the measurement's latency
  const double latency = std::clamp(now_sec - rec.time, 0.0, kMaxLatencyCompensation);
  const gtsam::Pose3 old_ref = src.odom_ref;
  applyMeasurement(local_ekf_, rec, false, latency, &src.odom_ref);
  if (rec.rereference) {
    const gtsam::Pose3 raw = odomMsgToPose3(*rec.odom);
    const gtsam::Pose3 from = old_ref.compose(raw), to = src.odom_ref.compose(raw);
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      1000,
      "\033[34m[Transform]\033[0m Source '%s' starts a new segment at %.3f: re-referenced by %.2f m, %.2f deg; "
      "odom->base_link does not step",
      src.name.c_str(),
      rec.time,
      (to.translation() - from.translation()).norm(),
      std::abs(from.rotation().between(to.rotation()).yaw()) * 180.0 / M_PI);
  }
  if (src.type != "imu" && fusesPose(src)) local_pose_valid_ = true;
}

// ---------------------------------------------------------------------------
// Rewind-Replay for delayed measurements
// ---------------------------------------------------------------------------

void EidosTransformNode::restartGlobalHistory(double now_sec)
{
  global_measurement_history_.clear();
  global_state_history_.clear();
  global_state_history_.push_back(global_ekf_->snapshot(now_sec - history_window_));
}

bool EidosTransformNode::dropBeyondHistory(const MeasurementRecord & rec, double now_sec)
{
  if (rec.time > global_state_history_.front().time && rec.time >= now_sec - history_window_) return false;
  ++dropped_measurements_;
  RCLCPP_WARN_THROTTLE(
    get_logger(),
    *get_clock(),
    1000,
    "\033[34m[Transform]\033[0m Dropping '%s' measurement %.3fs old, beyond history_window %.1fs "
    "(%zu dropped total)",
    rec.src->name.c_str(),
    now_sec - rec.time,
    history_window_,
    dropped_measurements_);
  return true;
}

void EidosTransformNode::rewindAndReplay(double delayed_time)
{
  // Discard snapshots at or after the delayed measurement; they are rebuilt during replay.
  // tick() guarantees the oldest snapshot predates delayed_time.
  while (global_state_history_.size() > 1 && global_state_history_.back().time >= delayed_time) {
    global_state_history_.pop_back();
  }
  const StateSnapshot restore_point = global_state_history_.back();
  global_ekf_->restore(restore_point);

  // Collect all measurements from restore_point time to now, sorted by time
  std::vector<MeasurementRecord> replay;
  for (const auto & rec : global_measurement_history_) {
    if (rec.time > restore_point.time) {
      replay.push_back(rec);
    }
  }
  std::stable_sort(replay.begin(), replay.end(), [](const auto & a, const auto & b) { return a.time < b.time; });

  // Replay: predict between measurements, apply each one, re-snapshot after each distinct timestamp
  double last_time = restore_point.time;
  for (size_t i = 0; i < replay.size(); ++i) {
    const auto & rec = replay[i];
    double replay_dt = rec.time - last_time;
    if (replay_dt > 0.0 && replay_dt <= kMaxTickStep) {
      global_ekf_->predict(replay_dt);
    }
    applyMeasurement(global_ekf_, rec, true, 0.0);
    last_time = rec.time;
    if (i + 1 == replay.size() || replay[i + 1].time > rec.time) {
      global_state_history_.push_back(global_ekf_->snapshot(last_time));
    }
  }

  // Predict to current time
  double final_dt = global_ekf_time_ - last_time;
  if (final_dt > 0.0 && final_dt <= kMaxTickStep) {
    global_ekf_->predict(final_dt);
  }
  global_state_history_.push_back(global_ekf_->snapshot(global_ekf_time_));
}

// ---------------------------------------------------------------------------
// Build a measurement record from a source's latest message
// ---------------------------------------------------------------------------

bool EidosTransformNode::makeRecord(MeasurementSource & src, bool odom_frame, MeasurementRecord & rec)
{
  rec.src = &src;
  rec.odom_frame = odom_frame;

  if (src.type == "imu") {
    if (!src.latest_imu) return false;

    // Resolve imu_frame → base_link rotation (once)
    if (!src.has_imu_tf) {
      try {
        auto tf = tf_buffer_->lookupTransform(base_link_frame_, src.imu_frame, tf2::TimePointZero);
        const auto & r = tf.transform.rotation;
        src.R_base_imu = Eigen::Quaterniond(r.w, r.x, r.y, r.z).toRotationMatrix();
        const auto & t = tf.transform.translation;
        src.t_base_imu = Eigen::Vector3d(t.x, t.y, t.z);
        src.has_imu_tf = true;
        RCLCPP_INFO(
          get_logger(),
          "\033[34m[Transform]\033[0m IMU source '%s': using TF %s <- %s",
          src.name.c_str(),
          base_link_frame_.c_str(),
          src.imu_frame.c_str());
      } catch (const tf2::TransformException & ex) {
        // Without the extrinsic the IMU cannot be fused at all
        const double now_sec = now().seconds();
        if (src.imu_tf_wait_since < 0.0) src.imu_tf_wait_since = now_sec;
        const double waited = now_sec - src.imu_tf_wait_since;
        if (waited > kImuTfErrorAfter) {
          RCLCPP_ERROR_THROTTLE(
            get_logger(),
            *get_clock(),
            5000,
            "IMU source '%s' is NOT fused: no TF %s <- %s after %.0fs of IMU data (wrong imu_frame or missing "
            "static TF?): %s",
            src.name.c_str(),
            base_link_frame_.c_str(),
            src.imu_frame.c_str(),
            waited,
            ex.what());
        } else {
          RCLCPP_INFO_THROTTLE(
            get_logger(),
            *get_clock(),
            5000,
            "IMU source '%s': waiting for TF %s <- %s: %s",
            src.name.c_str(),
            base_link_frame_.c_str(),
            src.imu_frame.c_str(),
            ex.what());
        }
        return false;
      }
    }

    const auto & m = *src.latest_imu;
    const char * bad = nullptr;
    if (src.use_angular_velocity && !finite3(m.angular_velocity)) bad = "angular_velocity";
    if (src.use_linear_acceleration && !finite3(m.linear_acceleration)) bad = "linear_acceleration";
    // A non-finite or degenerate orientation only skips the orientation update, see applyMeasurement
    if (bad) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Dropping '%s' IMU message: non-finite %s", src.name.c_str(), bad);
      return false;
    }

    rec.imu = src.latest_imu;
    rec.time = rclcpp::Time(rec.imu->header.stamp).seconds();
    // A re-publication (same stamp) carries no new information
    if (rec.time == src.last_used_imu_stamp) return false;
    src.last_used_imu_stamp = rec.time;
    if (src.use_linear_acceleration) {
      if (src.last_imu_time > 0.0) rec.imu_dt = rec.time - src.last_imu_time;
      src.last_imu_time = rec.time;
    }
    return true;
  }

  if (!src.latest_odom) return false;
  if (const char * bad = invalidOdometryField(*src.latest_odom, src)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Dropping '%s' odometry message: %s", src.name.c_str(), bad);
    return false;
  }
  // A re-publication of the same pose (e.g. the last keyframe's while idle) carries no new information
  if (src.last_used_odom && sameOdometry(*src.last_used_odom, *src.latest_odom)) return false;
  const nav_msgs::msg::Odometry::SharedPtr previous = std::exchange(src.last_used_odom, src.latest_odom);
  checkFrames(src, *src.latest_odom, odom_frame);
  rec.odom = src.latest_odom;
  rec.time = rclcpp::Time(rec.odom->header.stamp).seconds();
  if (std::any_of(src.twist_mask.begin(), src.twist_mask.end(), [](bool b) { return b; })) {
    const auto & cov = rec.odom->twist.covariance;
    if (std::any_of(cov.begin(), cov.end(), [](double c) { return c != 0.0; })) src.twist_covariance_seen = true;
    rec.twist_unset = twistUnset(odomMsgToTwist(*rec.odom), cov, src.twist_covariance_seen);
    if (rec.twist_unset && !src.unset_twist_logged) {
      RCLCPP_INFO(
        get_logger(),
        "\033[34m[Transform]\033[0m Source '%s' sent a message without a twist (covariance[0] < 0, or all zero after "
        "filling its covariance before): such twists are not fused, only the pose of those messages is",
        src.name.c_str());
      src.unset_twist_logged = true;
    }
    // Taken to a dropped message's pose: the way back from it, not motion
    if (src.follows_spike) rec.twist_unset = true;
    if (odom_frame && previous && (!rec.twist_unset || src.follows_spike)) checkReset(src, *previous, *rec.odom);
    // Nothing left to fuse
    if (rec.twist_unset && std::none_of(src.pose_mask.begin(), src.pose_mask.end(), [](bool b) { return b; })) {
      return false;
    }
    if (!rec.twist_unset) rec.twist_interval = src.latest_odom_interval;
    if (src.twist_interval_mean && src.latest_odom_interval > 0.0 && src.latest_odom_interval <= kMaxTwistInterval) {
      rec.twist_time = rec.time - 0.5 * src.latest_odom_interval;
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// Apply a measurement record to an EKF
// ---------------------------------------------------------------------------

/// Re-initialise velocity DOFs at v with sigma kPosePairVelocitySigma, or as unknown if v is zero.
static void resetVelocityTo(EKFModelPlugin & ekf, const std::array<bool, 6> & mask, const gtsam::Vector6 & v)
{
  ekf.resetVelocity(mask);
  if (!v.isZero()) ekf.updateTwist(v, mask, gtsam::Vector6::Constant(kPosePairVelocitySigma), UpdateOptions{});
}

bool EidosTransformNode::velocityChangeSince(
  bool global, const gtsam::Vector6 & v_now, double t, gtsam::Vector6 & change) const
{
  if (global) {
    return t >= global_velocity_valid_since_ &&
           motionChange(global_state_history_, t, v_now, kMaxTwistLagChange, change);
  }
  return motionChange(local_motion_history_, t, local_motion_, kMaxTwistLagChange, change);
}

void EidosTransformNode::fuseOdometryTwist(
  EKFModelPlugin & ekf, const MeasurementRecord & rec, bool global, const UpdateOptions & options) const
{
  const MeasurementSource & src = *rec.src;
  // The twist covariance is already about the child (base_link) axes
  const gtsam::Vector6 noise =
    src.use_message_covariance
      ? sigmasFromRosCovariance(rec.odom->twist.covariance, Eigen::Matrix3d::Identity(), src.twist_noise)
      : src.twist_noise;
  gtsam::Vector6 z = odomMsgToTwist(*rec.odom);
  // An interval-mean twist is compared with the velocity at the interval's middle, which also covers the latency.
  // An ungated record re-initialises the velocity, so there is nothing to compare it with
  gtsam::Vector6 since_middle;
  if (
    rec.twist_time >= 0.0 && !rec.ungated && velocityChangeSince(global, ekf.velocity(), rec.twist_time, since_middle))
  {
    z += since_middle;
  }
  ekf.updateTwist(z, src.twist_mask, noise, options);
}

void EidosTransformNode::applyMeasurement(
  std::shared_ptr<EKFModelPlugin> & ekf,
  const MeasurementRecord & rec,
  bool global,
  double latency,
  gtsam::Pose3 * odom_ref)
{
  if (!rec.src) {  // a velocity hold
    resetVelocityTo(*ekf, rec.reset_velocity, rec.reset_to);
    return;
  }
  const MeasurementSource & src = *rec.src;
  // Odom-frame absolute pose/yaw are not valid in the map frame; the global EKF only takes their motion
  const bool motion_only = global && rec.odom_frame;
  auto any = [](const std::array<bool, 6> & mask) {
    return std::any_of(mask.begin(), mask.end(), [](bool b) { return b; });
  };
  // A pose measured `latency` ago is compared with the EKF state at its stamp (the current state moved back along the
  // EKF's velocity) and then carried forward to now by the same motion, so that it does not drag the state back. The
  // motion is the mean velocity over the latency, i.e. the current velocity minus half its change since the stamp: with
  // the current velocity alone the pose is carried a*L^2/2 short (1.5 cm for 3 m/s^2 braking and L = 0.1 s)
  gtsam::Vector6 velocity = ekf->velocity();
  gtsam::Vector6 change;
  if (latency > 0.0 && velocityChangeSince(global, ekf->velocity(), rec.time, change)) velocity -= 0.5 * change;
  const gtsam::Pose3 state_at_stamp = propagatePose(ekf->pose(), velocity, -latency);
  UpdateOptions options = src.update_options;
  if (rec.ungated) options.outlier_threshold = 0.0;
  UpdateOptions pose_options = options;
  // Map-frame pose steps (graph corrections, relocalisation) and jumps taken without the gate are not motion: they
  // correct the pose only, unless nothing else observed the global motion when they arrived
  pose_options.pose_only = global && !rec.odom_frame && (!rec.pose_drives_motion || rec.ungated);
  const bool pair = global && rec.pose_velocity.has_value();
  if (any(rec.reset_velocity)) {
    resetVelocityTo(*ekf, rec.reset_velocity, pair ? gtsam::Vector6(gtsam::Vector6::Zero()) : rec.reset_to);
  }
  if (pair) {
    std::array<bool, 6> mask;
    for (size_t i = 0; i < mask.size(); ++i) mask[i] = rec.reset_velocity[i] && src.pose_mask[i];
    ekf->updateTwist(*rec.pose_velocity, mask, gtsam::Vector6::Constant(kPosePairVelocitySigma), UpdateOptions{});
  }

  if (rec.imu) {
    const auto & msg = *rec.imu;
    Eigen::Vector3d gyr_imu(msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z);
    Eigen::Vector3d acc_imu(msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
    Eigen::Vector3d gyr_base = src.R_base_imu * gyr_imu;
    Eigen::Vector3d acc_base = src.R_base_imu * acc_imu;

    // Message covariances are about the IMU axes; the EKF applies noise about base_link's
    const auto imuSigmas = [&](const std::array<double, 9> & cov, const Eigen::Vector3d & fallback) {
      if (!src.use_message_covariance) return fallback;
      const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> C(cov.data());
      return sigmasFromCovariance(C, src.R_base_imu.transpose(), fallback);
    };

    // Angular velocity → twist update
    if (src.use_angular_velocity) {
      gtsam::Vector6 twist = gtsam::Vector6::Zero();
      twist(0) = gyr_base.x();
      twist(1) = gyr_base.y();
      twist(2) = gyr_base.z();
      std::array<bool, 6> mask = {true, true, true, false, false, false};
      gtsam::Vector6 noise = src.angular_velocity_noise;
      noise.head<3>() = imuSigmas(msg.angular_velocity_covariance, noise.head<3>());
      ekf->updateTwist(twist, mask, noise, options);
    }

    // Orientation → pose update (rotation only). The global EKF has roll and pitch from the map poses; the IMU's differ
    // by a few tenths of a degree and, fused in between, would swing map->odom. It takes them only if it removes
    // gravity with its own attitude, which would otherwise rest on the gyro alone in a map outage
    const bool global_gravity = src.use_linear_acceleration && !src.gravity_compensated;
    if (src.use_orientation && (!motion_only || global_gravity) && msg.orientation_covariance[0] >= 0.0) {
      Eigen::Quaterniond q_imu(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z);
      if (q_imu.squaredNorm() > 0.5) {
        q_imu.normalize();
        Eigen::Matrix3d R_meas = q_imu.toRotationMatrix() * src.R_base_imu.transpose();
        gtsam::Rot3 R_world_base(R_meas);
        // The IMU's absolute heading is not in the EKF's frame unless the source is declared to share it
        // (use_absolute_yaw): fuse roll and pitch only. The global EKF never takes yaw from an odom source
        const bool fuse_yaw = !motion_only && src.use_absolute_yaw;
        if (!fuse_yaw) R_world_base = withYaw(R_world_base, state_at_stamp.rotation().yaw());
        // Use the EKF's translation, so that the innovation is the rotation error alone
        gtsam::Pose3 orientation_pose(R_world_base, state_at_stamp.translation());
        // The EKF's own yaw is no measurement: fused, it would shrink the yaw variance at the IMU's rate
        std::array<bool, 6> mask = {true, true, fuse_yaw, false, false, false};
        gtsam::Vector6 noise = src.orientation_noise;
        noise.head<3>() = imuSigmas(msg.orientation_covariance, noise.head<3>());
        ekf->updatePose(propagatePose(orientation_pose, velocity, latency), mask, noise, pose_options);
      }
    }

    // Linear acceleration → gravity and lever-arm compensation, then the EKF integrates it as a control input
    if (src.use_linear_acceleration && rec.imu_dt > 0.0 && rec.imu_dt < 0.1) {
      Eigen::Vector3d acc_compensated = acc_base;

      // Remove gravity if not already compensated by the sensor
      if (!src.gravity_compensated) {
        acc_compensated = removeGravity(acc_base, ekf->pose().rotation().matrix(), src.gravity);
      }

      // An IMU mounted at r also reads the centripetal omega x (omega x r) of base_link's rotation. The
      // angular-acceleration term alpha x r is not modelled
      acc_compensated -= gyr_base.cross(gyr_base.cross(src.t_base_imu));

      const gtsam::Vector6 before = ekf->velocity();
      ekf->updateAcceleration(
        acc_compensated, imuSigmas(msg.linear_acceleration_covariance, src.linear_acceleration_noise), rec.imu_dt);
      if (!global) local_motion_ += ekf->velocity() - before;
    }
    return;
  }

  if (!rec.odom) return;
  const bool twist = any(src.twist_mask) && !rec.twist_unset;
  // An ungated record re-initialises the velocity before its pose, so that the pose is carried over its latency by the
  // measured motion and not by a held (zero) velocity
  const bool twist_first = twist && rec.ungated;
  if (twist_first) {
    // The velocity was unknown since the last pose: drop what that left in the pose-velocity covariance, or the twist
    // would also step the pose
    if (rec.rereference) {
      ekf->resetVelocity({false, false, false, src.twist_mask[3], src.twist_mask[4], src.twist_mask[5]});
    }
    fuseOdometryTwist(*ekf, rec, global, options);
  }
  if (!motion_only && any(src.pose_mask)) {
    // Unfused rotation or translation comes from the state, so that it distorts neither the fused DOFs nor the
    // propagation
    const gtsam::Vector6 carry = twist_first || pair ? ekf->velocity() : velocity;
    const gtsam::Pose3 raw = odomMsgToPose3(*rec.odom);
    if (odom_ref && rec.rereference) {
      // Zero innovation in position and yaw, at any latency (the left offset commutes with propagatePose)
      const gtsam::Pose3 raw_now = propagatePose(withUnfusedFrom(raw, src.pose_mask, state_at_stamp), carry, latency);
      *odom_ref = yawTranslationOffset(ekf->pose(), raw_now, src.pose_mask[2]);
    }
    const gtsam::Pose3 ref = odom_ref ? *odom_ref : gtsam::Pose3();
    const gtsam::Pose3 at_stamp = withUnfusedFrom(ref.compose(raw), src.pose_mask, state_at_stamp);
    // The pose covariance is about the parent frame's axes; the EKF applies noise about base_link's
    const gtsam::Vector6 noise =
      src.use_message_covariance
        ? sigmasFromRosCovariance(
            rec.odom->pose.covariance, (ref.rotation().inverse() * at_stamp.rotation()).matrix(), src.pose_noise)
        : src.pose_noise;
    // An ungated pose is taken in full, not by the gain a tight pose covariance would give it
    UpdateOptions odom_pose_options = pose_options;
    // So is a re-referenced one: its innovation is zero by construction, which must not pass for an observed velocity
    odom_pose_options.reinitialize = (rec.ungated && !rec.connected_pose) || rec.rereference;
    ekf->updatePose(propagatePose(at_stamp, carry, latency), src.pose_mask, noise, odom_pose_options);
  }
  if (twist && !twist_first) fuseOdometryTwist(*ekf, rec, global, options);
}

// ---------------------------------------------------------------------------
// TF broadcasting
// ---------------------------------------------------------------------------

void EidosTransformNode::broadcastOdomToBaseTF(const rclcpp::Time & stamp)
{
  // Until the linear motion was observed once, the pose is the reset's identity, and the first pose of a source in its
  // own frame would be a step of the whole distance. Without a position source odom starts at identity
  if (local_liveness_.linear < 0.0) {
    for (const auto & src : odom_sources_) {
      if (src.pose_mask[3] || src.pose_mask[4] || src.pose_mask[5]) return;
    }
  }
  gtsam::Pose3 p = local_ekf_->pose();
  gtsam::Quaternion q = p.rotation().toQuaternion();
  gtsam::Point3 t = p.translation();

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = stamp;
  tf_msg.header.frame_id = odom_frame_;
  tf_msg.child_frame_id = base_link_frame_;
  tf_msg.transform.translation.x = t.x();
  tf_msg.transform.translation.y = t.y();
  tf_msg.transform.translation.z = t.z();
  tf_msg.transform.rotation.w = q.w();
  tf_msg.transform.rotation.x = q.x();
  tf_msg.transform.rotation.y = q.y();
  tf_msg.transform.rotation.z = q.z();

  tf_broadcaster_->sendTransform(tf_msg);
}

bool EidosTransformNode::broadcastMapToOdomTF(const rclcpp::Time & stamp)
{
  if (!has_map_source_data_) return false;

  if (map_to_odom_withheld_ || !map_started_) {
    // The first map pose re-anchors the global pose, but the front end's first message after a gap may carry no twist:
    // with the global velocity held at zero, map->base_link would stand still. Stay withheld until a map pose is fused
    // with the velocity known, from a twist or from the previous map pose, or for kOutageReanchorPoses map poses
    if (!map_reanchored_ && map_poses_since_outage_ < kOutageReanchorPoses) return false;
    RCLCPP_INFO(
      get_logger(),
      "\033[34m[Transform]\033[0m Map sources are live%s, broadcasting map->odom",
      map_to_odom_withheld_ ? " again" : "");
    map_to_odom_withheld_ = false;
    map_started_ = true;
  }

  // Use local EKF pose directly — both EKFs were just updated in the same tick,
  // so this is exactly the odom→base_link we just broadcast. No TF lookup needed.
  gtsam::Pose3 odom_to_base = local_ekf_->pose();

  // map_to_odom = map_to_base (global EKF) * inv(odom_to_base)
  gtsam::Pose3 map_to_odom = global_ekf_->pose().compose(odom_to_base.inverse());

  gtsam::Quaternion q = map_to_odom.rotation().toQuaternion();
  gtsam::Point3 t = map_to_odom.translation();

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = stamp;
  tf_msg.header.frame_id = map_frame_;
  tf_msg.child_frame_id = odom_frame_;
  tf_msg.transform.translation.x = t.x();
  tf_msg.transform.translation.y = t.y();
  tf_msg.transform.translation.z = t.z();
  tf_msg.transform.rotation.w = q.w();
  tf_msg.transform.rotation.x = q.x();
  tf_msg.transform.rotation.y = q.y();
  tf_msg.transform.rotation.z = q.z();

  tf_broadcaster_->sendTransform(tf_msg);
  return true;
}

// ---------------------------------------------------------------------------
// Publish fused odometry (from local EKF)
// ---------------------------------------------------------------------------

/// Odometry message with an EKF's pose (parent <- base_link) and body twist.
static nav_msgs::msg::Odometry toOdometry(
  const EKFModelPlugin & ekf, const rclcpp::Time & stamp, const std::string & parent, const std::string & child)
{
  gtsam::Pose3 p = ekf.pose();
  gtsam::Vector6 v = ekf.velocity();
  gtsam::Quaternion q = p.rotation().toQuaternion();
  gtsam::Point3 t = p.translation();

  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = stamp;
  odom_msg.header.frame_id = parent;
  odom_msg.child_frame_id = child;

  odom_msg.pose.pose.position.x = t.x();
  odom_msg.pose.pose.position.y = t.y();
  odom_msg.pose.pose.position.z = t.z();
  odom_msg.pose.pose.orientation.w = q.w();
  odom_msg.pose.pose.orientation.x = q.x();
  odom_msg.pose.pose.orientation.y = q.y();
  odom_msg.pose.pose.orientation.z = q.z();

  odom_msg.twist.twist.angular.x = v(0);
  odom_msg.twist.twist.angular.y = v(1);
  odom_msg.twist.twist.angular.z = v(2);
  odom_msg.twist.twist.linear.x = v(3);
  odom_msg.twist.twist.linear.y = v(4);
  odom_msg.twist.twist.linear.z = v(5);
  return odom_msg;
}

void EidosTransformNode::publishOdometry(const rclcpp::Time & stamp)
{
  if (!odom_pub_->is_activated()) return;
  odom_pub_->publish(toOdometry(*local_ekf_, stamp, odom_frame_, base_link_frame_));
}

void EidosTransformNode::publishMapOdometry(const rclcpp::Time & stamp)
{
  if (!map_odom_pub_ || !map_odom_pub_->is_activated()) return;
  map_odom_pub_->publish(toOdometry(*global_ekf_, stamp, map_frame_, base_link_frame_));
}

void EidosTransformNode::publishMapValid(bool valid)
{
  if (!map_valid_pub_ || !map_valid_pub_->is_activated() || map_valid_state_ == static_cast<int>(valid)) return;
  std_msgs::msg::Bool msg;
  msg.data = valid;
  map_valid_pub_->publish(msg);
  map_valid_state_ = static_cast<int>(valid);
}

// ---------------------------------------------------------------------------
// Callbacks
// ---------------------------------------------------------------------------

void EidosTransformNode::utmToMapCallback(const geometry_msgs::msg::TransformStamped::SharedPtr msg)
{
  // /tf_static is latched and tf2 treats it as valid at every time; a later message replaces it
  const UtmToMapMessage kind = classifyUtmToMap(*msg);
  if (kind == UtmToMapMessage::kAnchor) {
    geometry_msgs::msg::TransformStamped utm_to_map = *msg;
    utm_to_map.header.frame_id = utm_frame_;
    utm_to_map.child_frame_id = map_frame_;
    static_tf_broadcaster_->sendTransform(utm_to_map);
    utm_to_map_may_be_latched_ = true;
    RCLCPP_INFO(get_logger(), "\033[34m[Transform]\033[0m Published static utm->map transform on /tf_static.");
    return;
  }
  if (kind == UtmToMapMessage::kNonFinite && !utm_to_map_nonfinite_warned_) {
    RCLCPP_WARN(
      get_logger(),
      "\033[34m[Transform]\033[0m utm->map message with a non-finite transform or degenerate rotation: not "
      "broadcast; utm->map is withdrawn until a valid one arrives (reported once)");
    utm_to_map_nonfinite_warned_ = true;
  }
  if (!utm_to_map_may_be_latched_) return;  // already withdrawn
  // The static broadcaster keeps one transform per child frame: re-parenting map to an unconnected frame replaces the
  // latched utm->map, so that lookups fail instead of returning the previous session's anchor. TF listeners also keep
  // the one sent before this node was reconfigured or restarted, so the first marker is always passed on
  geometry_msgs::msg::TransformStamped unanchored;
  unanchored.header.stamp = msg->header.stamp;
  unanchored.header.frame_id = utm_frame_ + "_unanchored";
  unanchored.child_frame_id = map_frame_;
  unanchored.transform.rotation.w = 1.0;
  static_tf_broadcaster_->sendTransform(unanchored);
  utm_to_map_may_be_latched_ = false;
  RCLCPP_INFO(
    get_logger(),
    "\033[34m[Transform]\033[0m utm->map withdrawn (%s): map is re-parented to '%s' until the next anchor",
    kind == UtmToMapMessage::kWithdraw ? "the SLAM session has no anchor" : "invalid message",
    unanchored.header.frame_id.c_str());
}

void EidosTransformNode::predictRelativeTransformCallback(
  const std::shared_ptr<eidos_msgs::srv::PredictRelativeTransform::Request> request,
  std::shared_ptr<eidos_msgs::srv::PredictRelativeTransform::Response> response)
{
  response->success = false;
  const auto reject = [&](const std::string & reason) {
    response->message = reason;
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "PredictRelativeTransform: [%.3f, %.3f] rejected: %s.",
      request->timestamp_from,
      request->timestamp_to,
      reason.c_str());
  };
  double dt = request->timestamp_to - request->timestamp_from;
  if (!std::isfinite(dt) || dt < 0.0) {
    reject("invalid interval (negative or not finite)");
    return;
  }
  if (!active_) {
    reject("eidos_transform is not active");
    return;
  }

  // Answer with the motion actually estimated over the interval, not the current velocity times its length
  gtsam::Pose3 relative;
  gtsam::Matrix6 cov = gtsam::Matrix6::Zero();
  PoseHistory::Status status;
  bool never_fused;
  {
    std::lock_guard lock(sources_mutex_);
    never_fused = local_liveness_.linear < 0.0;
    status = pose_history_.relative(request->timestamp_from, request->timestamp_to, relative, &cov);
  }
  if (never_fused) {
    reject("no odom source that observes linear motion has been fused yet");
    return;
  }
  if (status != PoseHistory::Status::kOk) {
    static constexpr const char * kReason[] = {
      "ok",
      "timestamp_from is older than the pose history (predict_history)",
      "timestamp_to is newer than the latest tick by more than two tick periods",
      "the pose history has a gap (node inactive, time jump or filter reset)",
      "the odom sources were stale (dead reckoning) inside the interval"};
    reject(kReason[static_cast<int>(status)]);
    return;
  }
  if (!relative.matrix().allFinite() || !cov.allFinite()) {
    reject("non-finite relative pose");
    return;
  }

  gtsam::Quaternion q = relative.rotation().toQuaternion();
  gtsam::Point3 t = relative.translation();

  response->relative_pose.position.x = t.x();
  response->relative_pose.position.y = t.y();
  response->relative_pose.position.z = t.z();
  response->relative_pose.orientation.w = q.w();
  response->relative_pose.orientation.x = q.x();
  response->relative_pose.orientation.y = q.y();
  response->relative_pose.orientation.z = q.z();
  // All zeros if the EKF plugin does not report a pose covariance
  response->covariance = leftCovarianceToRos(cov, relative);
  response->success = true;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

gtsam::Pose3 EidosTransformNode::odomMsgToPose3(const nav_msgs::msg::Odometry & msg)
{
  const auto & p = msg.pose.pose.position;
  const auto & q = msg.pose.pose.orientation;
  // Rot3 does not normalise, and a scaled quaternion would give a non-rotation matrix. A degenerate one, which is only
  // let through when no rotation DOF is fused, maps to identity
  Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
  quat = quat.squaredNorm() >= 0.5 ? quat.normalized() : Eigen::Quaterniond::Identity();
  return gtsam::Pose3(gtsam::Rot3(quat), gtsam::Point3(p.x, p.y, p.z));
}

gtsam::Vector6 EidosTransformNode::odomMsgToTwist(const nav_msgs::msg::Odometry & msg)
{
  const auto & a = msg.twist.twist.angular;
  const auto & l = msg.twist.twist.linear;
  gtsam::Vector6 twist;
  twist << a.x, a.y, a.z, l.x, l.y, l.z;
  return twist;
}

}  // namespace eidos_transform
