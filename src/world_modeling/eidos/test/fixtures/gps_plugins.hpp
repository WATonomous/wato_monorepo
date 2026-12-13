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

// Fixtures for the GpsFactor and GpsIcpRelocalization tests: the plugins run on a real LifecycleNode, MapManager and tf2
// Buffer. The fixtures (friends of the plugins) feed messages straight into the callbacks and call the SLAM hooks the
// way EidosNode does.

#pragma once

#include <gtest/gtest.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <tf2_ros/buffer.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/gps_factor.hpp"
#include "eidos/plugins/relocalization/gps_icp_relocalization.hpp"
#include "eidos/utils/lock_free_pose.hpp"
#include "eidos/utils/utm.hpp"

namespace eidos
{

inline gtsam::Key X(size_t i)
{
  return gtsam::Symbol('x', i);
}

inline builtin_interfaces::msg::Time stampAt(double t)
{
  return rclcpp::Time(static_cast<int64_t>(t * 1e9), RCL_ROS_TIME);
}

// Reference point (zone 17 N); map positions in the tests are offsets from it in the anchor's local frame
// (ENU metres by default, UTM grid metres with anchor_frame "utm").
constexpr double kLat0 = 43.47;
constexpr double kLon0 = -80.54;

class GpsPluginTestBase : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr makeNode(const std::vector<rclcpp::Parameter> & overrides = {})
  {
    static int count = 0;
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    auto node =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("gps_plugin_test_" + std::to_string(count++), options);
    node->declare_parameter("frames.map", std::string("map"));
    node->declare_parameter("frames.base_link", std::string("base_link"));
    buffer_ = std::make_unique<tf2_ros::Buffer>(node->get_clock());
    group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    return node;
  }

  void addStaticTf(const std::string & child, double x, double y, double z)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "base_link";
    tf.child_frame_id = child;
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.translation.z = z;
    tf.transform.rotation.w = 1.0;
    buffer_->setTransform(tf, "test", true);
  }

  /// Latitude/longitude whose zone-17 UTM position is (E0 + east, N0 + north) (@p enu false), or
  /// whose position at height @p alt in the tangent plane at (kLat0, kLon0, 0) is (east, north)
  /// (@p enu true), by Newton iteration.
  static std::pair<double, double> latLonAt(double east, double north, bool enu = false, double alt = 0.0)
  {
    const UtmCoordinate ref = latLonToUtm(kLat0, kLon0, 0.0);
    auto local = [&](double la, double lo) -> Eigen::Vector2d {
      if (enu) return geodeticToEnu(la, lo, alt, kLat0, kLon0, 0.0).head<2>();
      const UtmCoordinate u = latLonToUtm(la, lo, 0.0, ref.zone, ref.is_north);
      return Eigen::Vector2d(u.easting - ref.easting, u.northing - ref.northing);
    };
    double lat = kLat0, lon = kLon0;
    for (int it = 0; it < 8; ++it) {
      const Eigen::Vector2d u = local(lat, lon);
      const Eigen::Vector2d err(east - u.x(), north - u.y());
      const double h = 1e-7;
      const Eigen::Vector2d ua = local(lat + h, lon);
      const Eigen::Vector2d uo = local(lat, lon + h);
      Eigen::Matrix2d J;
      J << (ua.x() - u.x()) / h, (uo.x() - u.x()) / h, (ua.y() - u.y()) / h, (uo.y() - u.y()) / h;
      const Eigen::Vector2d d = J.inverse() * err;
      lat += d.x();
      lon += d.y();
    }
    return {lat, lon};
  }

  MapManager map_manager_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  rclcpp::CallbackGroup::SharedPtr group_;
  LockFreePose estimator_pose_;
  std::atomic<SlamState> state_{SlamState::TRACKING};
};

class GpsFactorTest : public GpsPluginTestBase
{
protected:
  std::unique_ptr<GpsFactor> make(const std::vector<rclcpp::Parameter> & overrides = {})
  {
    auto params = overrides;
    // Tests use ENU anchors unless they set the frame themselves or ask for the code default ("utm").
    enu_ = !use_code_default_frame_;
    bool frame_set = false;
    for (const auto & p : overrides) {
      if (p.get_name() == "gps.anchor_frame") {
        enu_ = p.as_string() == "enu";
        frame_set = true;
      }
    }
    if (!frame_set && !use_code_default_frame_) params.emplace_back("gps.anchor_frame", std::string("enu"));
    params.emplace_back("gps.imu_frame", std::string(""));  // IMU messages are in base_link
    node_ = makeNode(params);
    auto plugin = std::make_unique<GpsFactor>();
    plugin->initialize("gps", node_, buffer_.get(), group_, &map_manager_, &estimator_pose_, &state_);
    plugin->activate();
    return plugin;
  }

  /// An IMU orientation whose heading is @p local_yaw in the local frame's axes (the fixes' frame);
  /// the message carries the true-north heading: local_yaw itself in the ENU frame at the reference,
  /// local_yaw minus the grid convergence there in the UTM grid.
  void imu(GpsFactor & p, double t, double local_yaw, double cov0 = 0.01) const
  {
    const double enu_yaw = enu_ ? local_yaw : local_yaw - utmGridConvergence(kLat0, kLon0, 17);
    auto msg = std::make_shared<sensor_msgs::msg::Imu>();
    msg->header.stamp = stampAt(t);
    msg->header.frame_id = "base_link";
    msg->orientation.z = std::sin(enu_yaw / 2.0);
    msg->orientation.w = std::cos(enu_yaw / 2.0);
    msg->orientation_covariance[0] = cov0;
    p.imuCallback(msg);
  }

  /// A fix at local-frame offset (east, north) from the reference point.
  void fix(
    GpsFactor & p, double t, double east, double north, const std::string & frame = "", double altitude = 100.0) const
  {
    p.gpsCallback(fixMsg(t, east, north, frame, altitude));
  }

  std::shared_ptr<sensor_msgs::msg::NavSatFix> fixMsg(
    double t, double east, double north, const std::string & frame = "", double altitude = 100.0) const
  {
    const auto [lat, lon] = latLonAt(east, north, enu_, std::isfinite(altitude) ? altitude : 0.0);
    auto msg = std::make_shared<sensor_msgs::msg::NavSatFix>();
    msg->header.stamp = stampAt(t);
    msg->header.frame_id = frame;
    msg->status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    msg->latitude = lat;
    msg->longitude = lon;
    msg->altitude = altitude;
    msg->position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    msg->position_covariance[0] = 0.5;
    msg->position_covariance[4] = 0.5;
    msg->position_covariance[8] = 1.0;
    return msg;
  }

  /// One SLAM tick that creates state x_i at (x, y) heading 0: latch, optimize, then the next
  /// tick's produceFactor. Returns the factors delivered.
  /// @p loose_variance: the state's link to the one before is loose (LISO re-acquired at a guess).
  static gtsam::NonlinearFactorGraph tick(
    GpsFactor & p, size_t i, double t, double x, double y = 0.0, double loose_variance = 0.0)
  {
    FactorPlugin & base = p;
    const gtsam::Pose3 pose(gtsam::Rot3(), gtsam::Point3(x, y, 0.0));
    EXPECT_TRUE(base.latchFactor(LatchContext{X(i), t, pose, "liso_factor", loose_variance}).factors.empty());
    gtsam::Values values;
    values.insert(X(i), pose);
    base.onOptimizationComplete(values, false);
    auto out = base.produceFactor(0, t + 0.1);
    EXPECT_FALSE(out.timestamp.has_value());
    gtsam::NonlinearFactorGraph graph;
    for (const auto & f : out.factors) graph.push_back(f);
    return graph;
  }

  /// Like tick(), but the optimized values hold every state created so far, as EidosNode's do.
  gtsam::NonlinearFactorGraph tickAll(
    GpsFactor & p, size_t i, double t, double x, double y = 0.0, double loose_variance = 0.0)
  {
    FactorPlugin & base = p;
    const gtsam::Pose3 pose(gtsam::Rot3(), gtsam::Point3(x, y, 0.0));
    EXPECT_TRUE(base.latchFactor(LatchContext{X(i), t, pose, "liso_factor", loose_variance}).factors.empty());
    if (all_values_.exists(X(i))) {
      all_values_.update(X(i), pose);
    } else {
      all_values_.insert(X(i), pose);
    }
    base.onOptimizationComplete(all_values_, false);
    gtsam::NonlinearFactorGraph graph;
    for (const auto & f : base.produceFactor(0, t + 0.1).factors) graph.push_back(f);
    return graph;
  }

  static bool anchored(const GpsFactor & p)
  {
    return p.offset_initialized_;
  }

  static size_t queued(const GpsFactor & p)
  {
    return p.gps_queue_.size();
  }

  static bool hasImuHeading(const GpsFactor & p)
  {
    return p.has_imu_orientation_.load();
  }

  /// The latched message on utm_to_map_tf, as a subscriber that starts now gets it (nullopt: none).
  std::optional<geometry_msgs::msg::TransformStamped> latchedUtmToMap()
  {
    std::vector<geometry_msgs::msg::TransformStamped> got;
    auto sub = node_->create_subscription<geometry_msgs::msg::TransformStamped>(
      "gps/utm_to_map_tf",
      rclcpp::QoS(1).transient_local(),
      [&](const geometry_msgs::msg::TransformStamped::SharedPtr msg) { got.push_back(*msg); });
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node_->get_node_base_interface());
    for (int i = 0; i < 300 && got.empty(); ++i) {  // up to 3 s for discovery and the latched message
      exec.spin_some(std::chrono::milliseconds(10));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (got.empty()) return std::nullopt;
    EXPECT_EQ(got.size(), 1u);
    return got.back();
  }

  /// Actual QoS of the fix and IMU subscriptions.
  static std::pair<rclcpp::QoS, rclcpp::QoS> subscriptionQos(const GpsFactor & p)
  {
    return {p.gps_sub_->get_actual_qos(), p.imu_sub_->get_actual_qos()};
  }

  bool hasGlobal5(const std::string & key) const
  {
    return map_manager_.retrieveGlobal<std::array<double, 5>>(key).has_value();
  }

  static void feed(GpsFactor & p, const std::shared_ptr<sensor_msgs::msg::NavSatFix> & msg)
  {
    p.gpsCallback(msg);
  }

  /// A tracked pose (consistency.pose_topic) at map (x, y), heading 0, stamped t.
  static void trackedPose(GpsFactor & p, double t, double x, double y)
  {
    auto msg = std::make_shared<nav_msgs::msg::Odometry>();
    msg->header.stamp = stampAt(t);
    msg->header.frame_id = "map";
    msg->pose.pose.position.x = x;
    msg->pose.pose.position.y = y;
    msg->pose.pose.orientation.w = 1.0;
    p.consistencyPoseCallback(msg);
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  gtsam::Values all_values_;
  bool enu_ = true;  ///< fixes and IMU headings are given in the ENU frame (anchor_frame "enu")
  bool use_code_default_frame_ = false;  ///< make() leaves anchor_frame unset (code default "utm")
};

class GpsIcpRelocalizationTest : public GpsPluginTestBase
{
protected:
  static void scan(GpsIcpRelocalization & p, double t)
  {
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    msg->header.stamp = stampAt(t);
    p.lidarCallback(msg);
  }

  static void fix(GpsIcpRelocalization & p, double t)
  {
    auto msg = std::make_shared<sensor_msgs::msg::NavSatFix>();
    msg->header.stamp = stampAt(t);
    msg->status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    msg->latitude = kLat0;
    msg->longitude = kLon0;
    p.gpsCallback(msg);
  }

  static bool hasScan(GpsIcpRelocalization & p)
  {
    std::lock_guard<std::mutex> lock(p.scan_lock_);
    return p.latest_scan_msg_ != nullptr;
  }

  static size_t queued(GpsIcpRelocalization & p)
  {
    std::lock_guard<std::mutex> lock(p.gps_lock_);
    return p.gps_queue_.size();
  }

  /// A prior map of one keyframe at the origin: an irregular scene, anchored so that the fix at (kLat0, kLon0)
  /// is the map origin and true headings are map headings.
  /// @p keyframes: other keyframe positions (x, 0, z), each with the scene seen from (x, 0) as its cloud.
  /// @p antenna: the anchor was made with elevation, from an antenna this high above base_link.
  void loadScene(
    const std::vector<std::pair<double, double>> & keyframes = {{0.0, 0.0}}, std::optional<double> antenna = {})
  {
    MapManager writer;
    for (MapManager * m : {&writer, &map_manager_}) {
      m->registerKeyframeFormat("liso_factor/cloud", "pcl_pcd_binary");
      m->registerGlobalFormat("gps_factor/utm_to_map", "raw_double5");
      m->registerGlobalFormat("gps_factor/anchor_lever", "raw_double3");
    }
    if (antenna) writer.storeGlobal("gps_factor/anchor_lever", gtsam::Point3(0.0, 0.0, *antenna));
    for (size_t k = 0; k < keyframes.size(); ++k) {
      PoseType pose{};
      pose.x = static_cast<float>(keyframes[k].first);
      pose.z = static_cast<float>(keyframes[k].second);
      pose.time = 1.0 + static_cast<double>(k);
      writer.addKeyframe(X(k), pose, "test");
      auto cloud = pcl::make_shared<pcl::PointCloud<PointType>>();
      for (const auto & p : scene(keyframes[k].first)) {
        PointType pt{};
        pt.x = static_cast<float>(p.x());
        pt.y = static_cast<float>(p.y());
        pt.z = static_cast<float>(p.z());
        cloud->push_back(pt);
      }
      writer.store(X(k), "liso_factor/cloud", cloud);
    }
    const UtmCoordinate ref = latLonToUtm(kLat0, kLon0, 0.0);
    writer.storeGlobal(
      "gps_factor/utm_to_map",
      std::array<double, 5>{
        ref.easting, ref.northing, antenna ? kMapAltitude : 0.0, ref.zone * 10.0 + (ref.is_north ? 1.0 : 0.0), 0.0});
    const auto path =
      std::filesystem::temp_directory_path() / ("eidos_test_gps_icp_" + std::to_string(::getpid()) + ".map");
    ASSERT_TRUE(writer.saveMap(path.string()));
    ASSERT_TRUE(map_manager_.loadMap(path.string()));
    std::filesystem::remove(path);
    ASSERT_TRUE(map_manager_.hasPriorMap());
  }

  static constexpr double kMapAltitude = 300.0;  ///< altitude of map z 0 with loadScene(.., antenna)

  /// Walls without any rotational symmetry, seen from (@p x, 0) with yaw 0.
  static std::vector<Eigen::Vector3d> scene(double x)
  {
    std::vector<Eigen::Vector3d> points;
    auto wall = [&](double x0, double y0, double x1, double y1) {
      const int n = static_cast<int>(std::hypot(x1 - x0, y1 - y0) / 0.4);
      for (int i = 0; i <= n; ++i) {
        for (double z = 0.0; z <= 4.0; z += 0.4) {
          points.emplace_back(x0 + (x1 - x0) * i / n - x, y0 + (y1 - y0) * i / n, z);
        }
      }
    };
    wall(-12.0, -6.0, 25.0, -6.0);
    wall(25.0, -6.0, 25.0, 14.0);
    wall(25.0, 14.0, 5.0, 14.0);
    wall(5.0, 14.0, 5.0, 9.0);
    wall(5.0, 9.0, -12.0, 9.0);
    wall(-12.0, 9.0, -12.0, -6.0);
    for (double gx = -12.0; gx <= 25.0; gx += 0.6) {
      for (double gy = -6.0; gy <= 9.0; gy += 0.6) points.emplace_back(gx - x, gy, 0.0);
    }
    return points;
  }

  static void sceneScan(GpsIcpRelocalization & p, double t, double x, double yaw = 0.0)
  {
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    msg->header.stamp = stampAt(t);
    sensor_msgs::PointCloud2Modifier modifier(*msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    const auto points = scene(x);
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> out(*msg, "x");
    const Eigen::AngleAxisd to_body(-yaw, Eigen::Vector3d::UnitZ());
    for (const auto & point : points) {
      const Eigen::Vector3d q = to_body * point;
      out[0] = static_cast<float>(q.x());
      out[1] = static_cast<float>(q.y());
      out[2] = static_cast<float>(q.z());
      ++out;
    }
    p.lidarCallback(msg);
  }

  /// A fix (known covariance) at (@p east, @p north) of the map's anchor.
  static void fixAt(
    GpsIcpRelocalization & p,
    double t,
    double east,
    double north,
    int status = sensor_msgs::msg::NavSatStatus::STATUS_FIX,
    double altitude = 0.0,
    double variance = 0.1)
  {
    const auto [lat, lon] = latLonAt(east, north);
    auto msg = std::make_shared<sensor_msgs::msg::NavSatFix>();
    msg->header.stamp = stampAt(t);
    msg->status.status = status;
    msg->latitude = lat;
    msg->longitude = lon;
    msg->altitude = altitude;
    msg->position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    msg->position_covariance[0] = msg->position_covariance[4] = variance;
    p.gpsCallback(msg);
  }

  /// An IMU sample in base_link's frame with true heading @p yaw, level.
  static void imuAt(GpsIcpRelocalization & p, double t, double yaw)
  {
    auto msg = std::make_shared<sensor_msgs::msg::Imu>();
    msg->header.stamp = stampAt(t);
    msg->orientation.z = std::sin(0.5 * yaw);
    msg->orientation.w = std::cos(0.5 * yaw);
    msg->orientation_covariance[0] = 0.01;
    p.imuCallback(msg);
  }

  static size_t yawSeeds(const GpsIcpRelocalization & p)
  {
    return p.last_yaw_seeds_;
  }

  static small_gicp::PointCloud::Ptr submap(const GpsIcpRelocalization & p)
  {
    return p.cached_submap_;
  }

  static bool hinted(const GpsIcpRelocalization & p)
  {
    return p.hint_.has_value();
  }

  /// A GPS-ICP plugin on the scene, without IMU (every attempt sweeps the yaw unless it has a hint).
  std::unique_ptr<GpsIcpRelocalization> sweeping(std::vector<rclcpp::Parameter> params = {})
  {
    params.emplace_back("gps_icp.num_threads", 1);
    node_ = makeNode(params);
    addStaticTf("velodyne", 0.0, 0.0, 0.0);
    auto p = std::make_unique<GpsIcpRelocalization>();
    p->initialize("gps_icp", node_, buffer_.get(), group_, &map_manager_);
    p->activate();
    return p;
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;

public:
  static std::optional<GpsIcpRelocalization::FixInMap> fixInMap(
    const GpsIcpRelocalization & p, const sensor_msgs::msg::NavSatFix & fix)
  {
    return p.fixInMap(fix);
  }
};

}  // namespace eidos
