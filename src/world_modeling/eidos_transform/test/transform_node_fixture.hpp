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

#include <gtest/gtest.h>
#include <rcl/time.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <eidos_msgs/srv/predict_relative_transform.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "eidos_transform/eidos_transform_node.hpp"

// EidosTransformNode driven through its topics on a ROS clock the test steps: one tick per step, messages delivered
// in-process before the tick, so every run is identical.

namespace eidos_transform
{

constexpr double kTick = 0.005;  // s, tick_rate 200
constexpr double kSpeed = 10.0;  // m/s
constexpr double kLatency = 0.05;  // s, odometry stamp to arrival
constexpr double kImuLatency = 0.01;  // s
constexpr const char * kPredictService = "test/predict_relative_transform";

/// Transform node with a LISO-like odometry source (10 Hz) and an IMU (100 Hz) on a vehicle driving straight.
class TransformNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }

  void TearDown() override
  {
    executor_.reset();
    if (node_) {
      // Plugin and node hold each other: without cleanup() the node and its TF listener outlive the test
      if (node_->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) node_->deactivate();
      if (node_->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) node_->cleanup();
    }
    node_.reset();
    io_.reset();
  }

  /// extra: parameters that override the defaults below.
  void start(const std::vector<rclcpp::Parameter> & extra = {})
  {
    const std::vector<bool> all(6, true), none(6, false);
    std::vector<rclcpp::Parameter> params = {
      {"tick_rate", 1.0 / kTick},
      {"topics.map_valid", ""},
      {"topics.predict_service", kPredictService},
      {"frames.base_link", "base_link"},
      {"odom_sources", std::vector<std::string>{"liso_odom", "imu_raw"}},
      {"liso_odom.type", "odom"},
      {"liso_odom.topic", "test/liso_odom"},
      {"liso_odom.outlier_threshold", 5.0},
      {"liso_odom.pose_mask", all},
      {"liso_odom.twist_mask", all},
      {"liso_odom.twist_interval_mean", true},
      {"liso_odom.pose_noise", std::vector<double>(6, 1e-3)},
      {"liso_odom.twist_noise", std::vector<double>{5e-2, 5e-2, 5e-2, 1e-1, 3e-2, 3e-2}},
      {"imu_raw.type", "imu"},
      {"imu_raw.topic", "test/imu"},
      {"imu_raw.imu_frame", "base_link"},
      {"imu_raw.use_orientation", true},
      {"imu_raw.use_angular_velocity", true},
      {"imu_raw.use_linear_acceleration", true},
      {"imu_raw.gravity_compensated", true},
      {"imu_raw.orientation_noise", std::vector<double>{1e-2, 1e-2, 1e-2, 1.0, 1.0, 1.0}},
      {"imu_raw.angular_velocity_noise", std::vector<double>{1e-3, 1e-3, 1e-3, 1.0, 1.0, 1.0}},
      {"imu_raw.linear_acceleration_noise", std::vector<double>(3, 0.1)},
      {"liso_map.type", "odom"},
      {"liso_map.topic", "test/liso_map"},
      {"liso_map.outlier_threshold", 5.0},
      {"liso_map.outlier_accept_after", 3},
      {"liso_map.pose_mask", all},
      {"liso_map.twist_mask", none},
      {"liso_map.pose_noise", std::vector<double>(6, 1e-3)},
      {"holonomic_ekf_global.process_noise",
       std::vector<double>{1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-1, 1e-1, 1e-1, 1e-1, 1e-1, 1e-1, 1e-6, 1e-6, 1e-6}},
    };
    for (const auto & p : extra) {
      params.erase(
        std::remove_if(params.begin(), params.end(), [&](const auto & q) { return q.get_name() == p.get_name(); }),
        params.end());
      params.push_back(p);
    }
    node_ = std::make_shared<EidosTransformNode>(
      rclcpp::NodeOptions().use_intra_process_comms(true).parameter_overrides(params));
    io_ = std::make_shared<rclcpp::Node>("transform_test_io", rclcpp::NodeOptions().use_intra_process_comms(true));
    recreateOdomPublisher();
    map_pub_ = io_->create_publisher<nav_msgs::msg::Odometry>("test/liso_map", rclcpp::SensorDataQoS());
    imu_pub_ = io_->create_publisher<sensor_msgs::msg::Imu>("test/imu", rclcpp::SensorDataQoS());
    const auto keep = [](std::optional<nav_msgs::msg::Odometry> & slot) {
      return [&slot](const nav_msgs::msg::Odometry::SharedPtr msg) { slot = *msg; };
    };
    odom_sub_ = io_->create_subscription<nav_msgs::msg::Odometry>("transform/odometry", 10, keep(odom_));
    map_sub_ = io_->create_subscription<nav_msgs::msg::Odometry>("transform/map_odometry", 10, keep(map_));

    rcl_clock_t * clock = node_->get_clock()->get_clock_handle();
    {
      std::lock_guard<std::mutex> lock(node_->get_clock()->get_clock_mutex());
      ASSERT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
    }
    setTime(step_);
    ASSERT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());
    executor_->add_node(io_);
    waitForSubscription();
    // The first tick only initialises the clock
    setTime(++step_);
    for (int i = 0; i < 20; ++i) spinOnce();
  }

  /// Before start(): odometry goes through the middleware instead of in-process, so it carries its publisher's id.
  void useDds()
  {
    odom_options_.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  }

  void waitForSubscription()
  {
    for (int i = 0; i < 2000 && odom_pub_->get_subscription_count() < 1; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_GE(odom_pub_->get_subscription_count(), 1u);
  }

  /// A new publisher on the odometry topic, as after a restart of the producer.
  void recreateOdomPublisher()
  {
    odom_pub_.reset();
    odom_pub_ =
      io_->create_publisher<nav_msgs::msg::Odometry>("test/liso_odom", rclcpp::SensorDataQoS(), odom_options_);
    if (executor_) waitForSubscription();
  }

  /// A new publisher on the map topic; through the middleware after useDds().
  void recreateMapPublisher()
  {
    map_pub_.reset();
    map_pub_ = io_->create_publisher<nav_msgs::msg::Odometry>("test/liso_map", rclcpp::SensorDataQoS(), odom_options_);
    map_dds_ = odom_options_.use_intra_process_comm == rclcpp::IntraProcessSetting::Disable;
    for (int i = 0; i < 2000 && map_pub_->get_subscription_count() < 1; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_GE(map_pub_->get_subscription_count(), 1u);
  }

  double now() const
  {
    return step_ * kTick;
  }

  /// Forward position of the vehicle.
  static double truth(double t)
  {
    return kSpeed * (t - kStart);
  }

  /// A pose of the source: its session's frame (yaw, offset) times the vehicle's pose at the stamp.
  nav_msgs::msg::Odometry measurement(double stamp) const
  {
    nav_msgs::msg::Odometry m;
    m.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(stamp * 1e9)));
    m.header.frame_id = "odom";
    m.child_frame_id = "base_link";
    m.pose.pose.position.x = src_x_ + std::cos(src_yaw_) * truth(stamp);
    m.pose.pose.position.y = src_y_ + std::sin(src_yaw_) * truth(stamp);
    m.pose.pose.orientation.w = std::cos(0.5 * src_yaw_);
    m.pose.pose.orientation.z = std::sin(0.5 * src_yaw_);
    m.twist.twist.linear.x = kSpeed;
    for (size_t i = 0; i < 6; ++i) m.twist.covariance[7 * i] = 0.01;
    return m;
  }

  /// The producer's "no twist, and this pose starts a new segment" (LISO: a session's first match).
  static nav_msgs::msg::Odometry marked(nav_msgs::msg::Odometry m)
  {
    m.twist = geometry_msgs::msg::TwistWithCovariance();
    m.twist.covariance[0] = -2.0;
    return m;
  }

  /// "No twist, but the pose is connected to the previous one" (LISO: a match more than 0.52 s after the last).
  static nav_msgs::msg::Odometry connected(nav_msgs::msg::Odometry m)
  {
    m.twist = geometry_msgs::msg::TwistWithCovariance();
    m.twist.covariance[0] = -1.0;
    return m;
  }

  /// `count` connected matches without a twist, one every `interval` seconds, each followed by the drive to the next.
  void driveConnected(double interval, int count)
  {
    for (int i = 0; i < count && !HasFatalFailure(); ++i) {
      sendOdom(connected(measurement(now() - kLatency)));
      drive(interval, false);
    }
  }

  void sendOdom(const nav_msgs::msg::Odometry & m)
  {
    odom_pub_->publish(m);
    const bool dds = odom_options_.use_intra_process_comm == rclcpp::IntraProcessSetting::Disable;
    for (int i = 0; i < (dds ? 10 : 3); ++i) {
      if (dds) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      spinOnce();
    }
  }

  void sendMap(const nav_msgs::msg::Odometry & m)
  {
    map_pub_->publish(m);
    for (int i = 0; i < (map_dds_ ? 10 : 3); ++i) {
      if (map_dds_) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      spinOnce();
    }
  }

  /// `count` matches with a twist, one every `interval` seconds, each followed by the drive to the next.
  void driveMatches(double interval, int count)
  {
    for (int i = 0; i < count && !HasFatalFailure(); ++i) {
      sendOdom(measurement(now() - kLatency));
      drive(interval, false);
    }
  }

  /// `count` ticks; the map odometry has to be published on each of them, or on none.
  void expectMap(int count, bool published)
  {
    for (int i = 0; i < count; ++i) {
      tick();
      if (HasFatalFailure()) return;
      ASSERT_EQ(map_.has_value(), published) << "tick " << i;
    }
  }

  /// Answer of the PredictRelativeTransform service (null: none within 5 s).
  eidos_msgs::srv::PredictRelativeTransform::Response::SharedPtr predict(double from, double to)
  {
    const auto client = io_->create_client<eidos_msgs::srv::PredictRelativeTransform>(kPredictService);
    if (!client->wait_for_service(std::chrono::seconds(5))) return nullptr;
    auto request = std::make_shared<eidos_msgs::srv::PredictRelativeTransform::Request>();
    request->timestamp_from = from;
    request->timestamp_to = to;
    auto future = client->async_send_request(request);
    for (int i = 0; i < 5000; ++i) {
      spinOnce();
      if (future.wait_for(std::chrono::milliseconds(1)) == std::future_status::ready) return future.get();
    }
    return nullptr;
  }

  /// Node restart by its lifecycle, without cleanup.
  void reactivate(const std::function<void()> & while_inactive)
  {
    ASSERT_EQ(node_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    while_inactive();
    ASSERT_EQ(node_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    // The first tick only initialises the clock
    setTime(++step_);
    for (int i = 0; i < 20; ++i) spinOnce();
  }

  /// One tick (and the IMU message every second one); the outputs are in odom_ and map_ afterwards.
  void tick()
  {
    setTime(++step_);
    if (imu_on_ && step_ % 2 == 0) {
      sensor_msgs::msg::Imu imu;
      imu.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround((now() - kImuLatency) * 1e9)));
      imu.header.frame_id = "base_link";
      imu.orientation.w = std::cos(0.5 * imu_pitch_);
      imu.orientation.y = std::sin(0.5 * imu_pitch_);
      imu.linear_acceleration.x = imu_accel_ - imu_gravity_ * std::sin(imu_pitch_);
      imu.linear_acceleration.z = imu_gravity_ * std::cos(imu_pitch_);
      imu_pub_->publish(imu);
    }
    odom_.reset();
    map_.reset();
    for (int i = 0; i < 2000 && !odom_; ++i) {
      spinOnce();
      if (!odom_) std::this_thread::sleep_for(std::chrono::microseconds(i < 50 ? 0 : 1000));
    }
    ASSERT_TRUE(odom_.has_value()) << "no tick at " << now();
    spinOnce();
    spinOnce();
    if (last_x_) {
      const double step = std::hypot(x() - *last_x_, y() - *last_y_);
      max_step_ = std::max(max_step_, step);
    }
    last_x_ = x();
    last_y_ = y();
    max_vx_ = std::max(max_vx_, vx());
    min_vx_ = std::min(min_vx_, vx());
    max_lag_ = std::max(max_lag_, std::abs(x() - truth(now())));
  }

  /// Drive for `seconds` with the source at 10 Hz (if publish) also on the map topic (if map).
  void drive(double seconds, bool publish, bool map = false)
  {
    const int n = static_cast<int>(std::lround(seconds / kTick));
    for (int i = 0; i < n; ++i) {
      if (publish && i % 20 == 0) {
        sendOdom(measurement(now() - kLatency));
        if (map) sendMap(measurement(now() - kLatency));
      }
      tick();
      if (HasFatalFailure()) return;
    }
  }

  void resetStats()
  {
    max_step_ = 0.0;
    max_vx_ = 0.0;
    min_vx_ = 1e9;
    max_lag_ = 0.0;
  }

  double x() const
  {
    return odom_->pose.pose.position.x;
  }

  double y() const
  {
    return odom_->pose.pose.position.y;
  }

  double yaw() const
  {
    return 2.0 * std::atan2(odom_->pose.pose.orientation.z, odom_->pose.pose.orientation.w);
  }

  double vx() const
  {
    return odom_->twist.twist.linear.x;
  }

  static constexpr double kStart = 100.0;
  /// Largest odom->base_link movement in one tick that is motion: speed x tick + 1 cm
  static constexpr double kMotionStep = kSpeed * kTick + 0.01;

  // The source's frame
  double src_x_ = 0.0, src_y_ = 0.0, src_yaw_ = 0.0;

  bool map_dds_ = false;  ///< The map topic goes through the middleware
  bool imu_on_ = true;
  double imu_accel_ = 0.0;  ///< Forward acceleration the IMU reports (m/s^2)
  double imu_pitch_ = 0.0;  ///< Pitch the IMU reports (rad); the odometry and map poses have none
  double imu_gravity_ = 0.0;  ///< Gravity in its accelerometer reading (m/s^2)

  double max_step_ = 0.0, max_vx_ = 0.0, min_vx_ = 1e9;
  double max_lag_ = 0.0;  ///< Largest |x - truth|
  std::optional<nav_msgs::msg::Odometry> odom_, map_;

  void setTime(int64_t step)
  {
    std::lock_guard<std::mutex> lock(node_->get_clock()->get_clock_mutex());
    ASSERT_EQ(
      rcl_set_ros_time_override(node_->get_clock()->get_clock_handle(), step * static_cast<int64_t>(5000000)),
      RCL_RET_OK);
  }

  void spinOnce()
  {
    executor_->spin_some();
  }

  int64_t step_ = static_cast<int64_t>(kStart / kTick);
  std::optional<double> last_x_, last_y_;
  std::shared_ptr<EidosTransformNode> node_;
  rclcpp::Node::SharedPtr io_;
  rclcpp::PublisherOptions odom_options_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_, map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, map_sub_;
};

}  // namespace eidos_transform
