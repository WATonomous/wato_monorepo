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

/// GpsFactor: where the UTM-to-map offset is taken when the vehicle moved and turned before the first usable fix.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/gps_factor.hpp"
#include "eidos/utils/utm.hpp"

namespace
{

// The vehicle drives east at a steady speed while its INS heading turns at 0.4 rad/s
constexpr double kLatitude = 43.47;

double longitude(double t)
{
  return -80.54 + 1e-4 * (t - 100.0);
}

double insYaw(double t)
{
  return 1.0 + 0.4 * (t - 100.0);
}

TEST(GpsFactor, OffsetIsTakenAtTheNewestKeyframe)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "gps_factor_test",
    rclcpp::NodeOptions().parameter_overrides(
      {{"gps.gps_topic", std::string("/fix")}, {"gps.imu_topic", std::string("/ins")}}));
  node->declare_parameter("frames.map", "map");
  auto sender = std::make_shared<rclcpp::Node>("sensors");
  auto fix_pub = sender->create_publisher<sensor_msgs::msg::NavSatFix>("/fix", rclcpp::SensorDataQoS());
  auto ins_pub = sender->create_publisher<sensor_msgs::msg::Imu>("/ins", rclcpp::SensorDataQoS());

  tf2_ros::Buffer tf(node->get_clock());
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  eidos::MapManager map;
  eidos::LockFreePose pose;
  std::atomic<eidos::SlamState> state{eidos::SlamState::TRACKING};
  eidos::GpsFactor gps;
  gps.initialize("gps", node, &tf, group, &map, &pose, &state);
  gps.activate();
  const auto connected = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while ((fix_pub->get_subscription_count() == 0 || ins_pub->get_subscription_count() == 0) &&
         std::chrono::steady_clock::now() < connected)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  for (int i = 0; i <= 10; ++i) {  // 100.0 s .. 101.0 s
    const double t = 100.0 + 0.1 * i;
    sensor_msgs::msg::Imu ins;
    ins.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
    ins.orientation.z = std::sin(insYaw(t) / 2.0);
    ins.orientation.w = std::cos(insYaw(t) / 2.0);
    ins_pub->publish(ins);
    sensor_msgs::msg::NavSatFix fix;
    fix.header.stamp = ins.header.stamp;
    fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    fix.latitude = kLatitude;
    fix.longitude = longitude(t);
    fix.position_covariance = {0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01};
    fix_pub->publish(fix);
    executor.spin_some(std::chrono::milliseconds(20));
  }
  const auto received = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
  while (std::chrono::steady_clock::now() < received) executor.spin_some(std::chrono::milliseconds(20));

  // Without a keyframe there is no place in the map to tie the fix to
  EXPECT_TRUE(gps.latchFactor(gtsam::Symbol('x', 0), 100.4).factors.empty());
  EXPECT_FALSE((map.retrieveGlobal<std::array<double, 5>>("gps_factor/utm_to_map").has_value()));

  // A keyframe between two fixes, already moved and turned in the map; the state comes 0.5 s after it
  constexpr double kKeyframe = 100.45;
  eidos::PoseType keyframe{};
  keyframe.x = 10.0f;
  keyframe.y = 5.0f;
  keyframe.yaw = 0.5f;
  keyframe.time = kKeyframe;
  map.addKeyframe(gtsam::Symbol('x', 0), keyframe, "test");
  EXPECT_EQ(gps.latchFactor(gtsam::Symbol('x', 1), 100.95).factors.size(), 1u);

  const auto offset = map.retrieveGlobal<std::array<double, 5>>("gps_factor/utm_to_map");
  ASSERT_TRUE(offset.has_value());
  const double yaw = (*offset)[4];
  EXPECT_NEAR(yaw, insYaw(kKeyframe) - 0.5, 1e-3);
  // The fix at the keyframe's time falls on the keyframe
  const auto utm = eidos::latLonToUtm(kLatitude, longitude(kKeyframe), 0.0);
  EXPECT_NEAR(std::cos(yaw) * utm.easting + std::sin(yaw) * utm.northing - (*offset)[0], 10.0, 0.02);
  EXPECT_NEAR(-std::sin(yaw) * utm.easting + std::cos(yaw) * utm.northing - (*offset)[1], 5.0, 0.02);
  gps.deactivate();
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
