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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <eidos_msgs/srv/estimate_relative_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "eidos/plugins/visual/visual_keyframes.hpp"

namespace
{

using eidos::VisualFrame;
using eidos::VisualFrameSet;
using eidos::VisualKeyframes;
using eidos_msgs::srv::EstimateRelativePose;

constexpr int64_t kStampNs = 1783465940720308123;  // not representable exactly as a double in s

/// Pose service that keeps frames of its own only if `has_frames`, as the map_anything node does.
class MockPoseServer
{
public:
  struct Call
  {
    bool with_data = false;
    std::vector<int64_t> stamps;
  };

  explicit MockPoseServer(bool has_frames)
  : node_(std::make_shared<rclcpp::Node>("mock_pose_server"))
  , has_frames_(has_frames)
  {
    service_ = node_->create_service<EstimateRelativePose>(
      "/test/estimate_relative_pose",
      [this](
        const EstimateRelativePose::Request::SharedPtr request, EstimateRelativePose::Response::SharedPtr response) {
        Call call;
        call.with_data = true;
        for (const auto * images : {&request->images_a, &request->images_b}) {
          for (const auto & image : *images) {
            call.with_data = call.with_data && !image.data.empty();
            call.stamps.push_back(rclcpp::Time(image.header.stamp).nanoseconds());
          }
        }
        {
          std::lock_guard<std::mutex> lock(mutex_);
          calls_.push_back(call);
        }
        if (!call.with_data && !has_frames_) {
          response->success = false;
          response->need_images = true;
          response->message = "no copy";
          return;
        }
        response->success = true;
        response->relative_pose.position.x = 4.5;
        response->relative_pose.orientation.w = 1.0;
        response->cameras = static_cast<uint32_t>(request->images_a.size());
      });
  }

  std::vector<Call> calls()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return calls_;
  }

  rclcpp::Node::SharedPtr node()
  {
    return node_;
  }

private:
  rclcpp::Node::SharedPtr node_;
  bool has_frames_;
  rclcpp::Service<EstimateRelativePose>::SharedPtr service_;
  std::mutex mutex_;
  std::vector<Call> calls_;
};

VisualFrameSet frameSet(int64_t stamp_ns)
{
  VisualFrameSet set;
  for (const std::string camera : {"camera_pano_nn", "camera_pano_ne"}) {
    auto frame = std::make_shared<VisualFrame>();
    frame->frame_id = camera;
    frame->stamp_ns = stamp_ns;
    frame->stamp = static_cast<double>(stamp_ns) * 1e-9;
    frame->format = "jpeg";
    frame->data = {0xff, 0xd8, 0xff, 0xd9};
    set.frames.push_back(frame);
  }
  set.stamp = set.frames.front()->stamp;
  return set;
}

class VisualKeyframesTest : public ::testing::TestWithParam<std::tuple<bool, bool>>
{
protected:
  void SetUp() override
  {
    const auto [send_refs, has_frames] = GetParam();
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {{"vis.cameras", std::vector<std::string>{"camera_pano_nn", "camera_pano_ne"}},
       {"vis.pose_service", "/test/estimate_relative_pose"},
       {"vis.service_timeout", 5.0},
       {"vis.send_image_refs", send_refs}});
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("visual_keyframes_test", options);
    keyframes_ = std::make_unique<VisualKeyframes>(node_, "vis", nullptr);
    server_ = std::make_unique<MockPoseServer>(has_frames);
    executor_.add_node(node_->get_node_base_interface());
    executor_.add_node(server_->node());
    spinner_ = std::thread([this] { executor_.spin(); });
    for (int i = 0; i < 100 && !keyframes_->servicesReady(false); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    ASSERT_TRUE(keyframes_->servicesReady(false));
  }

  void TearDown() override
  {
    if (spinner_.joinable()) {
      // A cancel before the thread spins is lost, and the join would wait for ever
      while (!executor_.is_spinning()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      executor_.cancel();
      spinner_.join();
    }
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::unique_ptr<VisualKeyframes> keyframes_;
  std::unique_ptr<MockPoseServer> server_;
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::thread spinner_;
};

TEST_P(VisualKeyframesTest, SendsReferencesFirstAndImagesOnlyWhenAsked)
{
  const auto [send_refs, has_frames] = GetParam();
  std::string error;
  const auto estimate = keyframes_->estimateRelativePose(frameSet(kStampNs), frameSet(kStampNs + 250'000'000), error);
  ASSERT_TRUE(estimate.has_value()) << error;
  EXPECT_DOUBLE_EQ(estimate->a_from_b.translation().x(), 4.5);

  const auto calls = server_->calls();
  if (!send_refs) {
    ASSERT_EQ(calls.size(), 1u);
    EXPECT_TRUE(calls[0].with_data);
  } else if (has_frames) {
    ASSERT_EQ(calls.size(), 1u);
    EXPECT_FALSE(calls[0].with_data);
  } else {
    ASSERT_EQ(calls.size(), 2u);
    EXPECT_FALSE(calls[0].with_data);
    EXPECT_TRUE(calls[1].with_data);
  }
  // Stamps reach the server exactly (it matches them against its own frames)
  for (const auto & call : calls) {
    ASSERT_EQ(call.stamps.size(), 4u);
    EXPECT_EQ(call.stamps[0], kStampNs);
    EXPECT_EQ(call.stamps[3], kStampNs + 250'000'000);
  }
}

INSTANTIATE_TEST_SUITE_P(
  RefsAndServerFrames,
  VisualKeyframesTest,
  ::testing::Combine(::testing::Bool(), ::testing::Bool()),
  [](const auto & info) {
    return std::string(std::get<0>(info.param) ? "refs" : "data") +
           (std::get<1>(info.param) ? "_server_has_frames" : "_server_has_none");
  });

/// Ctrl-C closes the ROS context while a plugin's worker is asking the service: an error, not an exception.
/// Only rmw_zenoh_cpp throws there.
TEST(VisualKeyframesShutdown, ASendIntoAClosedContextIsAnError)
{
  auto frame = std::make_shared<VisualFrame>();
  frame->frame_id = "cam";
  frame->format = "jpeg";
  frame->data = {1};
  VisualFrameSet set;
  set.stamp = frame->stamp = 1.0;
  set.frames = {frame};
  for (int round = 0; round < 20; ++round) {
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    auto options = rclcpp::NodeOptions().context(context).parameter_overrides(
      {{"v.cameras", std::vector<std::string>{"cam"}},
       {"v.pose_service", std::string("/shutdown/pose")},
       {"v.service_timeout", 0.02}});
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("visual_keyframes_shutdown", options);
    node->declare_parameter("frames.base_link", "base_link");
    auto service = node->create_service<EstimateRelativePose>(
      "/shutdown/pose", [](const EstimateRelativePose::Request::SharedPtr, EstimateRelativePose::Response::SharedPtr) {
      });  // never spun: no answer
    VisualKeyframes keyframes(node, "v", node->create_callback_group(rclcpp::CallbackGroupType::Reentrant));
    keyframes.activate();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!keyframes.servicesReady(false) && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_TRUE(keyframes.servicesReady(false));
    std::atomic<bool> closed{false};
    std::thread worker([&] {
      std::string error;
      for (int after = 0; after < 3; after += closed) {
        error.clear();
        EXPECT_FALSE(keyframes.estimateRelativePose(set, set, error));
        EXPECT_FALSE(error.empty());
      }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(30 + round));
    context->shutdown("test");
    closed = true;
    worker.join();
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
