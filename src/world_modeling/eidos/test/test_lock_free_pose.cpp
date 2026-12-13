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
#include <thread>
#include <vector>

#include "eidos/utils/lock_free_pose.hpp"

namespace
{

using eidos::LockFreePose;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;

bool bitwiseEqual(const Pose3 & a, const Pose3 & b)
{
  return a.matrix() == b.matrix();
}

TEST(LockFreePose, EmptyUntilStoredAndAfterClear)
{
  LockFreePose slot;
  EXPECT_FALSE(slot.load().has_value());

  const Pose3 p(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3(1.0, 2.0, 3.0));
  slot.store(p);
  auto got = slot.load();
  ASSERT_TRUE(got.has_value());
  EXPECT_TRUE(bitwiseEqual(*got, p));

  EXPECT_FALSE(slot.loadStamped()->stamp.has_value());
  slot.store(p, 12.5);
  ASSERT_TRUE(slot.loadStamped().has_value());
  EXPECT_EQ(slot.loadStamped()->stamp, 12.5);
  slot.store(p);  // an unstamped pose does not keep the old stamp
  EXPECT_FALSE(slot.loadStamped()->stamp.has_value());

  slot.clear();
  EXPECT_FALSE(slot.load().has_value());
  EXPECT_FALSE(slot.loadStamped().has_value());
}

// A writer alternates two very different poses while readers spin: every pose read must be one of the two.
TEST(LockFreePose, ConcurrentReadersNeverSeeTornOrPhantomPoses)
{
  const Pose3 a(Rot3::RzRyRx(0.4, 0.5, 0.6), Point3(100.0, -200.0, 3.0));
  const Pose3 b(Rot3::RzRyRx(-1.0, 0.2, 2.5), Point3(-7.0, 8.0, -9.0));
  constexpr int kReaders = 3;
  LockFreePose slot;
  std::atomic<bool> stop{false};
  std::atomic<int64_t> bad{0};
  std::atomic<int64_t> reads{0};
  std::atomic<int> readers_started{0};  // readers that have done at least one read

  std::vector<std::thread> readers;
  for (int r = 0; r < kReaders; ++r) {
    readers.emplace_back([&] {
      bool started = false;
      while (!stop.load(std::memory_order_relaxed)) {
        auto got = slot.load();
        reads.fetch_add(1, std::memory_order_relaxed);
        if (!started) {
          started = true;
          readers_started.fetch_add(1);
        }
        if (!got) continue;  // nothing stored yet
        if (!bitwiseEqual(*got, a) && !bitwiseEqual(*got, b)) bad.fetch_add(1, std::memory_order_relaxed);
      }
    });
  }

  // Store until every reader has read while the writer was storing: on a fast machine 200000 stores can end
  // before a reader thread first runs. Bounded, so a reader that never runs fails the test instead of hanging it.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  for (int64_t i = 0; i < 200000 || (readers_started.load() < kReaders && std::chrono::steady_clock::now() < deadline);
       ++i)
  {
    slot.store((i & 1) ? b : a);
  }
  stop = true;
  for (auto & t : readers) t.join();

  EXPECT_EQ(bad.load(), 0);
  EXPECT_EQ(readers_started.load(), kReaders);
  EXPECT_GT(reads.load(), 0);
}

}  // namespace
