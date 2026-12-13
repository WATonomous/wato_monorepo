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

// GpsFactor: innovation gate, height gate, loose links and re-acquisition.

#include <gtest/gtest.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/gps_factor.hpp"
#include "eidos/utils/utm.hpp"
#include "fixtures/gps_plugins.hpp"

namespace eidos
{

TEST_F(GpsFactorTest, InnovationGateAllowsDriftAlongThePathNotTheChord)
{
  // A loop of radius 50 m (~290 m driven) that ends 20 m from the last fix, where the fix is 5 m
  // from the predicted position: within the drift allowed for 290 m, not for a 20 m chord.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 5.0}});
  imu(*p, 0.0, 0.0);
  fix(*p, 0.0, 0.0, 0.0);
  EXPECT_EQ(tick(*p, 1, 0.0, 0.0).size(), 1u);  // anchor

  const double r = 50.0;
  const double end = 2.0 * M_PI - 0.4;
  const int steps = 60;
  double x = 0.0, y = 0.0;
  for (int k = 1; k <= steps; ++k) {
    const double th = end * k / steps;
    x = r * std::sin(th);
    y = r - r * std::cos(th);
    const double t = static_cast<double>(k);
    if (k == steps) fix(*p, t, x + 5.0, y);
    auto graph = tick(*p, 1 + k, t, x, y);
    if (k < steps) {
      EXPECT_TRUE(graph.empty());
    } else {
      EXPECT_EQ(graph.size(), 1u) << "fix 5 m off after ~290 m driven was rejected";
    }
  }
  EXPECT_NEAR(std::hypot(x, y), 2.0 * r * std::sin(0.2), 0.1);  // chord ~20 m
}

TEST_F(GpsFactorTest, GateReacquiresAfterAConsistentStreak)
{
  // The anchor heading is 10 deg off: every fix is the true track rotated about the anchor. The
  // gate soon rejects them all (innovation grows with the distance); once the rejected fixes cover
  // innovation_reacquire_distance and agree with the odometry up to a rigid motion, they are added.
  auto p = make(
    {{"gps.innovation_gate", 13.8},
     {"gps.innovation_drift_ratio", 0.01},
     {"gps.min_radius", 4.0},
     {"gps.innovation_reacquire_distance", 60.0}});
  const double eps = 10.0 * M_PI / 180.0;
  imu(*p, 0.0, 0.0);
  size_t accepted_before = 0, rejected = 0, reacquired = 0;
  for (int k = 0; k <= 20; ++k) {
    const double d = 5.0 * k;
    const double t = static_cast<double>(k);
    fix(*p, t, d * std::cos(eps), d * std::sin(eps));
    const size_t n = tick(*p, 1 + k, t, d).size();
    if (reacquired == 0 && n <= 1) {
      if (n == 1) {
        ++accepted_before;
      } else {
        ++rejected;
      }
    } else if (reacquired == 0) {
      reacquired = n;
    }
  }
  EXPECT_EQ(accepted_before, 5u);  // anchor, 5, 10, 15, 20 m
  EXPECT_EQ(rejected, 12u);  // 25..80 m; the 13th rejection (85 m) spans 60 m and re-acquires
  EXPECT_EQ(reacquired, 13u);  // all of them (5 m apart >= min_radius)
}

TEST_F(GpsFactorTest, AJumpLastingLongerThanTheDriftAllowanceStaysRejected)
{
  // The drift allowance is held at the first rejected fix: otherwise a 12 m jump would pass after about 310 m, move the
  // graph, and make every true fix after it fail.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  size_t i = 0;
  auto step = [&](double x, double north) {
    const double t = 0.5 * static_cast<double>(i);
    fix(*p, t, x, north);
    return tick(*p, ++i, t, x).size();
  };
  ASSERT_EQ(step(0.0, 0.0), 1u);  // anchor
  size_t accepted = 0;
  for (double x = 5.0; x <= 300.0 + 1e-9; x += 5.0) accepted += step(x, 0.0);
  EXPECT_EQ(accepted, 2u);  // at 150 and 300 m
  for (double x = 305.0; x <= 445.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, 0.0), 0u);  // less than min_radius driven
  size_t during_jump = 0;
  for (double x = 450.0; x <= 710.0 + 1e-9; x += 5.0) during_jump += step(x, 12.0);  // path 150..410 m
  EXPECT_EQ(during_jump, 0u) << "a 12 m jump passed the gate once the path had grown";
  EXPECT_EQ(step(715.0, 0.0), 1u) << "the first true fix after the jump was rejected";
}

TEST_F(GpsFactorTest, AnOutlierBeforeAGpsOutageNeitherBlocksNorEntersAfterIt)
{
  // One outlier right before an outage: the allowance grows by the length of the outage, and the outlier is dropped. (A
  // rigid motion fits any outlier and two neighbouring fixes, so a later re-acquisition would add it.)
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  size_t i = 0;
  auto step = [&](double x, std::optional<double> north) {
    const double t = 0.5 * static_cast<double>(i);
    if (north) fix(*p, t, x, *north);
    return tick(*p, ++i, t, x).size();
  };
  ASSERT_EQ(step(0.0, 0.0), 1u);  // anchor
  for (double x = 5.0; x <= 150.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, std::nullopt), 0u);
  EXPECT_EQ(step(155.0, 40.0), 0u);  // the outlier
  for (double x = 160.0; x <= 650.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, std::nullopt), 0u);  // outage
  EXPECT_EQ(step(655.0, 8.0), 1u) << "the first good fix after the outage was rejected";
  for (double x = 660.0; x <= 700.0 + 1e-9; x += 5.0) {
    EXPECT_EQ(step(x, 8.0), 0u) << "x " << x << ": less than min_radius driven, nothing (no old outlier) may be added";
  }
}

TEST_F(GpsFactorTest, FixesNearTheLastAcceptedOneAreTestedToo)
{
  // A lasting 40 m offset starts at 150 m, then the car turns back and passes the last accepted fix. Its fixes near
  // that one count in the streak too, which re-acquires after 300 m of driving wherever that is.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  size_t i = 0;
  auto step = [&](double x, double north) {
    const double t = 0.5 * static_cast<double>(i);
    fix(*p, t, x, north);
    return tick(*p, ++i, t, x).size();
  };
  ASSERT_EQ(step(0.0, 0.0), 1u);  // anchor
  for (double x = 5.0; x <= 145.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, 0.0), 0u);
  size_t added = 0;
  for (double x = 150.0; x <= 200.0 + 1e-9; x += 5.0) added += step(x, 40.0);
  for (double x = 195.0; x >= -45.0 - 1e-9; x -= 5.0) added += step(x, 40.0);
  EXPECT_EQ(added, 0u);
  EXPECT_EQ(step(-50.0, 40.0), 3u) << "not re-acquired 300 m after the first rejection";  // 150 m apart
}

TEST_F(GpsFactorTest, LapsNearTheLastAcceptedFixStillGetFactors)
{
  // 550 m of laps within 120 m of the anchor, then one 20 m outlier on leaving. If min_radius were the distance from the
  // last accepted fix, the laps would give no factor and the drift allowance would grow until the outlier passed.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  size_t i = 0;
  auto step = [&](double x, double y, double off) {
    const double t = 0.5 * static_cast<double>(i);
    fix(*p, t, x, y + off);
    return tick(*p, ++i, t, x, y).size();
  };
  ASSERT_EQ(step(0.0, 0.0, 0.0), 1u);  // anchor
  const double r = 60.0;
  double x = 0.0, y = 0.0;
  size_t on_laps = 0;
  for (int k = 1; k <= 110; ++k) {
    const double a = 5.0 * k / r;
    x = r * std::sin(a);
    y = r * (1.0 - std::cos(a));
    on_laps += step(x, y, 0.0);
  }
  EXPECT_EQ(on_laps, 3u);
  for (x += 5.0; std::hypot(x, y) < 150.0; x += 5.0) step(x, y, 0.0);
  EXPECT_EQ(step(x, y, 20.0), 0u) << "a 20 m outlier was used on leaving the circle";
}

TEST_F(GpsFactorTest, AnOutageThatEndsNearTheLastAcceptedFixDropsTheOldOutlier)
{
  // The first fix after the outage lies within min_radius of the last accepted one: it is tested there,
  // with the allowance of the outage's driving, and the old outlier is dropped.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  size_t i = 0;
  auto step = [&](double x, std::optional<double> north) {
    const double t = 0.5 * static_cast<double>(i);
    if (north) fix(*p, t, x, *north);
    return tick(*p, ++i, t, x).size();
  };
  ASSERT_EQ(step(0.0, 0.0), 1u);  // anchor
  for (double x = 5.0; x <= 150.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, std::nullopt), 0u);
  EXPECT_EQ(step(155.0, 40.0), 0u);  // the outlier
  for (double x = 160.0; x <= 350.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, std::nullopt), 0u);  // outage, out ...
  for (double x = 345.0; x >= 105.0 - 1e-9; x -= 5.0) EXPECT_EQ(step(x, std::nullopt), 0u);  // ... and back
  EXPECT_EQ(step(100.0, 8.0), 1u) << "8 m off after 600 m was rejected, or the old outlier was added";
  for (double x = 95.0; x >= -45.0 - 1e-9; x -= 5.0) EXPECT_EQ(step(x, 8.0), 0u);  // less than min_radius driven
}

TEST_F(GpsFactorTest, IsolatedOutliersWithGoodFixesInBetweenAreNotReacquired)
{
  // A 20 m outlier at the same place on every lap, good fixes between them. Three such outliers alone always fit a
  // rigid motion; a good fix in between is used and ends the streak.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  size_t i = 0;
  auto step = [&](double x, double north) {
    const double t = 0.5 * static_cast<double>(i);
    fix(*p, t, x, north);
    return tick(*p, ++i, t, x).size();
  };
  ASSERT_EQ(step(0.0, 0.0), 1u);  // anchor
  size_t outliers = 0, good = 0;
  for (int lap = 0; lap < 4; ++lap) {
    for (double x = 5.0; x <= 145.0 + 1e-9; x += 5.0) good += step(x, 0.0);
    outliers += step(155.0, 20.0);  // at least 150 m after the last factor on every lap: tested
    for (double x = 145.0; x >= 0.0 - 1e-9; x -= 5.0) good += step(x, 0.0);
  }
  EXPECT_EQ(outliers, 0u) << "isolated outliers were used";
  EXPECT_EQ(good, 7u);
}

TEST_F(GpsFactorTest, AWrongAnchorHeadingIsReacquiredOnALoopAroundTheAnchor)
{
  // The anchor heading is 5 deg off and the car drives laps of 630 m. Near the anchor the fixes agree with the estimate
  // again, but the streak re-acquires before the car is back there.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  const double eps = 5.0 * M_PI / 180.0, r = 100.0;
  size_t added = 0;
  for (size_t i = 0; i <= 250 && added < 2; ++i) {
    const double a = 5.0 * static_cast<double>(i) / r;
    const double t = 0.5 * static_cast<double>(i);
    const double x = r * std::sin(a), y = r * (1.0 - std::cos(a));
    fix(*p, t, x * std::cos(eps) - y * std::sin(eps), x * std::sin(eps) + y * std::cos(eps));
    const size_t n = tick(*p, i + 1, t, x, y).size();
    if (i > 0) added += n;
  }
  EXPECT_GE(added, 1u) << "not re-acquired in two laps";
}

TEST_F(GpsFactorTest, ASecondOutageStillWidensTheHeldAllowance)
{
  // The first outage ends with another rejected fix, so the allowance stays held (150 + 100 m). A second outage of 600 m
  // has to add its length too.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  size_t i = 0;
  auto step = [&](double x, std::optional<double> north) {
    const double t = 0.5 * static_cast<double>(i);
    if (north) fix(*p, t, x, *north);
    return tick(*p, ++i, t, x).size();
  };
  ASSERT_EQ(step(0.0, 0.0), 1u);  // anchor
  for (double x = 5.0; x <= 145.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, 0.0), 0u);
  EXPECT_EQ(step(150.0, 40.0), 0u);  // the outlier
  for (double x = 145.0; x >= 55.0 - 1e-9; x -= 5.0) EXPECT_EQ(step(x, std::nullopt), 0u);
  EXPECT_EQ(step(50.0, 40.0), 0u);  // a second one
  for (double x = 55.0; x <= 645.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, std::nullopt), 0u);
  EXPECT_EQ(step(650.0, 15.0), 1u) << "15 m off after 850 m was rejected";
}

// LISO restarted at a predicted pose, linked by a loose factor (sigma 4 m = variance 16). The offsets are the fix minus
// the state's position: a wrong guess gives the same offset to every fix after it.
class GpsLooseLinkTest : public GpsFactorTest
{
protected:
  static constexpr double kLink = 16.0;

  /// A chi2 gate of 13.8, an anchor at 0 and good fixes every 5 m up to @p x_end (below 150: no factor but the anchor's).
  void start(double x_end)
  {
    p_.reset();
    i_ = 0;
    x_ = 0.0;
    p_ = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
    imu(*p_, 0.0, 0.0);
    ASSERT_EQ(stateAt(0.0, 0.0).size(), 1u);
    while (x_ < x_end) ASSERT_EQ(step(0.0), 0u);
  }

  /// The next state at @p x, with a fix @p offset m north of it or none; returns the factors.
  gtsam::NonlinearFactorGraph stateAt(double x, std::optional<double> offset, double loose_variance = 0.0)
  {
    const double t = 0.5 * static_cast<double>(i_);
    x_ = x;
    if (offset) fix(*p_, t, x, *offset);
    return tick(*p_, ++i_, t, x, 0.0, loose_variance);
  }

  /// The next state 5 m on; returns the number of factors.
  size_t step(std::optional<double> offset, double loose_variance = 0.0)
  {
    return stateAt(x_ + 5.0, offset, loose_variance).size();
  }

  std::unique_ptr<GpsFactor> p_;
  size_t i_ = 0;
  double x_ = 0.0;
};

TEST_F(GpsLooseLinkTest, AWrongGuessIsCorrectedAfterAFewFixes)
{
  start(50.0);
  EXPECT_EQ(step(8.3, kLink), 0u);
  for (int k = 0; k < 3; ++k) EXPECT_EQ(step(8.3), 0u) << "fix " << k + 2 << " after the link";
  const auto used = stateAt(75.0, 8.3);
  ASSERT_EQ(used.size(), 1u) << "the fifth agreeing fix was not used";
  const auto factor = boost::dynamic_pointer_cast<gtsam::GPSFactor>(used[0]);
  ASSERT_TRUE(factor);
  EXPECT_EQ(factor->keys()[0], X(i_));
  EXPECT_NEAR(factor->measurementIn().x(), 75.0, 0.05);
  EXPECT_NEAR(factor->measurementIn().y(), 8.3, 0.05);

  // min_radius now counts from that fix: 150 m after the anchor nothing is used, 150 m after the fix one is
  while (x_ < 220.0) EXPECT_EQ(step(0.0), 0u) << "x " << x_;
  size_t next = 0;
  while (x_ < 230.0) next += step(0.0);
  EXPECT_EQ(next, 1u);
}

TEST_F(GpsLooseLinkTest, WithoutALooseLinkTheSameOffsetIsNotUsed)
{
  start(50.0);
  for (int k = 0; k < 40; ++k) EXPECT_EQ(step(8.3), 0u) << "fix " << k;  // past min_radius: rejected
}

TEST_F(GpsLooseLinkTest, AWrongGuessAlreadyRejectedIsStillCorrected)
{
  // The link comes just before min_radius ends: the first fixes are tested by the ordinary gate and start a streak.
  start(145.0);
  EXPECT_EQ(step(8.3, kLink), 0u);
  for (int k = 0; k < 3; ++k) EXPECT_EQ(step(8.3), 0u);
  EXPECT_EQ(step(8.3), 1u);
}

TEST_F(GpsLooseLinkTest, IsolatedOutliersAfterALooseLinkAreNotUsed)
{
  for (const double outlier : {6.0, 14.0, 30.0}) {
    start(50.0);
    EXPECT_EQ(step(outlier, kLink), 0u) << outlier;
    for (int k = 0; k < 3; ++k) EXPECT_EQ(step(0.0), 0u) << outlier;
    EXPECT_EQ(step(outlier), 0u) << outlier << " m outlier used as the fifth fix";
    for (int k = 0; k < 4; ++k) EXPECT_EQ(step(0.0), 0u) << outlier;
    EXPECT_EQ(step(0.0), 1u) << outlier << ": five good fixes in a row";
  }
}

TEST_F(GpsLooseLinkTest, SeveralLinksAddUpToACap)
{
  // 18 m is outside the gate of one link and inside that of two. The fixes between the links fail the
  // ordinary gate from min_radius on (x_end 145) but pass the widened one: GPS was not off before the second.
  for (const double x_end : {50.0, 145.0}) {
    start(x_end);
    EXPECT_EQ(step(8.3, kLink), 0u);
    for (int k = 0; k < 2; ++k) EXPECT_EQ(step(8.3), 0u);
    EXPECT_EQ(step(18.0, kLink), 0u);
    for (int k = 0; k < 3; ++k) EXPECT_EQ(step(18.0), 0u);
    EXPECT_EQ(step(18.0), 1u) << x_end;
  }
  // A link of 10 m sigma alone would let 30 m in; capped, it does not within these 205 m of driving
  EXPECT_EQ(step(30.0, 100.0), 0u);
  for (int k = 0; k < 40; ++k) EXPECT_EQ(step(30.0), 0u) << "fix " << k;
}

TEST_F(GpsLooseLinkTest, AJumpRejectedBeforeTheLinkIsNotLetInByIt)
{
  start(145.0);
  for (int k = 0; k < 5; ++k) ASSERT_EQ(step(12.0), 0u);  // a GPS jump, rejected before the link
  EXPECT_EQ(step(12.0, kLink), 0u);
  for (int k = 0; k < 20; ++k) EXPECT_EQ(step(12.0), 0u) << "fix " << k;
  EXPECT_EQ(step(0.0), 1u) << "the first true fix after the jump";
}

TEST_F(GpsLooseLinkTest, ASecondLinkDoesNotLetInAJumpTheFirstLinksGateRejected)
{
  start(145.0);
  EXPECT_EQ(step(18.0, kLink), 0u);
  for (int k = 0; k < 5; ++k) EXPECT_EQ(step(18.0), 0u);
  EXPECT_EQ(step(18.0, kLink), 0u);
  for (int k = 0; k < 20; ++k) EXPECT_EQ(step(18.0), 0u) << "fix " << k;
  EXPECT_EQ(step(0.0), 1u) << "the first true fix after the jump";
}

TEST_F(GpsLooseLinkTest, FixesFromBeforeAnOutageDoNotConfirmOneAfterIt)
{
  // Before min_radius is driven (no rejection streak) and after it (a streak, which the outage ends)
  for (const double x_end : {50.0, 145.0}) {
    start(x_end);
    EXPECT_EQ(step(12.0, kLink), 0u);
    for (int k = 0; k < 3; ++k) EXPECT_EQ(step(12.0), 0u);
    for (int k = 0; k < 15; ++k) EXPECT_EQ(step(std::nullopt), 0u);
    EXPECT_EQ(step(12.0), 0u) << "one fix after an 80 m outage was used, start " << x_end;
  }
}

TEST_F(GpsLooseLinkTest, AnEarlierOutlierDoesNotSuppressALink)
{
  // An outlier is no sign that GPS is off now. Back to 60 m, without GPS (an outage ends the streak) or with
  // good fixes: the first good one is used and ends it.
  for (const bool outage : {true, false}) {
    start(145.0);
    EXPECT_EQ(step(40.0), 0u);  // 150 m
    size_t good = 0;
    for (double x = 145.0; x >= 65.0 - 1e-9; x -= 5.0) {
      good += stateAt(x, outage ? std::nullopt : std::optional<double>(0.0)).size();
    }
    good += stateAt(60.0, 0.0).size();
    EXPECT_EQ(good, 1u);
    EXPECT_EQ(step(14.0, kLink), 0u);
    for (int k = 0; k < 3; ++k) EXPECT_EQ(step(14.0), 0u);
    EXPECT_EQ(step(14.0), 1u) << (outage ? "outage" : "good fixes");
  }
}

TEST_F(GpsLooseLinkTest, AnOutlierBeforeAnOutageThatEndsWithTheLinkDoesNotSuppressIt)
{
  start(145.0);
  EXPECT_EQ(step(40.0), 0u);
  for (int k = 0; k < 17; ++k) EXPECT_EQ(step(std::nullopt), 0u);
  EXPECT_EQ(step(14.0, kLink), 0u);  // 90 m after the outlier
  for (int k = 0; k < 3; ++k) EXPECT_EQ(step(14.0), 0u);
  EXPECT_EQ(step(14.0), 1u);
}

TEST_F(GpsFactorTest, AJumpSpanningAGpsOutageStaysRejected)
{
  // An outage adds its own length to the held allowance, not the length of the streak before it, so the same 12 m jump
  // is still rejected after the gap.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  size_t i = 0;
  auto step = [&](double x, std::optional<double> north) {
    const double t = 0.5 * static_cast<double>(i);
    if (north) fix(*p, t, x, *north);
    return tick(*p, ++i, t, x).size();
  };
  ASSERT_EQ(step(0.0, 0.0), 1u);  // anchor
  for (double x = 5.0; x <= 145.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, 0.0), 0u);
  size_t accepted = 0;
  for (double x = 150.0; x <= 255.0 + 1e-9; x += 5.0) accepted += step(x, 12.0);
  for (double x = 260.0; x <= 350.0 + 1e-9; x += 5.0) accepted += step(x, std::nullopt);  // 100 m without GPS
  for (double x = 355.0; x <= 400.0 + 1e-9; x += 5.0) accepted += step(x, 12.0);  // allowance 250 m, path 355+
  EXPECT_EQ(accepted, 0u) << "the jump passed the gate after the outage";
  EXPECT_EQ(step(405.0, 0.0), 1u) << "the first true fix after the jump was rejected";
}

TEST_F(GpsFactorTest, TheHeldAllowanceFollowsTheSlidingRejectionWindow)
{
  // Rejected fixes that never agree slide the window. The allowance follows the window's first fix; held at the first
  // rejection for good, it would lock out fixes within the drift of the driving since.
  auto p = make({{"gps.innovation_gate", 13.8}, {"gps.innovation_drift_ratio", 0.01}, {"gps.min_radius", 150.0}});
  imu(*p, 0.0, 0.0);
  size_t i = 0;
  auto step = [&](double x, double north) {
    const double t = 0.5 * static_cast<double>(i);
    fix(*p, t, x, north);
    return tick(*p, ++i, t, x).size();
  };
  ASSERT_EQ(step(0.0, 0.0), 1u);  // anchor
  for (double x = 5.0; x <= 145.0 + 1e-9; x += 5.0) EXPECT_EQ(step(x, 0.0), 0u);
  size_t accepted = 0;
  double side = 40.0;
  for (double x = 150.0; x <= 655.0 + 1e-9; x += 5.0, side = -side) accepted += step(x, side);
  EXPECT_EQ(accepted, 0u);
  EXPECT_EQ(step(660.0, 10.0), 1u) << "10 m off after 660 m is within the allowance of the last ~350 m";
}

TEST_F(GpsFactorTest, TheFirstFixOnAPriorMapIsGated)
{
  // Also without an accepted fix before it. On a map anchored without elevation (height offset 0) heights are not used:
  // they would put the altitude of the place into the graph.
  const UtmCoordinate ref = latLonToUtm(kLat0, kLon0, 0.0);
  for (const double map_altitude : {0.0, 300.0}) {
    const std::string path = ::testing::TempDir() + "/gps_first_fix.map";
    {
      MapManager source;
      source.registerGlobalFormat("gps_factor/utm_to_map", "raw_double5");
      source.storeGlobal(
        "gps_factor/utm_to_map", std::array<double, 5>{ref.easting, ref.northing, map_altitude, 171.0, 0.0});
      PoseType pose{};
      source.addKeyframe(X(0), pose, "liso_factor");
      ASSERT_TRUE(source.saveMap(path));
    }
    ASSERT_TRUE(map_manager_.loadMap(path));
    auto p = make({{"gps.use_elevation", true}, {"gps.innovation_gate", 13.8}, {"gps.min_radius", 150.0}});
    enu_ = false;  // the map is in the UTM grid
    ASSERT_TRUE(anchored(*p));
    fix(*p, 1.0, 5.0, 30.0, "", 302.0);
    EXPECT_TRUE(tick(*p, 1, 1.0, 5.0).empty()) << "a first fix 30 m off was used";
    fix(*p, 2.0, 10.0, 0.0, "", 302.0);
    const auto graph = tick(*p, 2, 2.0, 10.0);
    ASSERT_EQ(graph.size(), 1u);
    gtsam::Values at_0, at_2;
    at_0.insert(X(2), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(10.0, 0.0, 0.0)));
    at_2.insert(X(2), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(10.0, 0.0, 2.0)));
    if (map_altitude == 0.0) {
      EXPECT_LT(graph.error(at_0), 1e-3) << "a height was used on a map without elevation";
    } else {
      EXPECT_LT(graph.error(at_2), 1e-3);
      EXPECT_GT(graph.error(at_0), 1.0);
    }
    p->deactivate();
    std::remove(path.c_str());
  }
}

TEST_F(GpsFactorTest, HeightGateKeepsTheXyOfAFixWhoseHeightJumps)
{
  // A fix with good x/y and a 15 m height error keeps its x/y and loses its height; 1 m is kept.
  auto p = make({{"gps.use_elevation", true}, {"gps.innovation_gate", 13.8}, {"gps.min_radius", 5.0}});
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0, "", 100.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);  // anchor at height 100 -> map z 0

  auto zError = [](const gtsam::NonlinearFactorGraph & g, size_t i, double x, double z) {
    gtsam::Values v;
    v.insert(X(i), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0.0, z)));
    return g.error(v);
  };
  fix(*p, 11.0, 10.0, 0.0, "", 101.0);
  auto g1 = tick(*p, 2, 11.0, 10.0);
  ASSERT_EQ(g1.size(), 1u);
  EXPECT_LT(zError(g1, 2, 10.0, 1.0), 1e-3);  // the 1 m height is used
  EXPECT_GT(zError(g1, 2, 10.0, 0.0), 0.2);

  fix(*p, 12.0, 20.0, 0.0, "", 115.0);
  auto g2 = tick(*p, 3, 12.0, 20.0);
  ASSERT_EQ(g2.size(), 1u);  // x/y still used
  EXPECT_LT(zError(g2, 3, 20.0, 0.0), 1e-3);  // its height is not
  EXPECT_LT(zError(g2, 3, 20.0, 15.0), 1e-3);
  EXPECT_GT(zError(g2, 3, 23.0, 0.0), 1.0);
}

TEST_F(GpsFactorTest, ALastingHeightOffsetIsReacquired)
{
  // Heights dropped over innovation_reacquire_distance that agree on one offset are used again; a larger jump stays out;
  // a height that passes the gate ends it.
  auto p = make(
    {{"gps.use_elevation", true},
     {"gps.innovation_gate", 13.8},
     {"gps.min_radius", 5.0},
     {"gps.innovation_reacquire_distance", 60.0}});
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0, "", 100.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);  // anchor at height 100 -> map z 0

  // The factor of state i holds the height z (not the state's own z 0).
  auto usesHeight = [](const gtsam::NonlinearFactorGraph & g, size_t i, double x, double z) {
    gtsam::Values at_z, at_0;
    at_z.insert(X(i), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0.0, z)));
    at_0.insert(X(i), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0.0, 0.0)));
    return g.error(at_z) < 1e-3 && g.error(at_0) > 1.0;
  };
  size_t i = 1;
  auto step = [&](double altitude) {
    const double x = 10.0 * static_cast<double>(i);
    const double t = 10.0 + static_cast<double>(i);
    fix(*p, t, x, 0.0, "", altitude);
    auto g = tick(*p, ++i, t, x);
    EXPECT_EQ(g.size(), 1u);  // x/y always used
    return usesHeight(g, i, x, altitude - 100.0);
  };
  for (int k = 0; k < 6; ++k) EXPECT_FALSE(step(115.0)) << k;  // 10..60 m: dropped, span < 60 m
  EXPECT_TRUE(step(115.4));  // 70 m: the streak spans 60 m and agrees on +15 m: re-acquired
  EXPECT_TRUE(step(114.8));  // within the re-acquired offset
  EXPECT_FALSE(step(140.0));  // a 40 m jump stays out
  EXPECT_TRUE(step(103.0));  // passes the gate: back to normal
  EXPECT_FALSE(step(115.0));  // a new offset starts a new streak

  // Heights that do not agree with each other are not re-acquired.
  for (int k = 0; k < 10; ++k) EXPECT_FALSE(step(k % 2 == 0 ? 115.0 : 135.0)) << k;
}

TEST_F(GpsFactorTest, IsolatedHeightSpikesAreNotReacquired)
{
  // Three spikes 150 m apart agree on +16 m over 300 m. Good heights between them, or no GPS at all, say that they are
  // isolated.
  for (const bool good_between : {true, false}) {
    auto p = make(
      {{"gps.use_elevation", true},
       {"gps.innovation_gate", 13.8},
       {"gps.gps_cov", std::vector<double>{2.0, 2.0, 4.0}},
       {"gps.min_radius", 150.0}});
    imu(*p, 0.0, 0.0);
    fix(*p, 0.0, 0.0, 0.0, "", 100.0);
    ASSERT_EQ(tick(*p, 1, 0.0, 0.0).size(), 1u);
    for (int k = 1; k <= 90; ++k) {
      const double x = 5.0 * k;
      const double t = 0.5 * k;
      const bool spike = k % 30 == 0;
      if (spike || good_between) fix(*p, t, x, 0.0, "", 100.0 + (spike ? (k == 90 ? 24.0 : 12.0) : 0.0));
      const auto g = tick(*p, 1 + k, t, x);
      ASSERT_EQ(g.size(), spike ? 1u : 0u) << k;
      if (!spike) continue;
      gtsam::Values v;
      v.insert(X(1 + k), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0.0, 0.0)));
      EXPECT_LT(g.error(v), 1e-3) << "the height of spike " << k / 30 << " was used, good fixes " << good_between;
    }
    p->deactivate();
  }
}

}  // namespace eidos
