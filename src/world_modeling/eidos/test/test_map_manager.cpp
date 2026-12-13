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
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <sqlite3.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "eidos/map/map_manager.hpp"
#include "eidos/map/small_gicp_binary.hpp"

using eidos::MapManager;
namespace fs = std::filesystem;

namespace
{

/// Fresh empty directory per test, removed afterwards.
class TempDir
{
public:
  TempDir()
  {
    const auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
    path_ = fs::temp_directory_path() /
            ("eidos_mm_" + std::to_string(::getpid()) + "_" + info->test_suite_name() + "_" + info->name());
    fs::remove_all(path_);
    fs::create_directories(path_);
  }

  ~TempDir()
  {
    std::error_code ec;
    fs::remove_all(path_, ec);
  }

  std::string file(const std::string & name) const
  {
    return (path_ / name).string();
  }

private:
  fs::path path_;
};

using Cloud = pcl::PointCloud<eidos::PointType>;

/// Add n keyframes x0..x(n-1) with a 1000-point cloud each under "test/cloud".
void fillStore(MapManager & mm, size_t n, size_t first_index = 0)
{
  mm.registerKeyframeFormat("test/cloud", "pcl_pcd_binary");
  for (size_t i = first_index; i < first_index + n; i++) {
    eidos::PoseType pose{};
    pose.x = static_cast<float>(i);
    pose.time = static_cast<double>(i);
    mm.addKeyframe(gtsam::Symbol('x', i), pose, "test_plugin");
    auto cloud = pcl::make_shared<Cloud>();
    for (int j = 0; j < 1000; j++) {
      eidos::PointType p;
      p.x = static_cast<float>(j);
      p.y = static_cast<float>(i);
      p.z = 0.0f;
      p.intensity = 1.0f;
      cloud->push_back(p);
    }
    mm.store(gtsam::Symbol('x', i), "test/cloud", Cloud::Ptr(cloud));
  }
}

/// Run one SQL statement on a map file.
void execOn(const std::string & path, const std::string & sql)
{
  sqlite3 * db = nullptr;
  ASSERT_EQ(sqlite3_open(path.c_str(), &db), SQLITE_OK);
  char * err = nullptr;
  int rc = sqlite3_exec(db, sql.c_str(), nullptr, nullptr, &err);
  std::string msg = err ? err : "";
  sqlite3_free(err);
  sqlite3_close(db);
  ASSERT_EQ(rc, SQLITE_OK) << msg;
}

gtsam::Key X(size_t i)
{
  return gtsam::Symbol('x', i);
}

gtsam::NonlinearFactor::shared_ptr between(gtsam::Key a, gtsam::Key b)
{
  return gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
    a, b, gtsam::Pose3(), gtsam::noiseModel::Isotropic::Sigma(6, 0.1));
}

/// Poll cond every 5 ms for up to seconds.
bool waitFor(const std::function<bool()> & cond, double seconds)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (!cond()) {
    if (std::chrono::steady_clock::now() > deadline) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return true;
}

/// Number of MapManager spill files in dir (0 if dir does not exist).
size_t countSpillFiles(const std::string & dir)
{
  std::error_code ec;
  size_t n = 0;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    if (it->path().filename().string().rfind("eidos_spill_", 0) == 0) n++;
  }
  return n;
}

/// The cloud fillStore() stored for x<i>, read back intact.
::testing::AssertionResult hasCloudOf(const MapManager & mm, size_t i)
{
  auto cloud = mm.retrieve<Cloud::Ptr>(X(i), "test/cloud");
  if (!cloud || !*cloud) return ::testing::AssertionFailure() << "no cloud for x" << i;
  if ((*cloud)->size() != 1000) return ::testing::AssertionFailure() << "x" << i << ": " << (*cloud)->size() << " pts";
  if ((*cloud)->points[5].y != static_cast<float>(i) || (*cloud)->points[999].x != 999.0f) {
    return ::testing::AssertionFailure() << "x" << i << ": wrong points";
  }
  return ::testing::AssertionSuccess();
}

/// Estimated memory of one cloud that fillStore() stores (vector growth to 1024).
constexpr size_t kStoredCloudBytes = sizeof(Cloud) + 1024 * sizeof(eidos::PointType);

}  // namespace

TEST(MapManager, GetEdgesListsEachPairOnce)
{
  MapManager mm;
  gtsam::NonlinearFactorGraph g;
  std::vector<std::string> owners;
  // Odometry chain x0-x1-x2, the same pair repeated by a second plugin, and a loop x2-x0.
  g.add(between(X(0), X(1)));
  owners.push_back("liso_factor");
  g.add(between(X(1), X(2)));
  owners.push_back("liso_factor");
  g.add(between(X(1), X(0)));
  owners.push_back("motion_model_factor");
  g.add(between(X(2), X(0)));
  owners.push_back("loop_closure");
  mm.addEdges(g, owners);
  mm.addEdges(g, owners);  // repeated delivery

  auto edges = mm.getEdges();
  ASSERT_EQ(edges.size(), 3u);
  for (const auto & e : edges) EXPECT_LT(e.a, e.b);
  EXPECT_EQ(edges[0].a, X(0));
  EXPECT_EQ(edges[0].b, X(1));
  EXPECT_EQ(edges[1].a, X(0));
  EXPECT_EQ(edges[1].b, X(2));
  EXPECT_EQ(edges[1].owner, "loop_closure");
  EXPECT_EQ(edges[0].owner, "liso_factor");  // creator, not the last writer
}

TEST(MapManager, KeyOwnersAndKeysWithData)
{
  MapManager mm;
  eidos::PoseType pose{};
  mm.addKeyframe(X(0), pose, "liso_factor");
  mm.addKeyframe(X(1), pose, "liso_factor");
  mm.store(X(1), "gps_factor/position", 1.0);

  auto owners = mm.getKeyOwners();
  ASSERT_EQ(owners.size(), 2u);
  EXPECT_EQ(owners[X(0)], "liso_factor");

  auto gps = mm.getKeysWithData("gps_factor/position");
  ASSERT_EQ(gps.size(), 1u);
  EXPECT_EQ(gps[0], X(1));
}

TEST(MapManager, LoadMapWithUnusablePathReturnsFalseWithoutThrowing)
{
  MapManager mm;
  // A 300-character file name makes stat() fail with ENAMETOOLONG, for which the throwing overload of
  // std::filesystem::exists() would throw.
  const std::string long_name = "/tmp/" + std::string(300, 'a') + ".map";
  bool ok = true;
  EXPECT_NO_THROW(ok = mm.loadMap(long_name));
  EXPECT_FALSE(ok);
  EXPECT_FALSE(mm.loadMap("/nonexistent_dir_for_eidos_test/x.map"));
  EXPECT_FALSE(mm.hasPriorMap());
}

TEST(MapManager, SaveLoadRoundTrip)
{
  TempDir dir;
  const std::string path = dir.file("map.map");
  {
    MapManager mm;
    fillStore(mm, 20);
    ASSERT_TRUE(mm.saveMap(path));
  }
  MapManager loaded;
  loaded.registerKeyframeFormat("test/cloud", "pcl_pcd_binary");
  ASSERT_TRUE(loaded.loadMap(path));
  EXPECT_TRUE(loaded.hasPriorMap());
  EXPECT_EQ(loaded.numKeyframes(), 20);
  EXPECT_EQ(loaded.getCloudIndex(gtsam::Symbol('x', 7)), 7);
  EXPECT_TRUE(loaded.isPriorMapKey(gtsam::Symbol('x', 7)));
  auto cloud = loaded.retrieve<Cloud::Ptr>(gtsam::Symbol('x', 7), "test/cloud");
  ASSERT_TRUE(cloud.has_value());
  EXPECT_EQ((*cloud)->size(), 1000u);
  EXPECT_FLOAT_EQ(loaded.getKeyPoses6D()->points[7].x, 7.0f);
}

TEST(MapManager, BadMapFilesFailAndKeepTheCurrentMap)
{
  TempDir dir;
  const std::string good = dir.file("good.map");
  {
    MapManager mm;
    fillStore(mm, 20);
    ASSERT_TRUE(mm.saveMap(good));
  }

  std::vector<std::string> bad;
  {
    const std::string p = dir.file("text.map");
    std::ofstream(p) << "map:\n  load_path: /opt/watonomous/maps/wrestrc.map\n";
    bad.push_back(p);
  }
  {
    const std::string p = dir.file("empty.map");
    std::ofstream(p).flush();
    bad.push_back(p);
  }
  {
    const std::string p = dir.file("truncated.map");
    fs::copy_file(good, p);
    fs::resize_file(p, fs::file_size(good) / 2);
    bad.push_back(p);
  }
  {
    const std::string p = dir.file("no_formats.map");
    fs::copy_file(good, p);
    execOn(p, "DROP TABLE data_formats;");
    bad.push_back(p);
  }
  {
    const std::string p = dir.file("old_version.map");
    fs::copy_file(good, p);
    execOn(p, "UPDATE metadata SET value='3' WHERE key='version';");
    bad.push_back(p);
  }
  {
    const std::string p = dir.file("wrong_count.map");
    fs::copy_file(good, p);
    execOn(p, "UPDATE metadata SET value='99' WHERE key='num_states';");
    bad.push_back(p);
  }

  for (const auto & p : bad) {
    MapManager mm;
    fillStore(mm, 3, 100);  // a live session: x100..x102
    EXPECT_FALSE(mm.loadMap(p)) << p;
    EXPECT_EQ(mm.numKeyframes(), 3) << p;
    EXPECT_FALSE(mm.hasPriorMap()) << p;
    EXPECT_TRUE(mm.retrieve<Cloud::Ptr>(gtsam::Symbol('x', 101), "test/cloud").has_value()) << p;
  }
}

TEST(MapManager, ResaveKeepsDataOfPluginsNotInTheSession)
{
  TempDir dir;
  const std::string first = dir.file("first.map");
  const std::string second = dir.file("second.map");
  {
    MapManager mm;
    fillStore(mm, 5);
    mm.registerKeyframeFormat("gps_factor/position", "raw_double3");
    mm.registerGlobalFormat("gps_factor/utm_to_map", "raw_double3");
    mm.store(gtsam::Symbol('x', 2), "gps_factor/position", gtsam::Point3(1, 2, 3));
    mm.storeGlobal("gps_factor/utm_to_map", gtsam::Point3(4, 5, 6));
    ASSERT_TRUE(mm.saveMap(first));
  }
  {
    MapManager mm;  // a session without the GPS plugin
    mm.registerKeyframeFormat("test/cloud", "pcl_pcd_binary");
    ASSERT_TRUE(mm.loadMap(first));
    ASSERT_TRUE(mm.saveMap(second));
  }
  MapManager mm;
  ASSERT_TRUE(mm.loadMap(second));
  auto anchor = mm.retrieveGlobal<gtsam::Point3>("gps_factor/utm_to_map");
  ASSERT_TRUE(anchor.has_value());
  EXPECT_DOUBLE_EQ(anchor->z(), 6.0);
  EXPECT_TRUE(mm.hasKeyframeData(gtsam::Symbol('x', 2), "gps_factor/position"));
  EXPECT_TRUE(mm.hasKeyframeData(gtsam::Symbol('x', 2), "test/cloud"));
}

TEST(MapManager, SaveRefusesEmptyStoreAndEmptyPath)
{
  TempDir dir;
  const std::string path = dir.file("map.map");
  {
    MapManager mm;
    fillStore(mm, 4);
    ASSERT_TRUE(mm.saveMap(path));
  }
  const auto size_before = fs::file_size(path);

  MapManager empty;  // e.g. a save requested before the first keyframe
  EXPECT_FALSE(empty.saveMap(path));
  EXPECT_EQ(fs::file_size(path), size_before);
  EXPECT_FALSE(fs::exists(path + ".bak"));
  EXPECT_FALSE(empty.saveMap(""));
  EXPECT_TRUE(empty.saveMap(dir.file("empty.map"), true));

  MapManager check;
  ASSERT_TRUE(check.loadMap(path));
  EXPECT_EQ(check.numKeyframes(), 4);

  // A well-formed map without keyframes is refused and the live store is kept.
  MapManager live;
  fillStore(live, 3, 100);
  EXPECT_FALSE(live.loadMap(dir.file("empty.map")));
  EXPECT_EQ(live.numKeyframes(), 3);
  EXPECT_FALSE(live.hasPriorMap());
  EXPECT_TRUE(live.hasKeyframeData(gtsam::Symbol('x', 101), "test/cloud"));
}

TEST(MapManager, SaveKeepsThePreviousMapAsBackup)
{
  TempDir dir;
  const std::string path = dir.file("map.map");
  {
    MapManager mm;
    fillStore(mm, 4);
    ASSERT_TRUE(mm.saveMap(path));
  }
  EXPECT_FALSE(fs::exists(path + ".bak"));
  {
    MapManager mm;
    fillStore(mm, 2);
    ASSERT_TRUE(mm.saveMap(path));
  }
  EXPECT_FALSE(fs::exists(path + ".tmp"));

  MapManager current;
  ASSERT_TRUE(current.loadMap(path));
  EXPECT_EQ(current.numKeyframes(), 2);
  MapManager backup;
  ASSERT_TRUE(backup.loadMap(path + ".bak"));
  EXPECT_EQ(backup.numKeyframes(), 4);
}

TEST(MapManager, ReusedKeyReplacesTheKeyframeAndTheMapStaysSaveable)
{
  TempDir dir;
  MapManager mm;
  fillStore(mm, 3);
  eidos::PoseType pose{};
  pose.x = 42.0f;
  EXPECT_GE(mm.getCloudIndex(gtsam::Symbol('x', 0)), 0);
  EXPECT_EQ(mm.getCloudIndex(gtsam::Symbol('x', 3)), -1);
  EXPECT_FALSE(mm.addKeyframe(gtsam::Symbol('x', 0), pose, "other_plugin"));  // replaced, not appended
  EXPECT_FALSE(mm.addKeyframe(gtsam::Symbol('x', 7), pose, ""));  // no owner: nothing stored
  EXPECT_EQ(mm.getCloudIndex(gtsam::Symbol('x', 7)), -1);
  EXPECT_EQ(mm.numKeyframes(), 3);
  EXPECT_EQ(mm.getKeyList().size(), 3u);
  EXPECT_FLOAT_EQ(mm.getKeyPoses6D()->points[0].x, 42.0f);
  EXPECT_FLOAT_EQ(mm.getKeyPoses3D()->points[0].x, 42.0f);
  EXPECT_EQ(mm.getOwnerPlugin(gtsam::Symbol('x', 0)), "other_plugin");

  const std::string path = dir.file("map.map");
  ASSERT_TRUE(mm.saveMap(path));
  MapManager loaded;
  ASSERT_TRUE(loaded.loadMap(path));
  EXPECT_EQ(loaded.numKeyframes(), 3);

  // A reused prior-map key stops being a prior-map key.
  EXPECT_TRUE(loaded.isPriorMapKey(gtsam::Symbol('x', 1)));
  loaded.addKeyframe(gtsam::Symbol('x', 1), pose, "liso_factor");
  EXPECT_FALSE(loaded.isPriorMapKey(gtsam::Symbol('x', 1)));
  EXPECT_EQ(loaded.numKeyframes(), 3);
}

TEST(MapManager, ResetEmptiesTheStoreAndKeepsTheFormats)
{
  MapManager mm;
  fillStore(mm, 5, 10);  // x10..x14

  mm.reset();
  EXPECT_EQ(mm.numKeyframes(), 0);
  EXPECT_TRUE(mm.getKeyList().empty());
  EXPECT_FALSE(mm.hasKeyframeData(gtsam::Symbol('x', 10), "test/cloud"));
  EXPECT_FALSE(mm.hasPriorMap());
  // Registered formats survive a reset.
  eidos::PoseType pose{};
  mm.addKeyframe(gtsam::Symbol('x', 0), pose, "test_plugin");
  auto cloud = pcl::make_shared<Cloud>();
  cloud->push_back(eidos::PointType());
  mm.store(gtsam::Symbol('x', 0), "test/cloud", Cloud::Ptr(cloud));
  TempDir dir;
  ASSERT_TRUE(mm.saveMap(dir.file("map.map")));
  MapManager loaded;
  ASSERT_TRUE(loaded.loadMap(dir.file("map.map")));
  EXPECT_TRUE(loaded.hasKeyframeData(gtsam::Symbol('x', 0), "test/cloud"));
}

TEST(MapManager, SmallGicpDeserializeFillsPointsOnly)
{
  auto cloud = std::make_shared<small_gicp::PointCloud>();
  cloud->resize(3);
  for (int i = 0; i < 3; i++) cloud->point(i) = Eigen::Vector4d(i, 2.0 * i, 3.0 * i, 1.0);
  eidos::formats::SmallGicpBinary format;
  auto bytes = format.serialize(cloud);
  auto restored = std::any_cast<small_gicp::PointCloud::Ptr>(format.deserialize(bytes));
  ASSERT_EQ(restored->size(), 3u);
  EXPECT_TRUE(restored->normals.empty());
  EXPECT_TRUE(restored->covs.empty());
  EXPECT_DOUBLE_EQ(restored->point(2).y(), 4.0);
}

TEST(MapManager, EdgesAreStoredOncePerPairWithTheirCreator)
{
  TempDir dir;
  MapManager mm;
  fillStore(mm, 11);
  gtsam::NonlinearFactorGraph g;
  std::vector<std::string> owners;
  for (size_t i = 0; i < 10; i++) {
    g.add(between(X(i), X(i + 1)));
    owners.push_back("liso_factor");
  }
  // A loop closure x10 -> x2 delivered twice, and one that duplicates the odometry pair x3-x4.
  g.add(between(X(10), X(2)));
  owners.push_back("loop_closure");
  g.add(between(X(10), X(2)));
  owners.push_back("loop_closure");
  g.add(between(X(4), X(3)));
  owners.push_back("loop_closure");
  mm.addEdges(g, owners);
  mm.addEdges(g, owners);

  auto check = [](const MapManager & m) {
    EXPECT_EQ(m.getEdges().size(), 11u);  // ten odometry pairs and x2-x10
    EXPECT_EQ(m.getEdgeOwner(X(3), X(4)), "liso_factor");  // the creator stays the owner
    EXPECT_EQ(m.getEdgeOwner(X(10), X(2)), "loop_closure");
    EXPECT_EQ(m.getEdgeOwner(X(2), X(4)), "");
  };
  check(mm);

  ASSERT_TRUE(mm.saveMap(dir.file("map.map")));
  MapManager loaded;
  ASSERT_TRUE(loaded.loadMap(dir.file("map.map")));
  check(loaded);
}

TEST(MapManager, SnapshotIsConsistentAndGenerationTracksReplacement)
{
  TempDir dir;
  MapManager mm;
  fillStore(mm, 10);
  auto snap = mm.getKeyframeSnapshot(true);
  ASSERT_EQ(snap.keys.size(), 10u);
  ASSERT_EQ(snap.poses_6d->size(), 10u);
  ASSERT_TRUE(snap.kdtree);
  eidos::PointType q;
  q.x = 7.2f;
  q.y = 0.0f;
  q.z = 0.0f;
  q.intensity = 0.0f;
  std::vector<int> idx;
  std::vector<float> d2;
  ASSERT_EQ(snap.kdtree->nearestKSearch(q, 1, idx, d2), 1);
  EXPECT_EQ(snap.keys[idx[0]], X(7));
  EXPECT_EQ(mm.generation(), snap.generation);

  {
    MapManager small;
    fillStore(small, 3);
    ASSERT_TRUE(small.saveMap(dir.file("small.map")));
  }
  ASSERT_TRUE(mm.loadMap(dir.file("small.map")));
  EXPECT_NE(mm.generation(), snap.generation);
  // The old snapshot's tree is untouched by the load; a new snapshot matches the new store.
  EXPECT_EQ(snap.kdtree->getInputCloud()->size(), 10u);
  auto snap2 = mm.getKeyframeSnapshot(true);
  EXPECT_EQ(snap2.keys.size(), 3u);
  ASSERT_TRUE(snap2.kdtree->getInputCloud());
  EXPECT_EQ(snap2.kdtree->getInputCloud()->size(), 3u);

  mm.reset();
  EXPECT_NE(mm.generation(), snap2.generation);
  EXPECT_FALSE(mm.getKeyframeSnapshot(true).kdtree->getInputCloud());
}

TEST(MapManager, ClearSessionKeepsThePriorMapAndDropsTheSession)
{
  TempDir dir;
  const std::string prior_path = dir.file("prior.map");
  {
    MapManager prior;
    fillStore(prior, 5);  // x0..x4
    prior.registerGlobalFormat("gps_factor/utm_to_map", "raw_double3");
    prior.storeGlobal("gps_factor/utm_to_map", gtsam::Point3(4, 5, 6));
    gtsam::NonlinearFactorGraph g;
    std::vector<std::string> owners;
    for (size_t i = 0; i < 4; i++) {
      g.add(between(X(i), X(i + 1)));
      owners.push_back("liso_factor");
    }
    prior.addEdges(g, owners);
    ASSERT_TRUE(prior.saveMap(prior_path));
  }

  MapManager mm;
  mm.registerGlobalFormat("gps_factor/utm_to_map", "raw_double3");
  ASSERT_TRUE(mm.loadMap(prior_path));
  const auto loaded_generation = mm.generation();
  EXPECT_EQ(mm.clearSession(), 0u);  // nothing to clear right after a load
  EXPECT_EQ(mm.generation(), loaded_generation);

  // A session: keyframes x10..x12 with data, data for x13 that never became a keyframe, edges
  // to the prior map and between session keys, an extra owner on a prior edge, global data.
  fillStore(mm, 3, 10);
  mm.store(X(13), "test/cloud", Cloud::Ptr(pcl::make_shared<Cloud>()));
  gtsam::NonlinearFactorGraph g;
  g.add(between(X(4), X(10)));
  g.add(between(X(10), X(11)));
  g.add(between(X(11), X(12)));
  g.add(between(X(0), X(1)));
  mm.addEdges(g, {"liso_factor", "liso_factor", "liso_factor", "loop_closure"});
  mm.storeGlobal("gps_factor/utm_to_map", gtsam::Point3(7, 8, 9));
  mm.storeGlobal("session/extra", gtsam::Point3(1, 1, 1));

  auto before = mm.getKeyframeSnapshot();
  ASSERT_EQ(before.keys.size(), 8u);
  ASSERT_EQ(before.is_prior.size(), 8u);
  EXPECT_TRUE(before.is_prior[4]);
  EXPECT_FALSE(before.is_prior[5]);

  EXPECT_EQ(mm.clearSession(), 3u);
  EXPECT_NE(mm.generation(), before.generation);
  EXPECT_TRUE(mm.hasPriorMap());
  EXPECT_EQ(mm.numKeyframes(), 5);
  EXPECT_EQ(mm.getKeyList(), (std::vector<gtsam::Key>{X(0), X(1), X(2), X(3), X(4)}));
  EXPECT_EQ(mm.getCloudIndex(X(10)), -1);
  EXPECT_EQ(mm.getOwnerPlugin(X(11)), "");
  EXPECT_FALSE(mm.hasKeyframeData(X(11), "test/cloud"));
  EXPECT_FALSE(mm.hasKeyframeData(X(13), "test/cloud"));
  EXPECT_TRUE(mm.hasKeyframeData(X(2), "test/cloud"));
  EXPECT_EQ(mm.getEdges().size(), 4u);
  for (const auto & e : mm.getEdges()) {
    EXPECT_LE(e.b, X(4));
    EXPECT_EQ(e.owner, "liso_factor");
  }
  auto anchor = mm.retrieveGlobal<gtsam::Point3>("gps_factor/utm_to_map");
  ASSERT_TRUE(anchor.has_value());
  EXPECT_DOUBLE_EQ(anchor->z(), 6.0);  // the prior map's value, not the session's
  EXPECT_FALSE(mm.retrieveGlobal<gtsam::Point3>("session/extra").has_value());

  // Indices are 0..N-1 again and the snapshot, the tree and the cloud index agree.
  auto after = mm.getKeyframeSnapshot(true);
  ASSERT_EQ(after.keys.size(), 5u);
  for (size_t i = 0; i < after.keys.size(); i++) {
    EXPECT_EQ(mm.getCloudIndex(after.keys[i]), static_cast<int>(i));
    EXPECT_TRUE(after.is_prior[i]);
    EXPECT_FLOAT_EQ(after.poses_6d->points[i].x, static_cast<float>(i));
  }
  eidos::PointType q;
  q.x = 3.9f;
  q.y = 0.0f;
  q.z = 0.0f;
  q.intensity = 0.0f;
  std::vector<int> idx;
  std::vector<float> d2;
  ASSERT_EQ(after.kdtree->nearestKSearch(q, 1, idx, d2), 1);
  EXPECT_EQ(after.keys[idx[0]], X(4));

  // removeGlobal drops an entry; the next clearSession restores the prior map's value.
  EXPECT_TRUE(mm.removeGlobal("gps_factor/utm_to_map"));
  EXPECT_FALSE(mm.removeGlobal("gps_factor/utm_to_map"));
  EXPECT_FALSE(mm.retrieveGlobal<gtsam::Point3>("gps_factor/utm_to_map").has_value());
  const auto cleared_generation = mm.generation();
  EXPECT_EQ(mm.clearSession(), 0u);
  EXPECT_EQ(mm.generation(), cleared_generation);
  EXPECT_TRUE(mm.retrieveGlobal<gtsam::Point3>("gps_factor/utm_to_map").has_value());

  // The cleared store saves exactly the prior map.
  ASSERT_TRUE(mm.saveMap(dir.file("resaved.map")));
  MapManager check;
  ASSERT_TRUE(check.loadMap(dir.file("resaved.map")));
  EXPECT_EQ(check.numKeyframes(), 5);
  EXPECT_EQ(check.getEdges().size(), 4u);
}

TEST(MapManager, ClearSessionWithoutPriorMapEmptiesTheStore)
{
  TempDir dir;
  MapManager mm;
  fillStore(mm, 4);
  mm.registerGlobalFormat("gps_factor/utm_to_map", "raw_double3");
  mm.storeGlobal("gps_factor/utm_to_map", gtsam::Point3(4, 5, 6));
  gtsam::NonlinearFactorGraph g;
  g.add(between(X(0), X(1)));
  mm.addEdges(g, {"liso_factor"});

  EXPECT_EQ(mm.clearSession(), 4u);
  EXPECT_EQ(mm.numKeyframes(), 0);
  EXPECT_FALSE(mm.hasPriorMap());
  EXPECT_TRUE(mm.getEdges().empty());
  EXPECT_FALSE(mm.retrieveGlobal<gtsam::Point3>("gps_factor/utm_to_map").has_value());
  EXPECT_FALSE(mm.getKeyframeSnapshot(true).kdtree->getInputCloud());
  EXPECT_FALSE(mm.saveMap(dir.file("empty.map")));  // nothing left to save

  // Formats survive: the next session's keyframes and global data are saved.
  fillStore(mm, 2, 20);
  mm.storeGlobal("gps_factor/utm_to_map", gtsam::Point3(1, 2, 3));
  ASSERT_TRUE(mm.saveMap(dir.file("next.map")));
  MapManager loaded;
  ASSERT_TRUE(loaded.loadMap(dir.file("next.map")));
  EXPECT_EQ(loaded.getKeyList(), (std::vector<gtsam::Key>{X(20), X(21)}));
  EXPECT_TRUE(loaded.hasKeyframeData(X(21), "test/cloud"));
  EXPECT_TRUE(loaded.retrieveGlobal<gtsam::Point3>("gps_factor/utm_to_map").has_value());
}

TEST(MapManager, MemoryStatsAndRevisions)
{
  MapManager mm;
  EXPECT_EQ(mm.dataRevision(X(0), "test/cloud"), 0u);
  fillStore(mm, 10);
  auto stats = mm.memoryStats();
  EXPECT_EQ(stats.keyframes, 10u);
  EXPECT_EQ(stats.data_entries, 10u);
  EXPECT_EQ(stats.resident_entries, 10u);
  EXPECT_EQ(stats.evicted_entries, 0u);
  EXPECT_EQ(stats.budget_bytes, 0u);
  EXPECT_EQ(stats.resident_bytes, 10 * kStoredCloudBytes);

  // Every store gives the entry a new revision; replacing it updates the byte count.
  const auto r0 = mm.dataRevision(X(0), "test/cloud");
  EXPECT_GT(r0, 0u);
  EXPECT_NE(mm.dataRevision(X(1), "test/cloud"), r0);
  mm.store(X(0), "test/cloud", Cloud::Ptr(pcl::make_shared<Cloud>()));
  EXPECT_GT(mm.dataRevision(X(0), "test/cloud"), r0);
  EXPECT_EQ(mm.memoryStats().resident_bytes, 9 * kStoredCloudBytes + sizeof(Cloud));
  mm.store(X(3), "unregistered/key", X(4));  // counted, size unknown
  EXPECT_EQ(mm.memoryStats().data_entries, 11u);
  EXPECT_EQ(mm.memoryStats().resident_bytes, 9 * kStoredCloudBytes + sizeof(Cloud));

  mm.reset();
  stats = mm.memoryStats();
  EXPECT_EQ(stats.data_entries, 0u);
  EXPECT_EQ(stats.resident_bytes, 0u);

  // Format estimates: features count when present, another type gives 0.
  auto gicp = std::make_shared<small_gicp::PointCloud>();
  gicp->resize(3);
  eidos::formats::SmallGicpBinary format;
  EXPECT_EQ(format.memoryBytes(gicp), sizeof(small_gicp::PointCloud) + 3 * (32 + 32 + 128));
  EXPECT_EQ(format.memoryBytes(std::any(1.0)), 0u);
  EXPECT_EQ(format.memoryBytes(small_gicp::PointCloud::Ptr()), 0u);
}

TEST(MapManager, LazyLoadReadsEntriesOnDemandWithinTheBudget)
{
  TempDir dir;
  const std::string path = dir.file("map.map");
  {
    MapManager mm;
    fillStore(mm, 20);
    mm.registerKeyframeFormat("gps_factor/position", "raw_double3");
    mm.store(X(3), "gps_factor/position", gtsam::Point3(1, 2, 3));
    ASSERT_TRUE(mm.saveMap(path));
  }

  MapManager mm;
  const size_t budget = 5 * kStoredCloudBytes;
  mm.setMemoryBudget(budget, dir.file("spill"));
  ASSERT_TRUE(mm.loadMap(path));
  auto stats = mm.memoryStats();
  EXPECT_EQ(stats.data_entries, 21u);
  EXPECT_EQ(stats.resident_entries, 1u);  // the small GPS point is decoded at once
  EXPECT_EQ(stats.evicted_entries, 20u);  // clouds stay in the file until used
  EXPECT_EQ(stats.resident_bytes, 0u);
  EXPECT_TRUE(mm.hasKeyframeData(X(7), "test/cloud"));
  EXPECT_EQ(mm.getKeysWithData("test/cloud").size(), 20u);
  auto gps = mm.retrieve<gtsam::Point3>(X(3), "gps_factor/position");
  ASSERT_TRUE(gps.has_value());
  EXPECT_DOUBLE_EQ(gps->z(), 3.0);
  EXPECT_EQ(mm.memoryStats().disk_reads, 0u);
  EXPECT_FALSE(mm.retrieve<double>(X(4), "test/cloud").has_value());  // wrong type: still nullopt
  EXPECT_EQ(mm.memoryStats().disk_reads, 1u);  // but x4 was read and is now in memory

  for (size_t i = 0; i < 20; i++) EXPECT_TRUE(hasCloudOf(mm, i));
  stats = mm.memoryStats();
  EXPECT_EQ(stats.disk_reads, 20u);
  EXPECT_LE(stats.resident_bytes, budget);
  EXPECT_EQ(stats.resident_entries, 1u + 5u);
  EXPECT_EQ(stats.evictions, 15u);

  // The most recently used entries stay in memory; an evicted one is read again.
  EXPECT_TRUE(hasCloudOf(mm, 19));
  EXPECT_EQ(mm.memoryStats().disk_reads, 20u);
  EXPECT_TRUE(hasCloudOf(mm, 0));
  EXPECT_EQ(mm.memoryStats().disk_reads, 21u);
  EXPECT_EQ(countSpillFiles(dir.file("spill")), 0u);  // nothing of the session to spill
}

TEST(MapManager, LazyMapCanBeSavedOverItsOwnFile)
{
  TempDir dir;
  const std::string path = dir.file("map.map");
  {
    MapManager mm;
    fillStore(mm, 20);
    ASSERT_TRUE(mm.saveMap(path));
  }
  MapManager mm;
  mm.setMemoryBudget(5 * kStoredCloudBytes, dir.file("spill"));
  ASSERT_TRUE(mm.loadMap(path));
  EXPECT_TRUE(hasCloudOf(mm, 2));

  // The save copies evicted entries from the file it replaces, which stays readable through the open
  // connection after it became path.bak.
  ASSERT_TRUE(mm.saveMap(path));
  EXPECT_TRUE(hasCloudOf(mm, 7));
  // The next save deletes that .bak: the file is unlinked but stays readable.
  ASSERT_TRUE(mm.saveMap(path));
  for (size_t i = 0; i < 20; i++) EXPECT_TRUE(hasCloudOf(mm, i));
  ASSERT_TRUE(mm.saveMap(path));

  MapManager check;
  ASSERT_TRUE(check.loadMap(path));
  EXPECT_EQ(check.numKeyframes(), 20);
  for (size_t i = 0; i < 20; i++) EXPECT_TRUE(hasCloudOf(check, i));
}

TEST(MapManager, SessionDataIsSpilledEvictedAndSaved)
{
  TempDir dir;
  const std::string spill = dir.file("spill");
  MapManager mm;
  const size_t budget = 5 * kStoredCloudBytes;
  mm.setMemoryBudget(budget, spill);
  fillStore(mm, 20);

  // The spill thread writes the clouds to the spill file; then they can be evicted.
  ASSERT_TRUE(waitFor(
    [&] {
      auto s = mm.memoryStats();
      return s.pending_spill == 0 && s.resident_bytes <= budget;
    },
    10.0));
  auto stats = mm.memoryStats();
  EXPECT_EQ(stats.data_entries, 20u);
  EXPECT_GE(stats.evicted_entries, 15u);
  EXPECT_EQ(countSpillFiles(spill), 1u);
  for (size_t i = 0; i < 20; i++) EXPECT_TRUE(hasCloudOf(mm, i));
  EXPECT_GE(mm.memoryStats().disk_reads, 15u);
  EXPECT_LE(mm.memoryStats().resident_bytes, budget);

  // A saved map holds every entry, evicted or not; the spill file is not part of it.
  ASSERT_TRUE(mm.saveMap(dir.file("session.map")));
  {
    MapManager check;
    ASSERT_TRUE(check.loadMap(dir.file("session.map")));
    for (size_t i = 0; i < 20; i++) EXPECT_TRUE(hasCloudOf(check, i));
  }

  // A new session drops the old one's spill file.
  EXPECT_EQ(mm.clearSession(), 20u);
  EXPECT_TRUE(waitFor([&] { return countSpillFiles(spill) == 0; }, 5.0));
  stats = mm.memoryStats();
  EXPECT_EQ(stats.data_entries, 0u);
  EXPECT_EQ(stats.resident_bytes, 0u);

  // The next session spills into a new file, and the destructor removes it.
  fillStore(mm, 10, 100);
  ASSERT_TRUE(waitFor([&] { return mm.memoryStats().evicted_entries >= 5; }, 10.0));
  EXPECT_EQ(countSpillFiles(spill), 1u);
  EXPECT_TRUE(hasCloudOf(mm, 100));
}

TEST(MapManager, SpillFileIsRemovedWithTheMapManager)
{
  TempDir dir;
  const std::string spill = dir.file("spill");
  {
    MapManager mm;
    mm.setMemoryBudget(1, spill);  // evict everything that has a copy on disk
    fillStore(mm, 3);
    ASSERT_TRUE(waitFor([&] { return mm.memoryStats().evicted_entries == 3; }, 10.0));
    EXPECT_EQ(countSpillFiles(spill), 1u);
  }
  EXPECT_EQ(countSpillFiles(spill), 0u);
}

TEST(MapManager, ReplacingAnEvictedEntryKeepsTheNewData)
{
  TempDir dir;
  MapManager mm;
  mm.setMemoryBudget(1, dir.file("spill"));
  fillStore(mm, 3);
  ASSERT_TRUE(waitFor([&] { return mm.memoryStats().evicted_entries == 3; }, 10.0));

  const auto old_revision = mm.dataRevision(X(1), "test/cloud");
  auto replacement = pcl::make_shared<Cloud>();
  for (int j = 0; j < 2000; j++) {
    eidos::PointType p;
    p.x = static_cast<float>(j);
    p.y = 42.0f;
    p.z = 0.0f;
    p.intensity = 1.0f;
    replacement->push_back(p);
  }
  mm.store(X(1), "test/cloud", Cloud::Ptr(replacement));
  replacement.reset();
  EXPECT_GT(mm.dataRevision(X(1), "test/cloud"), old_revision);

  // Spilled and evicted again: the new data comes back from disk, not the old row.
  ASSERT_TRUE(waitFor([&] { return mm.memoryStats().evicted_entries == 3; }, 10.0));
  auto cloud = mm.retrieve<Cloud::Ptr>(X(1), "test/cloud");
  ASSERT_TRUE(cloud.has_value());
  ASSERT_EQ((*cloud)->size(), 2000u);
  EXPECT_FLOAT_EQ((*cloud)->points[1999].y, 42.0f);
  EXPECT_TRUE(hasCloudOf(mm, 2));

  ASSERT_TRUE(mm.saveMap(dir.file("replaced.map")));
  MapManager check;
  ASSERT_TRUE(check.loadMap(dir.file("replaced.map")));
  auto saved = check.retrieve<Cloud::Ptr>(X(1), "test/cloud");
  ASSERT_TRUE(saved.has_value());
  EXPECT_EQ((*saved)->size(), 2000u);
}

TEST(MapManager, ClearSessionKeepsALazilyLoadedPriorMap)
{
  TempDir dir;
  const std::string prior_path = dir.file("prior.map");
  {
    MapManager prior;
    fillStore(prior, 5);
    ASSERT_TRUE(prior.saveMap(prior_path));
  }
  MapManager mm;
  mm.setMemoryBudget(2 * kStoredCloudBytes, dir.file("spill"));
  ASSERT_TRUE(mm.loadMap(prior_path));
  fillStore(mm, 5, 10);  // session x10..x14
  ASSERT_TRUE(waitFor([&] { return mm.memoryStats().resident_bytes <= 2 * kStoredCloudBytes; }, 10.0));
  EXPECT_TRUE(hasCloudOf(mm, 12));

  EXPECT_EQ(mm.clearSession(), 5u);
  EXPECT_FALSE(mm.hasKeyframeData(X(12), "test/cloud"));
  for (size_t i = 0; i < 5; i++) EXPECT_TRUE(hasCloudOf(mm, i));
  ASSERT_TRUE(mm.saveMap(dir.file("resaved.map")));
  MapManager check;
  ASSERT_TRUE(check.loadMap(dir.file("resaved.map")));
  EXPECT_EQ(check.numKeyframes(), 5);
  for (size_t i = 0; i < 5; i++) EXPECT_TRUE(hasCloudOf(check, i));
}

TEST(MapManager, ConcurrentRetrieveStoreSaveAndEvictionStayConsistent)
{
  TempDir dir;
  const std::string path = dir.file("prior.map");
  {
    MapManager prior;
    fillStore(prior, 30);
    ASSERT_TRUE(prior.saveMap(path));
  }
  MapManager mm;
  mm.setMemoryBudget(4 * kStoredCloudBytes, dir.file("spill"));
  ASSERT_TRUE(mm.loadMap(path));

  std::atomic<bool> stop{false};
  std::atomic<size_t> stored_up_to{0};  // session keyframes x100..x(100+n-1) are stored
  std::atomic<int> good{0};
  std::atomic<int> bad{0};
  std::vector<std::thread> readers;
  for (int t = 0; t < 4; t++) {
    readers.emplace_back([&, t] {
      std::mt19937 rng(t);
      while (!stop) {
        const size_t n = stored_up_to;
        const size_t pick = rng() % (30 + n);
        const size_t i = pick < 30 ? pick : 100 + (pick - 30);
        (hasCloudOf(mm, i) ? good : bad)++;
      }
    });
  }
  bool saved = true;
  for (size_t k = 0; k < 40; k++) {
    fillStore(mm, 1, 100 + k);
    stored_up_to = k + 1;
    if (k == 20) saved = mm.saveMap(dir.file("during.map"));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  stop = true;
  for (auto & r : readers) r.join();

  EXPECT_TRUE(saved);
  EXPECT_EQ(bad.load(), 0);
  EXPECT_GT(good.load(), 100);
  EXPECT_GT(mm.memoryStats().evictions, 0u);
  ASSERT_TRUE(mm.saveMap(dir.file("after.map")));
  MapManager check;
  ASSERT_TRUE(check.loadMap(dir.file("after.map")));
  EXPECT_EQ(check.numKeyframes(), 70);
  for (size_t i = 0; i < 30; i++) EXPECT_TRUE(hasCloudOf(check, i));
  for (size_t i = 100; i < 140; i++) EXPECT_TRUE(hasCloudOf(check, i));
}

// slam/save_map may run during a tick: another thread must never see an edge whose keyframe is missing.
TEST(MapManager, ATickReachesTheStoreAtOnce)
{
  MapManager mm;
  std::atomic<bool> stop{false};
  std::atomic<int> dangling{0};
  std::atomic<int> reads{0};
  std::thread reader([&] {
    while (!stop) {
      const auto edges = mm.getEdges();
      for (const auto & e : edges) {
        if (mm.getCloudIndex(e.a) < 0 || mm.getCloudIndex(e.b) < 0) ++dangling;
      }
      ++reads;
    }
  });
  gtsam::Values optimized;
  for (size_t i = 0; i < 1500; i++) {
    optimized.insert(X(i), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(static_cast<double>(i), 0.0, 0.0)));
    gtsam::NonlinearFactorGraph factors;
    if (i > 0) factors.add(between(X(i - 1), X(i)));
    eidos::PoseType pose{};
    pose.x = static_cast<float>(i);
    mm.applyOptimization(factors, {"liso_factor"}, optimized, {{X(i), pose, "liso_factor"}});
  }
  stop = true;
  reader.join();
  EXPECT_EQ(dangling.load(), 0);
  EXPECT_GT(reads.load(), 0);
  EXPECT_EQ(mm.numKeyframes(), 1500);
  EXPECT_EQ(mm.getEdges().size(), 1499u);
}
