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
#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>
#include <sqlite3.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <eidos_msgs/srv/save_map.hpp>
#include <rclcpp/rclcpp.hpp>

#include "eidos/core/eidos_node.hpp"
#include "eidos/map/map_manager.hpp"

namespace
{

namespace fs = std::filesystem;
using eidos::MapManager;
using gtsam::symbol_shorthand::X;
using Rows = std::vector<std::string>;

/// Run a statement on a map file; returns every row as "col|col|...". Fails the test on any error.
Rows query(const std::string & path, const std::string & sql)
{
  Rows rows;
  sqlite3 * db = nullptr;
  EXPECT_EQ(sqlite3_open_v2(path.c_str(), &db, SQLITE_OPEN_READWRITE, nullptr), SQLITE_OK) << path;
  auto on_row = [](void * out, int n, char ** cols, char **) {
    std::string row;
    for (int i = 0; i < n; i++) row += (i ? "|" : "") + std::string(cols[i] ? cols[i] : "NULL");
    static_cast<Rows *>(out)->push_back(row);
    return 0;
  };
  EXPECT_EQ(sqlite3_exec(db, sql.c_str(), on_row, &rows, nullptr), SQLITE_OK) << sqlite3_errmsg(db);
  sqlite3_close(db);
  return rows;
}

/// Edges as "a-b:owner" with state indices, sorted.
Rows edges(const std::string & path)
{
  // Only the low 56 bits of a gtsam::Symbol are its index.
  auto rows = query(
    path,
    "SELECT (key_a & 0xFFFFFFFFFFFFFF) || '-' || (key_b & 0xFFFFFFFFFFFFFF) || ':' || owner FROM edges ORDER BY 1");
  std::sort(rows.begin(), rows.end());
  return rows;
}

std::string bytes(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

void addKeyframe(MapManager & map, int index, float x)
{
  eidos::PoseType pose{};
  pose.x = x;
  pose.time = index;
  map.addKeyframe(X(index), pose, "liso_factor");
  map.store<gtsam::Point3>(X(index), "gps_factor/position", gtsam::Point3(x, 0.0, 0.0));
}

void link(MapManager & map, int a, int b, const std::vector<std::string> & owners)
{
  gtsam::NonlinearFactorGraph graph;
  for (size_t i = 0; i < owners.size(); i++) {
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
      X(a), X(b), gtsam::Pose3::Identity(), gtsam::noiseModel::Unit::Create(6));
  }
  map.addEdges(graph, owners);
}

/// A chain of n keyframes one metre apart, starting at x0.
void fill(MapManager & map, int n, float x0)
{
  map.registerKeyframeFormat("gps_factor/position", "raw_double3");
  map.registerGlobalFormat("gps_factor/utm_to_map", "raw_double5");
  map.storeGlobal<std::array<double, 5>>("gps_factor/utm_to_map", {x0, 0.0, 0.0, 0.0, 0.0});
  for (int i = 0; i < n; i++) {
    addKeyframe(map, i, x0 + static_cast<float>(i));
    if (i > 0) link(map, i - 1, i, {"liso_factor"});
  }
}

class MapPersistence : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string dir = (fs::temp_directory_path() / "eidos_map_XXXXXX").string();
    ASSERT_NE(mkdtemp(dir.data()), nullptr);
    dir_ = dir;
    path_ = (dir_ / "test.map").string();
  }

  void TearDown() override
  {
    fs::remove_all(dir_);
  }

  /// Names of everything in the map directory, sorted.
  Rows files() const
  {
    Rows names;
    for (const auto & entry : fs::directory_iterator(dir_)) names.push_back(entry.path().filename().string());
    std::sort(names.begin(), names.end());
    return names;
  }

  fs::path dir_;
  std::string path_;
};

// ---- Saving over an existing map ----

TEST_F(MapPersistence, SaveOverLongerMapKeepsOnlyTheNewMap)
{
  MapManager old_map;
  fill(old_map, 5, 100.0f);
  ASSERT_TRUE(old_map.saveMap(path_));

  MapManager new_map;
  fill(new_map, 2, 0.0f);
  ASSERT_TRUE(new_map.saveMap(path_));

  EXPECT_EQ(query(path_, "SELECT id, CAST(x AS INTEGER) FROM keyframes ORDER BY id"), (Rows{"0|0", "1|1"}));
  EXPECT_EQ(query(path_, "SELECT value FROM metadata WHERE key = 'num_states'"), (Rows{"2"}));
  EXPECT_EQ(query(path_, "SELECT COUNT(*) FROM keyframe_data"), (Rows{"2"}));
  EXPECT_EQ(edges(path_), (Rows{"0-1:liso_factor"}));

  MapManager loaded;
  loaded.registerGlobalFormat("gps_factor/utm_to_map", "raw_double5");
  ASSERT_TRUE(loaded.loadMap(path_));
  ASSERT_EQ(loaded.numKeyframes(), 2);
  EXPECT_FLOAT_EQ(loaded.getKeyPoses6D()->points[0].x, 0.0f);
  EXPECT_DOUBLE_EQ(loaded.retrieve<gtsam::Point3>(X(1), "gps_factor/position")->x(), 1.0);
  EXPECT_DOUBLE_EQ((*loaded.retrieveGlobal<std::array<double, 5>>("gps_factor/utm_to_map"))[0], 0.0);
}

TEST_F(MapPersistence, SaveOverShorterMapKeepsOnlyTheNewMap)
{
  MapManager old_map;
  fill(old_map, 2, 100.0f);
  ASSERT_TRUE(old_map.saveMap(path_));

  MapManager new_map;
  fill(new_map, 3, 0.0f);
  ASSERT_TRUE(new_map.saveMap(path_));

  EXPECT_EQ(query(path_, "SELECT id, CAST(x AS INTEGER) FROM keyframes ORDER BY id"), (Rows{"0|0", "1|1", "2|2"}));
}

TEST_F(MapPersistence, LoadThenSaveOverTheSameFile)
{
  MapManager first;
  fill(first, 3, 0.0f);
  ASSERT_TRUE(first.saveMap(path_));

  MapManager map;
  fill(map, 0, 0.0f);
  ASSERT_TRUE(map.loadMap(path_));
  addKeyframe(map, 3, 50.0f);
  ASSERT_TRUE(map.saveMap(path_));
  EXPECT_EQ(
    query(path_, "SELECT id, CAST(x AS INTEGER) FROM keyframes ORDER BY id"), (Rows{"0|0", "1|1", "2|2", "3|50"}));
  EXPECT_EQ(files(), (Rows{"test.map"}));
}

// ---- Data of plugins that are not running ----

TEST_F(MapPersistence, DataWithoutARegisteredFormatSurvives)
{
  MapManager source;
  fill(source, 3, 0.0f);
  ASSERT_TRUE(source.saveMap(path_));
  const std::string all_data =
    "SELECT gtsam_key, data_key, hex(data) FROM keyframe_data UNION ALL SELECT 0, data_key, hex(data) FROM global_data "
    "UNION ALL SELECT 1, data_key, format || scope FROM data_formats ORDER BY 1, 2";
  const auto before = query(path_, all_data);
  ASSERT_EQ(before.size(), 6u);

  MapManager map;  // no plugin has registered anything
  ASSERT_TRUE(map.loadMap(path_));
  ASSERT_TRUE(map.saveMap(path_));
  EXPECT_EQ(query(path_, all_data), before);
}

TEST_F(MapPersistence, DataInAFormatThisBuildDoesNotKnowSurvives)
{
  MapManager source;
  fill(source, 3, 0.0f);
  ASSERT_TRUE(source.saveMap(path_));
  query(
    path_,
    "INSERT INTO data_formats VALUES ('new_plugin/cloud', 'future_format', 'keyframe');"
    "INSERT INTO data_formats VALUES ('new_plugin/config', 'future_format', 'global');"
    "INSERT INTO keyframe_data SELECT gtsam_key, 'new_plugin/cloud', x'00FF' FROM keyframes WHERE id < 2;"
    "INSERT INTO global_data VALUES ('new_plugin/config', x'0102');");

  MapManager map;
  fill(map, 0, 0.0f);
  ASSERT_TRUE(map.loadMap(path_));
  ASSERT_TRUE(map.saveMap(path_));
  EXPECT_EQ(
    query(path_, "SELECT hex(data) FROM keyframe_data WHERE data_key = 'new_plugin/cloud'"), (Rows{"00FF", "00FF"}));
  EXPECT_EQ(query(path_, "SELECT hex(data) FROM global_data WHERE data_key = 'new_plugin/config'"), (Rows{"0102"}));
  EXPECT_EQ(
    query(path_, "SELECT scope FROM data_formats WHERE format = 'future_format' ORDER BY scope"),
    (Rows{"global", "keyframe"}));
  EXPECT_EQ(query(path_, "SELECT COUNT(*) FROM keyframe_data WHERE data_key = 'gps_factor/position'"), (Rows{"3"}));
}

// ---- Failed saves ----

TEST_F(MapPersistence, RejectedRowFailsTheSaveAndKeepsThePreviousMap)
{
  MapManager map;
  fill(map, 3, 0.0f);
  ASSERT_TRUE(map.saveMap(path_));
  const auto before = bytes(path_);

  // Two keyframes with one key: the second row cannot be stored.
  addKeyframe(map, 0, 77.0f);
  EXPECT_FALSE(map.saveMap(path_));
  EXPECT_TRUE(bytes(path_) == before);
  EXPECT_EQ(files(), (Rows{"test.map"}));
}

TEST_F(MapPersistence, FullDiskFailsTheSaveAndKeepsThePreviousMap)
{
  MapManager old_map;
  fill(old_map, 3, 0.0f);
  ASSERT_TRUE(old_map.saveMap(path_));
  const auto before = bytes(path_);

  MapManager big_map;
  fill(big_map, 5000, 0.0f);
  // Writes past this file size fail, like on a full disk. Works for root too.
  rlimit old_limit{};
  ASSERT_EQ(getrlimit(RLIMIT_FSIZE, &old_limit), 0);
  auto old_handler = std::signal(SIGXFSZ, SIG_IGN);
  rlimit limit = old_limit;
  limit.rlim_cur = 100 * 1024;
  ASSERT_EQ(setrlimit(RLIMIT_FSIZE, &limit), 0);
  const bool saved = big_map.saveMap(path_);
  setrlimit(RLIMIT_FSIZE, &old_limit);
  std::signal(SIGXFSZ, old_handler);

  EXPECT_FALSE(saved);
  EXPECT_TRUE(bytes(path_) == before);
  EXPECT_EQ(files(), (Rows{"test.map"}));
}

TEST_F(MapPersistence, UnusableDirectoryFailsTheSave)
{
  std::ofstream(dir_ / "file") << "not a directory";
  MapManager map;
  fill(map, 2, 0.0f);
  bool saved = true;
  EXPECT_NO_THROW(saved = map.saveMap((dir_ / "file" / "test.map").string()));
  EXPECT_FALSE(saved);
}

TEST_F(MapPersistence, WriteProtectedMapIsNotReplaced)
{
  if (geteuid() == 0) GTEST_SKIP() << "root may write to every file";
  MapManager map;
  fill(map, 2, 0.0f);
  ASSERT_TRUE(map.saveMap(path_));
  const auto before = bytes(path_);
  fs::permissions(path_, fs::perms::owner_read);
  addKeyframe(map, 2, 2.0f);
  EXPECT_FALSE(map.saveMap(path_));
  EXPECT_TRUE(bytes(path_) == before);
}

// ---- Saving without keyframes ----

TEST_F(MapPersistence, EmptyMapDoesNotReplaceAnExistingOne)
{
  MapManager map;
  fill(map, 3, 0.0f);
  ASSERT_TRUE(map.saveMap(path_));
  std::ofstream(path_ + "-wal") << "wal";
  std::ofstream(path_ + "-journal") << "journal";
  const auto before = bytes(path_);

  MapManager empty;
  fill(empty, 0, 0.0f);  // formats and global data, but no keyframes
  EXPECT_FALSE(empty.saveMap(path_));
  EXPECT_TRUE(bytes(path_) == before);
  EXPECT_EQ(bytes(path_ + "-wal"), "wal");
  EXPECT_EQ(bytes(path_ + "-journal"), "journal");
  EXPECT_EQ(files(), (Rows{"test.map", "test.map-journal", "test.map-wal"}));
}

TEST_F(MapPersistence, EmptyMapIsSavedToANewPath)
{
  MapManager empty;
  ASSERT_TRUE(empty.saveMap(path_));
  EXPECT_EQ(query(path_, "SELECT COUNT(*) FROM keyframes"), (Rows{"0"}));
}

TEST_F(MapPersistence, SaveServiceSaysWhyAnEmptyMapWasRefused)
{
  MapManager map;
  fill(map, 3, 0.0f);
  ASSERT_TRUE(map.saveMap(path_));
  const auto before = bytes(path_);

  rclcpp::init(0, nullptr);
  {
    const std::string service = "/test_map_persistence/save_map";
    auto node = std::make_shared<eidos::EidosNode>(
      rclcpp::NodeOptions().parameter_overrides({{"topics.save_map_service", service}, {"map.save_path", path_}}));
    node->configure();
    auto client_node = std::make_shared<rclcpp::Node>("test_map_persistence_client");
    auto client = client_node->create_client<eidos_msgs::srv::SaveMap>(service);
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.add_node(client_node);

    // No path in the request: the node saves to map.save_path.
    auto future = client->async_send_request(std::make_shared<eidos_msgs::srv::SaveMap::Request>());
    ASSERT_EQ(executor.spin_until_future_complete(future, std::chrono::seconds(10)), rclcpp::FutureReturnCode::SUCCESS);
    const auto response = future.get();
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("no keyframes"), std::string::npos) << response->message;
    EXPECT_NE(response->message.find(path_), std::string::npos) << response->message;
  }
  rclcpp::shutdown();
  EXPECT_TRUE(bytes(path_) == before);
}

// ---- Leftover SQLite files ----

TEST_F(MapPersistence, LeftoverWalOfThePreviousMapDoesNotReachTheNewMap)
{
  // A crashed writer leaves the map with a -wal that holds committed pages.
  MapManager old_map;
  fill(old_map, 5, 100.0f);
  const auto crashed = (dir_ / "crashed.map").string();
  ASSERT_TRUE(old_map.saveMap(crashed));
  sqlite3 * db = nullptr;
  ASSERT_EQ(sqlite3_open(crashed.c_str(), &db), SQLITE_OK);
  ASSERT_EQ(
    sqlite3_exec(db, "PRAGMA journal_mode=WAL; UPDATE keyframes SET x = 555;", nullptr, nullptr, nullptr), SQLITE_OK);
  fs::copy_file(crashed, path_);
  fs::copy_file(crashed + "-wal", path_ + "-wal");
  sqlite3_close(db);
  fs::remove(crashed);
  ASSERT_GT(fs::file_size(path_ + "-wal"), 0u);
  const auto map_before = bytes(path_);
  const auto wal_before = bytes(path_ + "-wal");

  // A failed save leaves both files alone.
  MapManager bad_map;
  fill(bad_map, 2, 0.0f);
  addKeyframe(bad_map, 0, 77.0f);
  EXPECT_FALSE(bad_map.saveMap(path_));
  EXPECT_TRUE(bytes(path_) == map_before);
  EXPECT_TRUE(bytes(path_ + "-wal") == wal_before);

  MapManager new_map;
  fill(new_map, 2, 0.0f);
  ASSERT_TRUE(new_map.saveMap(path_));
  EXPECT_EQ(files(), (Rows{"test.map"}));
  EXPECT_EQ(query(path_, "SELECT id, CAST(x AS INTEGER) FROM keyframes ORDER BY id"), (Rows{"0|0", "1|1"}));
  EXPECT_EQ(query(path_, "PRAGMA integrity_check"), (Rows{"ok"}));
}

TEST_F(MapPersistence, LeftoverJournalOfThePreviousMapDoesNotReachTheNewMap)
{
  // A writer that crashed halfway through a transaction leaves a -journal to roll it back with.
  MapManager old_map;
  fill(old_map, 500, 100.0f);
  const auto crashed = (dir_ / "crashed.map").string();
  ASSERT_TRUE(old_map.saveMap(crashed));
  sqlite3 * db = nullptr;
  ASSERT_EQ(sqlite3_open(crashed.c_str(), &db), SQLITE_OK);
  ASSERT_EQ(
    sqlite3_exec(
      db,
      "PRAGMA journal_mode=DELETE; PRAGMA cache_size=1; BEGIN; UPDATE keyframes SET x = 555;",
      nullptr,
      nullptr,
      nullptr),
    SQLITE_OK);
  fs::copy_file(crashed, path_);
  fs::copy_file(crashed + "-journal", path_ + "-journal");
  sqlite3_close(db);
  fs::remove(crashed);

  MapManager new_map;
  fill(new_map, 300, 0.0f);
  ASSERT_TRUE(new_map.saveMap(path_));
  EXPECT_EQ(files(), (Rows{"test.map"}));
  EXPECT_EQ(query(path_, "SELECT COUNT(*), CAST(MAX(x) AS INTEGER) FROM keyframes"), (Rows{"300|299"}));
  EXPECT_EQ(query(path_, "PRAGMA integrity_check"), (Rows{"ok"}));
}

TEST_F(MapPersistence, MapHeldOpenInWalModeIsNotReplaced)
{
  MapManager map;
  fill(map, 3, 0.0f);
  ASSERT_TRUE(map.saveMap(path_));
  sqlite3 * db = nullptr;
  ASSERT_EQ(sqlite3_open(path_.c_str(), &db), SQLITE_OK);
  ASSERT_EQ(
    sqlite3_exec(db, "PRAGMA journal_mode=WAL; UPDATE keyframes SET x = 555;", nullptr, nullptr, nullptr), SQLITE_OK);

  MapManager new_map;
  fill(new_map, 2, 0.0f);
  EXPECT_FALSE(new_map.saveMap(path_));
  sqlite3_close(db);
  EXPECT_EQ(query(path_, "SELECT COUNT(*) FROM keyframes WHERE x = 555"), (Rows{"3"}));

  EXPECT_TRUE(new_map.saveMap(path_));
  EXPECT_EQ(query(path_, "SELECT COUNT(*) FROM keyframes"), (Rows{"2"}));
}

TEST_F(MapPersistence, LeftoverTemporaryFilesAreReplaced)
{
  for (const char * suffix : {".tmp", ".tmp-journal", ".tmp-wal"}) std::ofstream(path_ + suffix) << "garbage";
  MapManager map;
  fill(map, 2, 0.0f);
  ASSERT_TRUE(map.saveMap(path_));
  EXPECT_EQ(files(), (Rows{"test.map"}));
  EXPECT_EQ(query(path_, "PRAGMA integrity_check"), (Rows{"ok"}));
}

TEST_F(MapPersistence, SaveThroughASymlinkUpdatesItsTarget)
{
  MapManager old_map;
  fill(old_map, 3, 100.0f);
  ASSERT_TRUE(old_map.saveMap(path_));
  const auto symlink = (dir_ / "latest.map").string();
  fs::create_symlink("test.map", symlink);

  MapManager new_map;
  fill(new_map, 2, 0.0f);
  ASSERT_TRUE(new_map.saveMap(symlink));
  EXPECT_TRUE(fs::is_symlink(symlink));
  EXPECT_EQ(query(path_, "SELECT COUNT(*) FROM keyframes"), (Rows{"2"}));
}

// ---- Edges ----

TEST_F(MapPersistence, EdgesOfAllOwnersOnAPairSurvive)
{
  MapManager map;
  fill(map, 2, 0.0f);  // liso_factor links 0-1
  link(map, 0, 1, {"imu_factor"});
  link(map, 1, 0, {"motion_model_factor"});  // the same pair, keys swapped
  const Rows expected{"0-1:imu_factor", "0-1:liso_factor", "0-1:motion_model_factor"};

  ASSERT_TRUE(map.saveMap(path_));
  EXPECT_EQ(edges(path_), expected);

  // Through the in-memory structure of a second MapManager and back to a file.
  MapManager loaded;
  ASSERT_TRUE(loaded.loadMap(path_));
  EXPECT_EQ(loaded.getAdjacency(), map.getAdjacency());
  EXPECT_EQ(map.getEdgeOwner(X(0), X(1)), "motion_model_factor");  // the newest
  EXPECT_EQ(loaded.getEdgeOwner(X(0), X(1)), "motion_model_factor");
  const auto second = (dir_ / "second.map").string();
  ASSERT_TRUE(loaded.saveMap(second));
  EXPECT_EQ(edges(second), expected);
}

TEST_F(MapPersistence, RepeatedEdgesOfOneOwnerSurvive)
{
  MapManager map;
  fill(map, 2, 0.0f);
  link(map, 0, 1, {"loop_closure", "loop_closure"});

  ASSERT_TRUE(map.saveMap(path_));
  EXPECT_EQ(edges(path_), (Rows{"0-1:liso_factor", "0-1:loop_closure", "0-1:loop_closure"}));
  MapManager loaded;
  ASSERT_TRUE(loaded.loadMap(path_));
  EXPECT_EQ(loaded.getAdjacency(), map.getAdjacency());
}

// ---- Maps written before edges could repeat ----

TEST_F(MapPersistence, OldFormatMapLoadsAndCanBeSavedOver)
{
  MapManager source;
  fill(source, 3, 0.0f);
  ASSERT_TRUE(source.saveMap(path_));
  query(
    path_,
    "PRAGMA journal_mode=WAL; DROP TABLE edges;"
    "CREATE TABLE edges (key_a INTEGER, key_b INTEGER, owner TEXT, PRIMARY KEY (key_a, key_b));"
    "INSERT INTO edges SELECT a.gtsam_key, b.gtsam_key, 'liso_factor' FROM keyframes a JOIN keyframes b ON b.id = a.id "
    "+ 1;");

  MapManager map;
  fill(map, 0, 0.0f);
  ASSERT_TRUE(map.loadMap(path_));
  EXPECT_EQ(map.numKeyframes(), 3);
  EXPECT_EQ(map.getEdgeOwner(X(1), X(2)), "liso_factor");
  EXPECT_TRUE(map.hasKeyframeData(X(2), "gps_factor/position"));

  link(map, 0, 1, {"imu_factor"});
  ASSERT_TRUE(map.saveMap(path_));
  EXPECT_EQ(edges(path_), (Rows{"0-1:imu_factor", "0-1:liso_factor", "1-2:liso_factor"}));
  EXPECT_EQ(files(), (Rows{"test.map"}));
}

}  // namespace
