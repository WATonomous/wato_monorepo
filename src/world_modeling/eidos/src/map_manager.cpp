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

#include "eidos/map/map_manager.hpp"

#include <gtsam/inference/Symbol.h>
#include <sqlite3.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "eidos/map/registry.hpp"

namespace eidos
{

MapManager::MapManager()
{
  key_poses_3d_ = pcl::make_shared<pcl::PointCloud<PointType>>();
  key_poses_6d_ = pcl::make_shared<pcl::PointCloud<PoseType>>();
  kdtree_ = pcl::make_shared<pcl::KdTreeFLANN<PointType>>();
}

MapManager::~MapManager()
{
  if (load_db_) {
    sqlite3_close(load_db_);
    load_db_ = nullptr;
  }
}

// ==========================================================================
// Format registration
// ==========================================================================

void MapManager::registerKeyframeFormat(const std::string & data_key, const std::string & format)
{
  keyframe_formats_[data_key] = format;
}

void MapManager::registerGlobalFormat(const std::string & data_key, const std::string & format)
{
  global_formats_[data_key] = format;
}

// ==========================================================================
// Keyframe pose management (unchanged from v1)
// ==========================================================================

void MapManager::addKeyframe(gtsam::Key gtsam_key, const PoseType & pose, const std::string & owner)
{
  if (owner.empty()) {
    RCLCPP_ERROR(logger_, "\033[33m[MapManager]\033[0m addKeyframe called with empty owner for key %lu", gtsam_key);
    return;
  }
  std::lock_guard<std::mutex> lock(mtx_);
  int cloud_index = static_cast<int>(key_poses_3d_->size());
  PointType pose_3d;
  pose_3d.x = pose.x;
  pose_3d.y = pose.y;
  pose_3d.z = pose.z;
  pose_3d.intensity = static_cast<float>(cloud_index);
  key_poses_3d_->push_back(pose_3d);
  PoseType pose_6d = pose;
  pose_6d.intensity = static_cast<float>(cloud_index);
  key_poses_6d_->push_back(pose_6d);
  key_to_cloud_index_[gtsam_key] = cloud_index;
  key_list_.push_back(gtsam_key);
  if (!owner.empty()) key_owner_plugin_[gtsam_key] = owner;
  kdtree_dirty_ = true;
}

std::string MapManager::getOwnerPlugin(gtsam::Key gtsam_key) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto it = key_owner_plugin_.find(gtsam_key);
  return (it != key_owner_plugin_.end()) ? it->second : "";
}

void MapManager::updatePoses(const gtsam::Values & optimized)
{
  std::lock_guard<std::mutex> lock(mtx_);
  for (const auto & [gtsam_key, cloud_idx] : key_to_cloud_index_) {
    if (!optimized.exists(gtsam_key)) continue;
    auto pose = optimized.at<gtsam::Pose3>(gtsam_key);
    key_poses_3d_->points[cloud_idx].x = static_cast<float>(pose.translation().x());
    key_poses_3d_->points[cloud_idx].y = static_cast<float>(pose.translation().y());
    key_poses_3d_->points[cloud_idx].z = static_cast<float>(pose.translation().z());
    key_poses_6d_->points[cloud_idx].x = key_poses_3d_->points[cloud_idx].x;
    key_poses_6d_->points[cloud_idx].y = key_poses_3d_->points[cloud_idx].y;
    key_poses_6d_->points[cloud_idx].z = key_poses_3d_->points[cloud_idx].z;
    key_poses_6d_->points[cloud_idx].roll = static_cast<float>(pose.rotation().roll());
    key_poses_6d_->points[cloud_idx].pitch = static_cast<float>(pose.rotation().pitch());
    key_poses_6d_->points[cloud_idx].yaw = static_cast<float>(pose.rotation().yaw());
  }
  kdtree_dirty_ = true;
}

pcl::PointCloud<PointType>::Ptr MapManager::getKeyPoses3D() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return pcl::make_shared<pcl::PointCloud<PointType>>(*key_poses_3d_);
}

pcl::PointCloud<PoseType>::Ptr MapManager::getKeyPoses6D() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return pcl::make_shared<pcl::PointCloud<PoseType>>(*key_poses_6d_);
}

pcl::KdTreeFLANN<PointType>::Ptr MapManager::getKdTree()
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (kdtree_dirty_ && !key_poses_3d_->empty()) {
    kdtree_->setInputCloud(key_poses_3d_);
    kdtree_dirty_ = false;
  }
  return kdtree_;
}

int MapManager::numKeyframes() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return static_cast<int>(key_poses_3d_->size());
}

std::vector<gtsam::Key> MapManager::getKeyList() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return key_list_;
}

int MapManager::getCloudIndex(gtsam::Key gtsam_key) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto it = key_to_cloud_index_.find(gtsam_key);
  return (it != key_to_cloud_index_.end()) ? it->second : -1;
}

gtsam::Key MapManager::getKeyFromCloudIndex(int cloud_index) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  for (const auto & [key, idx] : key_to_cloud_index_) {
    if (idx == cloud_index) return key;
  }
  return 0;
}

// ==========================================================================
// Data storage helpers
// ==========================================================================

bool MapManager::hasKeyframeData(gtsam::Key key, const std::string & data_key) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto kf = keyframe_data_.find(key);
  if (kf == keyframe_data_.end()) return false;
  return kf->second.count(data_key) > 0;
}

// ==========================================================================
// Graph adjacency (unchanged)
// ==========================================================================

void MapManager::addEdges(
  const gtsam::NonlinearFactorGraph & new_factors, const std::vector<std::string> & factor_owners)
{
  std::lock_guard<std::mutex> lock(mtx_);
  for (size_t i = 0; i < new_factors.size(); i++) {
    auto factor = new_factors[i];
    if (!factor) continue;
    auto keys = factor->keys();
    std::string owner = (i < factor_owners.size()) ? factor_owners[i] : "";
    for (size_t a = 0; a < keys.size(); a++) {
      for (size_t b = a + 1; b < keys.size(); b++) {
        adjacency_[keys[a]].push_back(keys[b]);
        adjacency_[keys[b]].push_back(keys[a]);
        auto edge_key = std::make_pair(std::min(keys[a], keys[b]), std::max(keys[a], keys[b]));
        if (!owner.empty()) edge_owners_[edge_key].push_back(owner);
      }
    }
  }
}

std::unordered_map<gtsam::Key, std::vector<gtsam::Key>> MapManager::getAdjacency() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return adjacency_;
}

std::string MapManager::getEdgeOwner(gtsam::Key key_a, gtsam::Key key_b) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto edge_key = std::make_pair(std::min(key_a, key_b), std::max(key_a, key_b));
  auto it = edge_owners_.find(edge_key);
  return (it != edge_owners_.end()) ? it->second.back() : "";
}

// ==========================================================================
// SQLite Persistence
// ==========================================================================

namespace
{

struct SqliteCloser
{
  void operator()(sqlite3 * db) const
  {
    sqlite3_close(db);
  }

  void operator()(sqlite3_stmt * stmt) const
  {
    sqlite3_finalize(stmt);
  }
};

using Database = std::unique_ptr<sqlite3, SqliteCloser>;
using Statement = std::unique_ptr<sqlite3_stmt, SqliteCloser>;

/// Throws with SQLite's message unless `rc` is the expected result code.
void check(sqlite3 * db, int rc, int expected = SQLITE_OK)
{
  if (rc != expected) throw std::runtime_error(db ? sqlite3_errmsg(db) : sqlite3_errstr(rc));
}

Database openForWriting(const std::string & path)
{
  sqlite3 * raw = nullptr;
  int rc = sqlite3_open(path.c_str(), &raw);
  Database db(raw);
  check(db.get(), rc);
  return db;
}

void execSql(sqlite3 * db, const char * sql)
{
  check(db, sqlite3_exec(db, sql, nullptr, nullptr, nullptr));
}

Statement prepare(sqlite3 * db, const char * sql)
{
  sqlite3_stmt * raw = nullptr;
  check(db, sqlite3_prepare_v2(db, sql, -1, &raw, nullptr));
  return Statement(raw);
}

void bindValue(sqlite3_stmt * stmt, int column, int64_t value)
{
  check(sqlite3_db_handle(stmt), sqlite3_bind_int64(stmt, column, value));
}

void bindValue(sqlite3_stmt * stmt, int column, double value)
{
  check(sqlite3_db_handle(stmt), sqlite3_bind_double(stmt, column, value));
}

void bindValue(sqlite3_stmt * stmt, int column, const std::string & text)
{
  check(sqlite3_db_handle(stmt), sqlite3_bind_text(stmt, column, text.c_str(), -1, SQLITE_TRANSIENT));
}

void bindValue(sqlite3_stmt * stmt, int column, const std::vector<uint8_t> & bytes)
{
  check(sqlite3_db_handle(stmt), sqlite3_bind_blob64(stmt, column, bytes.data(), bytes.size(), SQLITE_TRANSIENT));
}

void insertRow(sqlite3_stmt * stmt)
{
  check(sqlite3_db_handle(stmt), sqlite3_step(stmt), SQLITE_DONE);
  check(sqlite3_db_handle(stmt), sqlite3_reset(stmt));
}

/// SQLite applies these files to whatever database has the matching name, so they must not outlive theirs.
void removeSidecars(const std::string & path)
{
  for (const char * suffix : {"-journal", "-wal", "-shm"}) std::filesystem::remove(path + suffix);
}

/// Move what a crashed writer or a reader left next to the map into the map itself, then remove those files.
/// The map stays complete if the save fails afterwards.
void foldSidecars(const std::string & path)
{
  namespace fs = std::filesystem;
  if (fs::exists(path) && (fs::exists(path + "-wal") || fs::exists(path + "-journal"))) {
    execSql(openForWriting(path).get(), "PRAGMA journal_mode=DELETE; SELECT COUNT(*) FROM sqlite_master;");
    if (fs::exists(path + "-wal")) throw std::runtime_error("the existing map is in use");
  }
  removeSidecars(path);
}

}  // namespace

bool MapManager::saveMap(const std::string & path, std::string * error)
{
  std::lock_guard<std::mutex> lock(mtx_);
  namespace fs = std::filesystem;

  std::string temp_path;
  try {
    // E.g. a save request right after startup, before anything was mapped or loaded
    if (key_list_.empty() && fs::exists(path)) {
      throw std::runtime_error("there are no keyframes to save, so the existing file was kept");
    }

    // Write through a symlink instead of replacing it
    const std::string target = fs::exists(path) ? fs::canonical(path).string() : path;
    if (fs::exists(target) && access(target.c_str(), W_OK) != 0) throw std::runtime_error("file is write-protected");

    // Ensure parent directory exists
    if (const auto parent = fs::path(target).parent_path(); !parent.empty()) fs::create_directories(parent);

    // The previous map is only replaced once the new one is complete on disk
    temp_path = target + ".tmp";
    fs::remove(temp_path);
    removeSidecars(temp_path);
    writeMapFile(temp_path);
    foldSidecars(target);
    fs::rename(temp_path, target);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "\033[33m[MapManager]\033[0m Failed to save map %s: %s", path.c_str(), e.what());
    if (error) *error = e.what();
    if (!temp_path.empty()) {
      std::error_code ignored;
      fs::remove(temp_path, ignored);
      fs::remove(temp_path + "-journal", ignored);
    }
    return false;
  }

  size_t num_edges = 0;
  for (const auto & [edge, owners] : edge_owners_) num_edges += owners.size();
  RCLCPP_INFO(
    logger_,
    "\033[33m[MapManager]\033[0m Saved map: %s (%zu keyframes, %zu edges)",
    path.c_str(),
    key_list_.size(),
    num_edges);
  return true;
}

void MapManager::writeMapFile(const std::string & path) const
{
  const Database database = openForWriting(path);
  sqlite3 * db = database.get();

  // Create tables
  execSql(db, "BEGIN TRANSACTION;");

  execSql(db, "CREATE TABLE metadata (key TEXT PRIMARY KEY, value TEXT);");
  execSql(
    db,
    "CREATE TABLE keyframes ("
    "id INTEGER PRIMARY KEY, gtsam_key INTEGER UNIQUE, "
    "x REAL, y REAL, z REAL, roll REAL, pitch REAL, yaw REAL, "
    "time REAL, owner TEXT);");
  execSql(
    db,
    "CREATE TABLE keyframe_data ("
    "gtsam_key INTEGER, data_key TEXT, data BLOB, "
    "PRIMARY KEY (gtsam_key, data_key));");
  execSql(
    db,
    "CREATE TABLE global_data ("
    "data_key TEXT PRIMARY KEY, data BLOB);");
  // One row per factor: several plugins, or one plugin several times, can link the same pair
  execSql(
    db,
    "CREATE TABLE edges ("
    "key_a INTEGER, key_b INTEGER, owner TEXT);");
  execSql(
    db,
    "CREATE TABLE data_formats ("
    "data_key TEXT PRIMARY KEY, format TEXT, scope TEXT);");

  // Metadata
  {
    const Statement statement = prepare(db, "INSERT INTO metadata VALUES(?,?)");
    sqlite3_stmt * stmt = statement.get();
    auto insert = [&](const std::string & k, const std::string & v) {
      bindValue(stmt, 1, k);
      bindValue(stmt, 2, v);
      insertRow(stmt);
    };
    insert("version", "4");
    insert("num_states", std::to_string(key_list_.size()));
  }

  // Keyframe poses
  {
    const Statement statement = prepare(db, "INSERT INTO keyframes VALUES(?,?,?,?,?,?,?,?,?,?)");
    sqlite3_stmt * stmt = statement.get();
    for (size_t i = 0; i < key_list_.size(); i++) {
      auto k = key_list_[i];
      auto & p = key_poses_6d_->points[i];
      std::string owner;
      auto oit = key_owner_plugin_.find(k);
      if (oit != key_owner_plugin_.end()) owner = oit->second;

      bindValue(stmt, 1, static_cast<int64_t>(i));
      bindValue(stmt, 2, static_cast<int64_t>(k));
      bindValue(stmt, 3, static_cast<double>(p.x));
      bindValue(stmt, 4, static_cast<double>(p.y));
      bindValue(stmt, 5, static_cast<double>(p.z));
      bindValue(stmt, 6, static_cast<double>(p.roll));
      bindValue(stmt, 7, static_cast<double>(p.pitch));
      bindValue(stmt, 8, static_cast<double>(p.yaw));
      bindValue(stmt, 9, p.time);
      bindValue(stmt, 10, owner);
      insertRow(stmt);
    }
  }

  const auto & fmt_reg = formats::registry();

  // Loaded data that no running plugin registered is saved in the format it was loaded in
  auto keyframe_formats = keyframe_formats_;
  keyframe_formats.insert(loaded_keyframe_formats_.begin(), loaded_keyframe_formats_.end());
  auto global_formats = global_formats_;
  global_formats.insert(loaded_global_formats_.begin(), loaded_global_formats_.end());

  // Data in a format this build does not know is held as the bytes it was loaded from
  auto serialize = [&](const std::string & format_name, const std::any & data) {
    auto fit = fmt_reg.find(format_name);
    return fit != fmt_reg.end() ? fit->second->serialize(data) : std::any_cast<std::vector<uint8_t>>(data);
  };

  // Keyframe data blobs
  {
    const Statement statement = prepare(db, "INSERT INTO keyframe_data VALUES(?,?,?)");
    sqlite3_stmt * stmt = statement.get();

    for (const auto & [data_key, format_name] : keyframe_formats) {
      for (size_t i = 0; i < key_list_.size(); i++) {
        auto kit = keyframe_data_.find(key_list_[i]);
        if (kit == keyframe_data_.end()) continue;
        auto dit = kit->second.find(data_key);
        if (dit == kit->second.end()) continue;

        try {
          auto bytes = serialize(format_name, dit->second);
          if (bytes.empty()) continue;

          bindValue(stmt, 1, static_cast<int64_t>(key_list_[i]));
          bindValue(stmt, 2, data_key);
          bindValue(stmt, 3, bytes);
          insertRow(stmt);
        } catch (const std::bad_any_cast & e) {
          // Type contract violation — log and skip
        }
      }
    }
  }

  // Global data blobs
  {
    const Statement statement = prepare(db, "INSERT INTO global_data VALUES(?,?)");
    sqlite3_stmt * stmt = statement.get();

    for (const auto & [data_key, format_name] : global_formats) {
      auto dit = global_data_.find(data_key);
      if (dit == global_data_.end()) continue;

      try {
        auto bytes = serialize(format_name, dit->second);
        if (bytes.empty()) continue;

        bindValue(stmt, 1, data_key);
        bindValue(stmt, 2, bytes);
        insertRow(stmt);
      } catch (const std::bad_any_cast &) {
      }
    }
  }

  // Edges
  {
    const Statement statement = prepare(db, "INSERT INTO edges VALUES(?,?,?)");
    sqlite3_stmt * stmt = statement.get();
    for (const auto & [edge, owners] : edge_owners_) {
      for (const auto & owner : owners) {
        bindValue(stmt, 1, static_cast<int64_t>(edge.first));
        bindValue(stmt, 2, static_cast<int64_t>(edge.second));
        bindValue(stmt, 3, owner);
        insertRow(stmt);
      }
    }
  }

  // Data formats (self-describing)
  {
    const Statement statement = prepare(db, "INSERT INTO data_formats VALUES(?,?,?)");
    sqlite3_stmt * stmt = statement.get();
    for (const auto & [dk, fmt] : keyframe_formats) {
      bindValue(stmt, 1, dk);
      bindValue(stmt, 2, fmt);
      bindValue(stmt, 3, std::string("keyframe"));
      insertRow(stmt);
    }
    for (const auto & [dk, fmt] : global_formats) {
      bindValue(stmt, 1, dk);
      bindValue(stmt, 2, fmt);
      bindValue(stmt, 3, std::string("global"));
      insertRow(stmt);
    }
  }

  execSql(db, "COMMIT;");
}

bool MapManager::loadMap(const std::string & path)
{
  std::lock_guard<std::mutex> lock(mtx_);

  if (!std::filesystem::exists(path)) {
    RCLCPP_ERROR(logger_, "\033[33m[MapManager]\033[0m Map file not found: %s", path.c_str());
    return false;
  }

  sqlite3 * db = nullptr;
  if (sqlite3_open_v2(path.c_str(), &db, SQLITE_OPEN_READONLY, nullptr) != SQLITE_OK) {
    RCLCPP_ERROR(logger_, "\033[33m[MapManager]\033[0m Failed to open map file for reading: %s", path.c_str());
    return false;
  }

  // Clear existing state
  key_poses_3d_->clear();
  key_poses_6d_->clear();
  keyframe_data_.clear();
  key_to_cloud_index_.clear();
  key_list_.clear();
  key_owner_plugin_.clear();
  global_data_.clear();
  loaded_keyframe_formats_.clear();
  loaded_global_formats_.clear();
  adjacency_.clear();
  edge_owners_.clear();

  // Load keyframe poses
  {
    sqlite3_stmt * stmt;
    sqlite3_prepare_v2(
      db,
      "SELECT id, gtsam_key, x, y, z, roll, pitch, yaw, time, owner "
      "FROM keyframes ORDER BY id",
      -1,
      &stmt,
      nullptr);

    while (sqlite3_step(stmt) == SQLITE_ROW) {
      int idx = sqlite3_column_int(stmt, 0);
      auto gtsam_key = static_cast<gtsam::Key>(sqlite3_column_int64(stmt, 1));

      PoseType p;
      p.x = static_cast<float>(sqlite3_column_double(stmt, 2));
      p.y = static_cast<float>(sqlite3_column_double(stmt, 3));
      p.z = static_cast<float>(sqlite3_column_double(stmt, 4));
      p.roll = static_cast<float>(sqlite3_column_double(stmt, 5));
      p.pitch = static_cast<float>(sqlite3_column_double(stmt, 6));
      p.yaw = static_cast<float>(sqlite3_column_double(stmt, 7));
      p.time = sqlite3_column_double(stmt, 8);
      p.intensity = static_cast<float>(idx);

      PointType p3d;
      p3d.x = p.x;
      p3d.y = p.y;
      p3d.z = p.z;
      p3d.intensity = static_cast<float>(idx);

      key_poses_3d_->push_back(p3d);
      key_poses_6d_->push_back(p);
      key_to_cloud_index_[gtsam_key] = idx;
      key_list_.push_back(gtsam_key);

      auto owner_col = sqlite3_column_text(stmt, 9);
      if (owner_col) {
        std::string owner(reinterpret_cast<const char *>(owner_col));
        if (!owner.empty()) key_owner_plugin_[gtsam_key] = owner;
      }
    }
    sqlite3_finalize(stmt);
  }

  // Load data formats
  std::unordered_map<std::string, std::string> loaded_formats;  // data_key → format
  {
    sqlite3_stmt * stmt;
    sqlite3_prepare_v2(db, "SELECT data_key, format, scope FROM data_formats", -1, &stmt, nullptr);
    while (sqlite3_step(stmt) == SQLITE_ROW) {
      std::string dk(reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0)));
      std::string fmt(reinterpret_cast<const char *>(sqlite3_column_text(stmt, 1)));
      std::string scope(reinterpret_cast<const char *>(sqlite3_column_text(stmt, 2)));
      loaded_formats[dk] = fmt;
      (scope == "global" ? loaded_global_formats_ : loaded_keyframe_formats_)[dk] = fmt;
    }
    sqlite3_finalize(stmt);
  }

  const auto & fmt_reg = formats::registry();

  // Load keyframe data blobs
  {
    sqlite3_stmt * stmt;
    sqlite3_prepare_v2(db, "SELECT gtsam_key, data_key, data FROM keyframe_data", -1, &stmt, nullptr);

    while (sqlite3_step(stmt) == SQLITE_ROW) {
      auto gtsam_key = static_cast<gtsam::Key>(sqlite3_column_int64(stmt, 0));
      std::string data_key(reinterpret_cast<const char *>(sqlite3_column_text(stmt, 1)));

      auto fmt_it = loaded_formats.find(data_key);
      if (fmt_it == loaded_formats.end()) continue;
      auto reg_it = fmt_reg.find(fmt_it->second);

      const void * blob = sqlite3_column_blob(stmt, 2);
      int blob_size = sqlite3_column_bytes(stmt, 2);
      if (!blob || blob_size <= 0) continue;

      std::vector<uint8_t> bytes(static_cast<const uint8_t *>(blob), static_cast<const uint8_t *>(blob) + blob_size);
      if (reg_it == fmt_reg.end()) {
        keyframe_data_[gtsam_key][data_key] = std::any(std::move(bytes));
        continue;
      }
      try {
        auto data = reg_it->second->deserialize(bytes);
        if (data.has_value()) {
          keyframe_data_[gtsam_key][data_key] = std::move(data);
        }
      } catch (...) {
      }
    }
    sqlite3_finalize(stmt);
  }

  // Load global data
  {
    sqlite3_stmt * stmt;
    sqlite3_prepare_v2(db, "SELECT data_key, data FROM global_data", -1, &stmt, nullptr);

    while (sqlite3_step(stmt) == SQLITE_ROW) {
      std::string data_key(reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0)));

      auto fmt_it = loaded_formats.find(data_key);
      if (fmt_it == loaded_formats.end()) continue;
      auto reg_it = fmt_reg.find(fmt_it->second);

      const void * blob = sqlite3_column_blob(stmt, 1);
      int blob_size = sqlite3_column_bytes(stmt, 1);
      if (!blob || blob_size <= 0) continue;

      std::vector<uint8_t> bytes(static_cast<const uint8_t *>(blob), static_cast<const uint8_t *>(blob) + blob_size);
      if (reg_it == fmt_reg.end()) {
        global_data_[data_key] = std::any(std::move(bytes));
        continue;
      }
      try {
        auto data = reg_it->second->deserialize(bytes);
        if (data.has_value()) {
          global_data_[data_key] = std::move(data);
        }
      } catch (...) {
      }
    }
    sqlite3_finalize(stmt);
  }

  // Load edges
  size_t num_edges = 0;
  {
    sqlite3_stmt * stmt;
    sqlite3_prepare_v2(db, "SELECT key_a, key_b, owner FROM edges ORDER BY rowid", -1, &stmt, nullptr);

    while (sqlite3_step(stmt) == SQLITE_ROW) {
      auto ka = static_cast<gtsam::Key>(sqlite3_column_int64(stmt, 0));
      auto kb = static_cast<gtsam::Key>(sqlite3_column_int64(stmt, 1));
      auto owner_col = sqlite3_column_text(stmt, 2);
      std::string owner = owner_col ? reinterpret_cast<const char *>(owner_col) : "";

      adjacency_[ka].push_back(kb);
      adjacency_[kb].push_back(ka);
      if (!owner.empty()) {
        edge_owners_[std::make_pair(std::min(ka, kb), std::max(ka, kb))].push_back(owner);
        num_edges++;
      }
    }
    sqlite3_finalize(stmt);
  }

  // Track prior map keys
  prior_map_keys_.clear();
  for (auto k : key_list_) prior_map_keys_.insert(k);

  kdtree_dirty_ = true;
  prior_map_loaded_ = true;

  sqlite3_close(db);
  RCLCPP_INFO(
    logger_,
    "\033[33m[MapManager]\033[0m Loaded map: %s (%zu keyframes, %zu edges)",
    path.c_str(),
    key_list_.size(),
    num_edges);
  return true;
}

bool MapManager::isPriorMapKey(gtsam::Key key) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return prior_map_keys_.count(key) > 0;
}

bool MapManager::hasPriorMap() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return prior_map_loaded_;
}

}  // namespace eidos
