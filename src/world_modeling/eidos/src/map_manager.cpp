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

#include <algorithm>
#include <any>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <map>
#include <memory>
#include <new>
#include <set>
#include <string>
#include <system_error>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "detail/map_manager_internal.hpp"
#include "eidos/map/registry.hpp"

namespace eidos
{

namespace
{

/// addKeyframe() logs the keyframe data memory every this many keyframes.
constexpr std::size_t kReportEveryKeyframes = 250;

/// Move the finished map file tmp_path over path and keep the file it replaces as <path>.bak. On failure
/// the existing map stays, tmp_path is removed, and false is returned (logged).
bool installMapFile(const rclcpp::Logger & logger, const std::string & tmp_path, const std::string & path)
{
  namespace fs = std::filesystem;
  std::error_code ec;

  // Keep the map being replaced as <path>.bak. A hard link keeps the rename below atomic; copy where links
  // are unsupported.
  if (fs::exists(path, ec)) {
    const std::string bak_path = path + ".bak";
    fs::remove(bak_path, ec);
    ec.clear();
    fs::create_hard_link(path, bak_path, ec);
    if (ec) {
      ec.clear();
      fs::copy_file(path, bak_path, fs::copy_options::overwrite_existing, ec);
    }
    if (ec) {
      RCLCPP_ERROR(
        logger,
        "\033[33m[MapManager]\033[0m Failed to back up %s to %s (%s); the existing map is not overwritten",
        path.c_str(),
        bak_path.c_str(),
        ec.message().c_str());
      fs::remove(tmp_path, ec);
      return false;
    }
  }
  ec.clear();

  // Stale WAL/SHM files from older saves would otherwise be replayed onto the new file.
  fs::remove(path + "-wal", ec);
  fs::remove(path + "-shm", ec);
  fs::rename(tmp_path, path, ec);
  if (ec) {
    RCLCPP_ERROR(
      logger,
      "\033[33m[MapManager]\033[0m Failed to move %s to %s: %s",
      tmp_path.c_str(),
      path.c_str(),
      ec.message().c_str());
    fs::remove(tmp_path, ec);
    return false;
  }
  return true;
}

}  // namespace

MapManager::MapManager()
{
  key_poses_3d_ = pcl::make_shared<pcl::PointCloud<PointType>>();
  key_poses_6d_ = pcl::make_shared<pcl::PointCloud<PoseType>>();
  kdtree_ = pcl::make_shared<pcl::KdTreeFLANN<PointType>>();
}

MapManager::~MapManager()
{
  {
    std::lock_guard<std::mutex> lock(mtx_);
    stop_spill_ = true;
  }
  spill_cv_.notify_all();
  if (spill_thread_.joinable()) spill_thread_.join();
}

// ==========================================================================
// Format registration
// ==========================================================================

void MapManager::registerKeyframeFormat(const std::string & data_key, const std::string & format)
{
  std::lock_guard<std::mutex> lock(mtx_);
  keyframe_formats_[data_key] = format;
}

void MapManager::registerGlobalFormat(const std::string & data_key, const std::string & format)
{
  std::lock_guard<std::mutex> lock(mtx_);
  global_formats_[data_key] = format;
}

// ==========================================================================
// Keyframe pose management (unchanged from v1)
// ==========================================================================

bool MapManager::addKeyframe(gtsam::Key gtsam_key, const PoseType & pose, const std::string & owner)
{
  std::lock_guard<std::mutex> lock(mtx_);
  return addKeyframeLocked(gtsam_key, pose, owner);
}

bool MapManager::addKeyframeLocked(gtsam::Key gtsam_key, const PoseType & pose, const std::string & owner)
{
  if (owner.empty()) {
    RCLCPP_ERROR(logger_, "\033[33m[MapManager]\033[0m addKeyframe called with empty owner for key %lu", gtsam_key);
    return false;
  }
  auto existing = key_to_cloud_index_.find(gtsam_key);
  if (existing != key_to_cloud_index_.end()) {
    // A reused key. Replace the keyframe in place, so that key_list_ stays unique: a duplicate would fail
    // the save on the UNIQUE gtsam_key column.
    const int idx = existing->second;
    PoseType pose_6d = pose;
    pose_6d.intensity = static_cast<float>(idx);
    key_poses_6d_->points[idx] = pose_6d;
    key_poses_3d_->points[idx].x = pose.x;
    key_poses_3d_->points[idx].y = pose.y;
    key_poses_3d_->points[idx].z = pose.z;
    key_owner_plugin_[gtsam_key] = owner;
    const bool was_prior = prior_map_keys_.erase(gtsam_key) > 0;
    kdtree_dirty_ = true;
    if (logThisOne(++duplicate_keyframes_)) {
      RCLCPP_ERROR(
        logger_,
        "\033[33m[MapManager]\033[0m addKeyframe: key %s is already stored (index %d%s); replaced it in place "
        "(%zu such collisions so far). State keys must not be reused across sessions.",
        gtsam::DefaultKeyFormatter(gtsam_key).c_str(),
        idx,
        was_prior ? ", prior map" : "",
        duplicate_keyframes_);
    }
    return false;
  }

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

  if (++keyframes_since_report_ >= kReportEveryKeyframes) {
    keyframes_since_report_ = 0;
    const std::size_t n = key_list_.size();
    RCLCPP_INFO(
      logger_,
      "\033[33m[MapManager]\033[0m %zu keyframes; keyframe data in memory %.0f MB (%.2f MB per keyframe), "
      "memory budget %.0f MB (0 = unlimited), %lu entries evicted, %lu read back from disk",
      n,
      toMb(resident_bytes_),
      toMb(resident_bytes_) / static_cast<double>(n),
      toMb(budget_bytes_),
      static_cast<unsigned long>(evictions_),  // NOLINT(runtime/int)
      static_cast<unsigned long>(disk_reads_));  // NOLINT(runtime/int)
  }
  return true;
}

std::string MapManager::getOwnerPlugin(gtsam::Key gtsam_key) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto it = key_owner_plugin_.find(gtsam_key);
  return (it != key_owner_plugin_.end()) ? it->second : "";
}

void MapManager::applyOptimization(
  const gtsam::NonlinearFactorGraph & new_factors,
  const std::vector<std::string> & factor_owners,
  const gtsam::Values & optimized,
  const std::vector<NewKeyframe> & keyframes)
{
  std::lock_guard<std::mutex> lock(mtx_);
  addEdgesLocked(new_factors, factor_owners);
  updatePosesLocked(optimized);
  for (const auto & kf : keyframes) addKeyframeLocked(kf.key, kf.pose, kf.owner);
}

void MapManager::updatePosesLocked(const gtsam::Values & optimized)
{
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
  return kdTreeLocked();
}

pcl::KdTreeFLANN<PointType>::Ptr MapManager::kdTreeLocked() const
{
  if (kdtree_dirty_) {
    // A new tree over a copy of the positions: trees handed out earlier stay valid while other threads
    // search them.
    auto tree = pcl::make_shared<pcl::KdTreeFLANN<PointType>>();
    if (!key_poses_3d_->empty()) tree->setInputCloud(pcl::make_shared<pcl::PointCloud<PointType>>(*key_poses_3d_));
    kdtree_ = tree;
    kdtree_dirty_ = false;
  }
  return kdtree_;
}

std::uint64_t MapManager::generation() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return generation_;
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

MapManager::KeyframeSnapshot MapManager::getKeyframeSnapshot(bool with_kdtree) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  KeyframeSnapshot snap;
  snap.keys = key_list_;
  snap.poses_6d = pcl::make_shared<pcl::PointCloud<PoseType>>(*key_poses_6d_);
  const size_t n = std::min(snap.keys.size(), snap.poses_6d->size());
  snap.keys.resize(n);
  snap.poses_6d->resize(n);
  snap.is_prior.resize(n, false);
  if (!prior_map_keys_.empty()) {
    for (size_t i = 0; i < n; i++) snap.is_prior[i] = prior_map_keys_.count(snap.keys[i]) > 0;
  }
  if (with_kdtree) snap.kdtree = kdTreeLocked();
  snap.generation = generation_;
  return snap;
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

bool MapManager::removeGlobal(const std::string & data_key)
{
  std::any removed;  // freed after the lock is released
  std::lock_guard<std::mutex> lock(mtx_);
  auto it = global_data_.find(data_key);
  if (it == global_data_.end()) return false;
  removed = std::move(it->second);
  global_data_.erase(it);
  return true;
}

bool MapManager::hasKeyframeData(gtsam::Key key, const std::string & data_key) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto kf = keyframe_data_.find(key);
  if (kf == keyframe_data_.end()) return false;
  return kf->second.count(data_key) > 0;
}

// ==========================================================================
// Graph adjacency
// ==========================================================================

void MapManager::addEdges(
  const gtsam::NonlinearFactorGraph & new_factors, const std::vector<std::string> & factor_owners)
{
  std::lock_guard<std::mutex> lock(mtx_);
  addEdgesLocked(new_factors, factor_owners);
}

void MapManager::addEdgesLocked(
  const gtsam::NonlinearFactorGraph & new_factors, const std::vector<std::string> & factor_owners)
{
  for (size_t i = 0; i < new_factors.size(); i++) {
    auto factor = new_factors[i];
    if (!factor) continue;
    auto keys = factor->keys();
    std::string owner = (i < factor_owners.size()) ? factor_owners[i] : "";
    for (size_t a = 0; a < keys.size(); a++) {
      for (size_t b = a + 1; b < keys.size(); b++) {
        if (keys[a] == keys[b]) continue;
        auto edge_key = std::make_pair(std::min(keys[a], keys[b]), std::max(keys[a], keys[b]));
        std::string & creator = edge_owners_[edge_key];
        if (creator.empty()) creator = owner;
      }
    }
  }
}

std::string MapManager::getEdgeOwner(gtsam::Key key_a, gtsam::Key key_b) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto edge_key = std::make_pair(std::min(key_a, key_b), std::max(key_a, key_b));
  auto it = edge_owners_.find(edge_key);
  return (it != edge_owners_.end()) ? it->second : "";
}

std::vector<MapManager::Edge> MapManager::getEdges() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  std::vector<Edge> edges;
  edges.reserve(edge_owners_.size());
  for (const auto & [pair, owner] : edge_owners_) edges.push_back({pair.first, pair.second, owner});
  return edges;
}

std::map<gtsam::Key, std::string> MapManager::getKeyOwners() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return key_owner_plugin_;
}

std::vector<gtsam::Key> MapManager::getKeysWithData(const std::string & data_key) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  std::vector<gtsam::Key> keys;
  for (const auto & [key, data] : keyframe_data_) {
    if (data.count(data_key)) keys.push_back(key);
  }
  return keys;
}

// ==========================================================================
// SQLite Persistence
// ==========================================================================

bool MapManager::saveMap(const std::string & path, bool allow_empty)
{
  try {
    return saveMapImpl(path, allow_empty);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "\033[33m[MapManager]\033[0m Failed to save map %s: %s", path.c_str(), e.what());
    return false;
  }
}

bool MapManager::saveMapImpl(const std::string & path, bool allow_empty)
{
  namespace fs = std::filesystem;

  if (path.empty()) {
    RCLCPP_ERROR(logger_, "\033[33m[MapManager]\033[0m Failed to save map: empty path");
    return false;
  }

  // Snapshot under the lock: the stored values are shared_ptrs or small, so copying them is cheap.
  // Serialization and SQLite I/O happen after releasing it, one blob at a time, so that the SLAM step is
  // not blocked and only one serialized blob exists at any moment.
  struct KeyframeRow
  {
    gtsam::Key key;
    std::array<double, 7> pose;  // x, y, z, roll, pitch, yaw, time
    std::string owner;
  };

  struct DataItem
  {
    gtsam::Key key;  // unused for global data
    std::string data_key;
    formats::Format * format;
    std::any value;  // empty: the entry is evicted, read it from file
    std::shared_ptr<BlobFile> file = nullptr;
    std::int64_t rowid = 0;
    formats::Format * file_format = nullptr;
  };

  std::vector<KeyframeRow> keyframes;
  size_t duplicate_keys = 0;
  std::vector<DataItem> keyframe_items;
  std::vector<DataItem> global_items;
  std::map<std::pair<gtsam::Key, gtsam::Key>, std::string> edges;
  std::vector<std::tuple<std::string, std::string, const char *>> data_formats;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    const auto & fmt_reg = formats::registry();

    std::set<gtsam::Key> written;
    for (size_t i = 0; i < key_list_.size() && i < key_poses_6d_->size(); i++) {
      // keyframes.gtsam_key is UNIQUE: one duplicate would roll back the whole save.
      if (!written.insert(key_list_[i]).second) {
        duplicate_keys++;
        continue;
      }
      const auto & p = key_poses_6d_->points[i];
      auto oit = key_owner_plugin_.find(key_list_[i]);
      keyframes.push_back(
        {key_list_[i],
         {p.x, p.y, p.z, p.roll, p.pitch, p.yaw, p.time},
         oit != key_owner_plugin_.end() ? oit->second : ""});
    }

    for (const auto & [data_key, format_name] : keyframe_formats_) {
      auto fit = fmt_reg.find(format_name);
      if (fit == fmt_reg.end()) continue;
      for (auto k : written) {
        auto kit = keyframe_data_.find(k);
        if (kit == keyframe_data_.end()) continue;
        auto dit = kit->second.find(data_key);
        if (dit == kit->second.end()) continue;
        const DataSlot & slot = dit->second;
        if (slot.value.has_value()) {
          keyframe_items.push_back({k, data_key, fit->second.get(), slot.value});
        } else if (slot.file && slot.file_format) {
          keyframe_items.push_back({k, data_key, fit->second.get(), {}, slot.file, slot.rowid, slot.file_format});
        }
      }
    }

    for (const auto & [data_key, format_name] : global_formats_) {
      auto fit = fmt_reg.find(format_name);
      if (fit == fmt_reg.end()) continue;
      auto dit = global_data_.find(data_key);
      if (dit == global_data_.end()) continue;
      global_items.push_back({0, data_key, fit->second.get(), dit->second});
    }

    edges = edge_owners_;

    for (const auto & [dk, fmt] : keyframe_formats_) data_formats.emplace_back(dk, fmt, "keyframe");
    for (const auto & [dk, fmt] : global_formats_) data_formats.emplace_back(dk, fmt, "global");
  }

  if (duplicate_keys > 0) {
    RCLCPP_ERROR(
      logger_, "\033[33m[MapManager]\033[0m Key list holds %zu duplicate keys; saving each key once", duplicate_keys);
  }

  // An empty store (e.g. a save requested too early) must not replace a useful map.
  if (keyframes.empty() && !allow_empty) {
    RCLCPP_ERROR(
      logger_,
      "\033[33m[MapManager]\033[0m Refusing to save a map with 0 keyframes to %s (allow_empty not set)",
      path.c_str());
    return false;
  }

  // Write a fresh database to a temp file, then atomically rename it over the target.
  std::error_code ec;
  auto parent = fs::path(path).parent_path();
  if (!parent.empty()) fs::create_directories(parent, ec);
  const std::string tmp_path = path + ".tmp";
  fs::remove(tmp_path, ec);

  sqlite3 * db = nullptr;
  sqlite3_stmt * stmt = nullptr;
  auto fail = [&](const char * what) {
    RCLCPP_ERROR(
      logger_,
      "\033[33m[MapManager]\033[0m Failed to save map %s: %s (%s)",
      path.c_str(),
      what,
      db ? sqlite3_errmsg(db) : "no db");
    sqlite3_finalize(stmt);
    if (db) {
      sqlite3_exec(db, "ROLLBACK;", nullptr, nullptr, nullptr);
      sqlite3_close(db);
    }
    fs::remove(tmp_path, ec);
    return false;
  };
  auto prepare = [&](const char * sql) {
    sqlite3_finalize(stmt);
    stmt = nullptr;
    return sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) == SQLITE_OK;
  };
  auto step = [&]() {
    int rc = sqlite3_step(stmt);
    sqlite3_reset(stmt);
    return rc == SQLITE_DONE;
  };
  // Serialize one stored value and drop our reference to it. An empty result means: skip the row. An evicted
  // entry is copied from its file and re-encoded only if the format differs. A read error or an exception
  // is recorded in serialize_error and fails the save, so that data is never dropped silently.
  std::string serialize_error;
  auto serialize = [&](DataItem & item) {
    std::vector<uint8_t> bytes;
    try {
      bool encode = true;
      if (!item.value.has_value() && item.file) {
        std::string error;
        if (!item.file->read(item.rowid, bytes, error)) {
          serialize_error = "read " + item.data_key + " from " + item.file->path() + ": " + error;
          encode = false;
        } else if (item.file_format == item.format) {
          encode = false;
        } else {
          item.value = item.file_format->deserialize(bytes);
          bytes.clear();
          if (!item.value.has_value()) {
            RCLCPP_WARN(
              logger_,
              "\033[33m[MapManager]\033[0m Could not decode '%s' to re-encode it, skipped",
              item.data_key.c_str());
            encode = false;
          }
        }
      }
      if (encode) bytes = item.format->serialize(item.value);
    } catch (const std::bad_any_cast &) {
      RCLCPP_WARN(
        logger_, "\033[33m[MapManager]\033[0m Type mismatch serializing '%s', skipped", item.data_key.c_str());
    } catch (const std::exception & e) {
      serialize_error = "serialize " + item.data_key + ": " + e.what();
    }
    item.value.reset();
    item.file.reset();
    return bytes;
  };

  if (sqlite3_open(tmp_path.c_str(), &db) != SQLITE_OK) return fail("open");
  if (!execSql(db, "BEGIN TRANSACTION;")) return fail("begin");
  if (
    !execSql(db, "CREATE TABLE metadata (key TEXT PRIMARY KEY, value TEXT);") ||
    !execSql(
      db,
      "CREATE TABLE keyframes ("
      "id INTEGER PRIMARY KEY, gtsam_key INTEGER UNIQUE, "
      "x REAL, y REAL, z REAL, roll REAL, pitch REAL, yaw REAL, "
      "time REAL, owner TEXT);") ||
    !execSql(
      db,
      "CREATE TABLE keyframe_data ("
      "gtsam_key INTEGER, data_key TEXT, data BLOB, "
      "PRIMARY KEY (gtsam_key, data_key));") ||
    !execSql(db, "CREATE TABLE global_data (data_key TEXT PRIMARY KEY, data BLOB);") ||
    !execSql(
      db,
      "CREATE TABLE edges ("
      "key_a INTEGER, key_b INTEGER, owner TEXT, "
      "PRIMARY KEY (key_a, key_b));") ||
    !execSql(db, "CREATE TABLE data_formats (data_key TEXT PRIMARY KEY, format TEXT, scope TEXT);"))
  {
    return fail("create tables");
  }

  // Metadata
  if (!prepare("INSERT INTO metadata VALUES(?,?)")) return fail("prepare metadata");
  auto insert_metadata = [&](const char * k, const std::string & v) {
    sqlite3_bind_text(stmt, 1, k, -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 2, v.c_str(), -1, SQLITE_TRANSIENT);
    return step();
  };
  if (!insert_metadata("version", "4") || !insert_metadata("num_states", std::to_string(keyframes.size()))) {
    return fail("insert metadata");
  }

  // Keyframe poses
  if (!prepare("INSERT INTO keyframes VALUES(?,?,?,?,?,?,?,?,?,?)")) return fail("prepare keyframes");
  for (size_t i = 0; i < keyframes.size(); i++) {
    const auto & kf = keyframes[i];
    sqlite3_bind_int(stmt, 1, static_cast<int>(i));
    sqlite3_bind_int64(stmt, 2, static_cast<int64_t>(kf.key));
    for (int j = 0; j < 7; j++) sqlite3_bind_double(stmt, 3 + j, kf.pose[j]);
    sqlite3_bind_text(stmt, 10, kf.owner.c_str(), -1, SQLITE_TRANSIENT);
    if (!step()) return fail("insert keyframe");
  }

  // Keyframe data blobs
  if (!prepare("INSERT INTO keyframe_data VALUES(?,?,?)")) return fail("prepare keyframe_data");
  for (auto & item : keyframe_items) {
    auto bytes = serialize(item);
    if (!serialize_error.empty()) return fail(serialize_error.c_str());
    if (bytes.empty()) continue;
    sqlite3_bind_int64(stmt, 1, static_cast<int64_t>(item.key));
    sqlite3_bind_text(stmt, 2, item.data_key.c_str(), -1, SQLITE_TRANSIENT);
    if (sqlite3_bind_blob64(stmt, 3, bytes.data(), bytes.size(), SQLITE_STATIC) != SQLITE_OK || !step()) {
      return fail("insert keyframe_data");
    }
  }

  // Global data blobs
  if (!prepare("INSERT INTO global_data VALUES(?,?)")) return fail("prepare global_data");
  for (auto & item : global_items) {
    auto bytes = serialize(item);
    if (!serialize_error.empty()) return fail(serialize_error.c_str());
    if (bytes.empty()) continue;
    sqlite3_bind_text(stmt, 1, item.data_key.c_str(), -1, SQLITE_TRANSIENT);
    if (sqlite3_bind_blob64(stmt, 2, bytes.data(), bytes.size(), SQLITE_STATIC) != SQLITE_OK || !step()) {
      return fail("insert global_data");
    }
  }

  // Edges
  if (!prepare("INSERT INTO edges VALUES(?,?,?)")) return fail("prepare edges");
  for (const auto & [edge, owner] : edges) {
    sqlite3_bind_int64(stmt, 1, static_cast<int64_t>(edge.first));
    sqlite3_bind_int64(stmt, 2, static_cast<int64_t>(edge.second));
    sqlite3_bind_text(stmt, 3, owner.c_str(), -1, SQLITE_TRANSIENT);
    if (!step()) return fail("insert edge");
  }

  // Data formats (self-describing)
  if (!prepare("INSERT INTO data_formats VALUES(?,?,?)")) return fail("prepare data_formats");
  for (const auto & [dk, fmt, scope] : data_formats) {
    sqlite3_bind_text(stmt, 1, dk.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 2, fmt.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 3, scope, -1, SQLITE_STATIC);
    if (!step()) return fail("insert data_format");
  }

  sqlite3_finalize(stmt);
  stmt = nullptr;
  if (!execSql(db, "COMMIT;")) return fail("commit");
  if (sqlite3_close(db) != SQLITE_OK) {
    db = nullptr;
    return fail("close");
  }
  db = nullptr;

  if (!installMapFile(logger_, tmp_path, path)) return false;

  RCLCPP_INFO(
    logger_,
    "\033[33m[MapManager]\033[0m Saved map: %s (%zu keyframes, %zu edges)",
    path.c_str(),
    keyframes.size(),
    edges.size());
  return true;
}

bool MapManager::loadMap(const std::string & path)
{
  try {
    return loadMapImpl(path);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "\033[33m[MapManager]\033[0m Failed to load map %s: %s", path.c_str(), e.what());
    return false;
  }
}

bool MapManager::loadMapImpl(const std::string & path)
{
  // Everything is read into locals without the lock, and the store is replaced only after the whole file was
  // read and validated. A missing, foreign or corrupt file leaves the current map untouched.
  std::error_code ec;
  if (!std::filesystem::exists(path, ec)) {
    const std::string reason = ec ? ec.message() : "no such file";
    RCLCPP_ERROR(logger_, "\033[33m[MapManager]\033[0m Map file not found: %s (%s)", path.c_str(), reason.c_str());
    return false;
  }

  sqlite3 * raw_db = nullptr;
  int rc = sqlite3_open_v2(path.c_str(), &raw_db, SQLITE_OPEN_READONLY, nullptr);
  std::unique_ptr<sqlite3, decltype(&sqlite3_close)> db(raw_db, &sqlite3_close);  // close even on failure
  if (rc != SQLITE_OK) {
    RCLCPP_ERROR(
      logger_,
      "\033[33m[MapManager]\033[0m Failed to open map file for reading: %s (%s)",
      path.c_str(),
      raw_db ? sqlite3_errmsg(raw_db) : sqlite3_errstr(rc));
    return false;
  }

  auto fail = [&](const char * what) {
    RCLCPP_ERROR(
      logger_,
      "\033[33m[MapManager]\033[0m Failed to load map %s: %s (%s); the current map is kept",
      path.c_str(),
      what,
      sqlite3_errmsg(db.get()));
    return false;
  };
  using StmtPtr = std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)>;
  auto prepare = [&](const char * sql) {
    sqlite3_stmt * raw = nullptr;
    if (sqlite3_prepare_v2(db.get(), sql, -1, &raw, nullptr) != SQLITE_OK) {
      sqlite3_finalize(raw);
      raw = nullptr;
    }
    return StmtPtr(raw, &sqlite3_finalize);
  };
  auto text = [](sqlite3_stmt * stmt, int col) {
    auto t = sqlite3_column_text(stmt, col);
    return t ? std::string(reinterpret_cast<const char *>(t)) : std::string();
  };

  std::string version;
  long long num_states = -1;  // NOLINT(runtime/int)
  {
    auto stmt = prepare("SELECT key, value FROM metadata");
    if (!stmt) return fail("read metadata");
    while ((rc = sqlite3_step(stmt.get())) == SQLITE_ROW) {
      const std::string key = text(stmt.get(), 0);
      if (key == "version") version = text(stmt.get(), 1);
      if (key == "num_states") num_states = std::strtoll(text(stmt.get(), 1).c_str(), nullptr, 10);
    }
    if (rc != SQLITE_DONE) return fail("read metadata");
  }
  if (version != "4") {
    RCLCPP_ERROR(
      logger_,
      "\033[33m[MapManager]\033[0m Failed to load map %s: map version '%s', expected '4'; the current map is kept",
      path.c_str(),
      version.c_str());
    return false;
  }

  // The row rank (ORDER BY id) is the cloud index, so indices are 0..N-1 whatever ids the file holds.
  auto key_poses_3d = pcl::make_shared<pcl::PointCloud<PointType>>();
  auto key_poses_6d = pcl::make_shared<pcl::PointCloud<PoseType>>();
  std::map<gtsam::Key, int> key_to_cloud_index;
  std::vector<gtsam::Key> key_list;
  std::map<gtsam::Key, std::string> key_owner_plugin;
  {
    auto stmt = prepare(
      "SELECT id, gtsam_key, x, y, z, roll, pitch, yaw, time, owner "
      "FROM keyframes ORDER BY id");
    if (!stmt) return fail("read keyframes");

    while ((rc = sqlite3_step(stmt.get())) == SQLITE_ROW) {
      const int idx = static_cast<int>(key_list.size());
      auto gtsam_key = static_cast<gtsam::Key>(sqlite3_column_int64(stmt.get(), 1));
      if (!key_to_cloud_index.emplace(gtsam_key, idx).second) {
        RCLCPP_ERROR(
          logger_,
          "\033[33m[MapManager]\033[0m Failed to load map %s: duplicate keyframe key %lu; the current map is kept",
          path.c_str(),
          static_cast<unsigned long>(gtsam_key));  // NOLINT(runtime/int)
        return false;
      }

      PoseType p;
      p.x = static_cast<float>(sqlite3_column_double(stmt.get(), 2));
      p.y = static_cast<float>(sqlite3_column_double(stmt.get(), 3));
      p.z = static_cast<float>(sqlite3_column_double(stmt.get(), 4));
      p.roll = static_cast<float>(sqlite3_column_double(stmt.get(), 5));
      p.pitch = static_cast<float>(sqlite3_column_double(stmt.get(), 6));
      p.yaw = static_cast<float>(sqlite3_column_double(stmt.get(), 7));
      p.time = sqlite3_column_double(stmt.get(), 8);
      p.intensity = static_cast<float>(idx);

      PointType p3d;
      p3d.x = p.x;
      p3d.y = p.y;
      p3d.z = p.z;
      p3d.intensity = static_cast<float>(idx);

      key_poses_3d->push_back(p3d);
      key_poses_6d->push_back(p);
      key_list.push_back(gtsam_key);

      std::string owner = text(stmt.get(), 9);
      if (!owner.empty()) key_owner_plugin[gtsam_key] = owner;
    }
    if (rc != SQLITE_DONE) return fail("read keyframes");
  }
  if (num_states >= 0 && static_cast<size_t>(num_states) != key_list.size()) {
    RCLCPP_ERROR(
      logger_,
      "\033[33m[MapManager]\033[0m Failed to load map %s: metadata num_states=%lld but %zu keyframes; "
      "the current map is kept",
      path.c_str(),
      num_states,
      key_list.size());
    return false;
  }
  // A map without keyframes is never a usable prior map; loading it would only wipe the current store.
  if (key_list.empty()) {
    RCLCPP_ERROR(
      logger_,
      "\033[33m[MapManager]\033[0m Failed to load map %s: map has no keyframes; the current map is kept",
      path.c_str());
    return false;
  }

  // Load data formats
  std::unordered_map<std::string, std::string> loaded_formats;  // data_key → format
  std::unordered_map<std::string, std::string> loaded_scopes;  // data_key → scope
  {
    auto stmt = prepare("SELECT data_key, format, scope FROM data_formats");
    if (!stmt) return fail("read data_formats");
    while ((rc = sqlite3_step(stmt.get())) == SQLITE_ROW) {
      std::string dk = text(stmt.get(), 0);
      if (dk.empty()) continue;
      loaded_formats[dk] = text(stmt.get(), 1);
      loaded_scopes[dk] = text(stmt.get(), 2);
    }
    if (rc != SQLITE_DONE) return fail("read data_formats");
  }

  const auto & fmt_reg = formats::registry();
  // Entries that could not be decoded, per (data_key, reason), reported once after the load.
  std::map<std::pair<std::string, std::string>, size_t> skipped;
  // Format the file records for a data key; null (and counted as skipped) if unusable.
  auto format_of = [&](const std::string & data_key) -> formats::Format * {
    auto fmt_it = loaded_formats.find(data_key);
    if (fmt_it == loaded_formats.end()) {
      skipped[{data_key, "no data_formats row"}]++;
      return nullptr;
    }
    auto reg_it = fmt_reg.find(fmt_it->second);
    if (reg_it == fmt_reg.end()) {
      skipped[{data_key, "format '" + fmt_it->second + "' not in registry"}]++;
      return nullptr;
    }
    return reg_it->second.get();
  };
  auto decode = [&](const std::string & data_key, formats::Format * format, const void * blob, int blob_size) {
    if (!blob || blob_size <= 0) {
      skipped[{data_key, "empty blob"}]++;
      return std::any{};
    }
    std::vector<uint8_t> bytes(static_cast<const uint8_t *>(blob), static_cast<const uint8_t *>(blob) + blob_size);
    std::any data;
    try {
      data = format->deserialize(bytes);
    } catch (const std::bad_alloc &) {
      throw;
    } catch (...) {
      data.reset();
    }
    if (!data.has_value()) skipped[{data_key, "decode failed"}]++;
    return data;
  };

  // With a memory budget, entries of kMinEvictBytes or more are not read now: they keep their row in this
  // file, which stays open, and retrieve() reads them on first use.
  bool lazy = false;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    lazy = budget_bytes_ > 0;
  }
  SlotMap keyframe_data;
  std::vector<DataSlot *> lazy_slots;  // get the file once the whole map was read
  {
    StmtPtr stmt(nullptr, &sqlite3_finalize);
    if (lazy) {
      const std::string sql = "SELECT gtsam_key, data_key, CASE WHEN length(data) < " + std::to_string(kMinEvictBytes) +
                              " THEN data END, length(data), rowid FROM keyframe_data";
      stmt = prepare(sql.c_str());
      if (!stmt) {
        RCLCPP_WARN(
          logger_,
          "\033[33m[MapManager]\033[0m Map %s: keyframe_data rows cannot be addressed (%s); loading it eagerly",
          path.c_str(),
          sqlite3_errmsg(db.get()));
        lazy = false;
      }
    }
    if (!lazy) stmt = prepare("SELECT gtsam_key, data_key, data FROM keyframe_data");
    if (!stmt) return fail("read keyframe_data");
    while ((rc = sqlite3_step(stmt.get())) == SQLITE_ROW) {
      auto gtsam_key = static_cast<gtsam::Key>(sqlite3_column_int64(stmt.get(), 0));
      std::string data_key = text(stmt.get(), 1);
      formats::Format * format = format_of(data_key);
      if (!format) continue;
      DataSlot slot;
      if (lazy && sqlite3_column_type(stmt.get(), 2) == SQLITE_NULL) {
        if (sqlite3_column_int64(stmt.get(), 3) <= 0) {  // NULL data
          skipped[{data_key, "empty blob"}]++;
          continue;
        }
        slot.rowid = sqlite3_column_int64(stmt.get(), 4);
        slot.file_format = format;
      } else {
        slot.value = decode(data_key, format, sqlite3_column_blob(stmt.get(), 2), sqlite3_column_bytes(stmt.get(), 2));
        if (!slot.value.has_value()) continue;
        slot.bytes = format->memoryBytes(slot.value);
      }
      slot.key = gtsam_key;
      slot.data_key = data_key;
      slot.revision = next_revision_++;
      DataSlot & stored = keyframe_data[gtsam_key][data_key] = std::move(slot);
      if (!stored.value.has_value()) lazy_slots.push_back(&stored);
    }
    if (rc != SQLITE_DONE) return fail("read keyframe_data");
  }

  // Load global data
  std::unordered_map<std::string, std::any> global_data;
  {
    auto stmt = prepare("SELECT data_key, data FROM global_data");
    if (!stmt) return fail("read global_data");
    while ((rc = sqlite3_step(stmt.get())) == SQLITE_ROW) {
      std::string data_key = text(stmt.get(), 0);
      formats::Format * format = format_of(data_key);
      if (!format) continue;
      auto data = decode(data_key, format, sqlite3_column_blob(stmt.get(), 1), sqlite3_column_bytes(stmt.get(), 1));
      if (data.has_value()) global_data[data_key] = std::move(data);
    }
    if (rc != SQLITE_DONE) return fail("read global_data");
  }

  // Load edges
  std::map<std::pair<gtsam::Key, gtsam::Key>, std::string> edges;
  {
    auto stmt = prepare("SELECT key_a, key_b, owner FROM edges");
    if (!stmt) return fail("read edges");
    while ((rc = sqlite3_step(stmt.get())) == SQLITE_ROW) {
      auto ka = static_cast<gtsam::Key>(sqlite3_column_int64(stmt.get(), 0));
      auto kb = static_cast<gtsam::Key>(sqlite3_column_int64(stmt.get(), 1));
      std::string owner = text(stmt.get(), 2);

      if (ka == kb) continue;
      edges.try_emplace(std::make_pair(std::min(ka, kb), std::max(ka, kb)), owner);
    }
    if (rc != SQLITE_DONE) return fail("read edges");
  }
  // Lazily loaded entries keep the (read-only) connection for retrieve().
  const size_t num_lazy = lazy_slots.size();
  if (!lazy_slots.empty()) {
    auto map_file = std::make_shared<BlobFile>(db.release(), path, "keyframe_data", false);
    for (DataSlot * slot : lazy_slots) slot->file = map_file;
  }
  db.reset();

  for (const auto & [what, count] : skipped) {
    RCLCPP_WARN(
      logger_,
      "\033[33m[MapManager]\033[0m Map %s: skipped %zu '%s' entries (%s)",
      path.c_str(),
      count,
      what.first.c_str(),
      what.second.c_str());
  }

  // Replace the store. Swapping leaves the old contents in the locals, which are freed after the lock is
  // released.
  const size_t num_keyframes = key_list.size();
  const size_t num_edges = edges.size();
  std::vector<std::string> carried_keys, format_conflicts;
  std::shared_ptr<BlobFile> old_spill_file;  // freed after the lock
  {
    std::lock_guard<std::mutex> lock(mtx_);

    // Adopt the file's formats for data keys that no plugin registered, so that a later save writes their
    // data back instead of dropping it.
    for (const auto & [dk, fmt] : loaded_formats) {
      if (!fmt_reg.count(fmt)) continue;  // never decoded, reported above
      const std::string & scope = loaded_scopes[dk];
      if (scope != "keyframe" && scope != "global") continue;
      auto kit = keyframe_formats_.find(dk);
      auto git = global_formats_.find(dk);
      if (kit != keyframe_formats_.end() || git != global_formats_.end()) {
        const std::string & registered = (kit != keyframe_formats_.end()) ? kit->second : git->second;
        const bool same_scope = (scope == "global") == (git != global_formats_.end());
        if (registered != fmt || !same_scope) format_conflicts.push_back(dk + " (" + scope + " " + fmt + ")");
        continue;
      }
      (scope == "global" ? global_formats_ : keyframe_formats_)[dk] = fmt;
      carried_keys.push_back(dk);
    }

    std::swap(key_poses_3d_, key_poses_3d);
    std::swap(key_poses_6d_, key_poses_6d);
    std::swap(key_to_cloud_index_, key_to_cloud_index);
    std::swap(key_list_, key_list);
    std::swap(key_owner_plugin_, key_owner_plugin);
    std::swap(keyframe_data_, keyframe_data);
    std::swap(global_data_, global_data);
    std::swap(edge_owners_, edges);
    relinkAllLocked();
    spill_queue_.clear();
    old_spill_file = detachSpillLocked();

    prior_map_keys_ = std::set<gtsam::Key>(key_list_.begin(), key_list_.end());
    prior_global_data_ = global_data_;

    kdtree_dirty_ = true;
    prior_map_loaded_ = true;
    generation_++;
  }

  for (const auto & dk : carried_keys) {
    RCLCPP_INFO(
      logger_,
      "\033[33m[MapManager]\033[0m Map data '%s' has no plugin in this session; it is kept and re-saved as loaded",
      dk.c_str());
  }
  for (const auto & dk : format_conflicts) {
    RCLCPP_WARN(
      logger_,
      "\033[33m[MapManager]\033[0m Map data %s differs from the registered format; the registered one is used",
      dk.c_str());
  }
  RCLCPP_INFO(
    logger_,
    "\033[33m[MapManager]\033[0m Loaded map: %s (%zu keyframes, %zu edges, %zu keyframe data entries read on demand)",
    path.c_str(),
    num_keyframes,
    num_edges,
    num_lazy);
  return true;
}

void MapManager::reset()
{
  // Swap the contents out so they are freed after the lock is released.
  auto key_poses_3d = pcl::make_shared<pcl::PointCloud<PointType>>();
  auto key_poses_6d = pcl::make_shared<pcl::PointCloud<PoseType>>();
  std::map<gtsam::Key, int> key_to_cloud_index;
  std::vector<gtsam::Key> key_list;
  std::map<gtsam::Key, std::string> key_owner_plugin;
  SlotMap keyframe_data;
  std::unordered_map<std::string, std::any> global_data;
  std::map<std::pair<gtsam::Key, gtsam::Key>, std::string> edges;
  std::set<gtsam::Key> prior_map_keys;
  std::unordered_map<std::string, std::any> prior_global_data;
  std::shared_ptr<BlobFile> spill_file;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    std::swap(key_poses_3d_, key_poses_3d);
    std::swap(key_poses_6d_, key_poses_6d);
    std::swap(key_to_cloud_index_, key_to_cloud_index);
    std::swap(key_list_, key_list);
    std::swap(key_owner_plugin_, key_owner_plugin);
    std::swap(keyframe_data_, keyframe_data);
    std::swap(global_data_, global_data);
    std::swap(edge_owners_, edges);
    std::swap(prior_map_keys_, prior_map_keys);
    std::swap(prior_global_data_, prior_global_data);
    relinkAllLocked();
    spill_queue_.clear();
    spill_file = detachSpillLocked();
    prior_map_loaded_ = false;
    kdtree_dirty_ = true;
    generation_++;
  }
}

size_t MapManager::clearSession()
{
  // Everything removed is moved into these locals and freed after the lock is released.
  std::vector<std::unordered_map<std::string, DataSlot>> dropped_data;
  std::unordered_map<std::string, std::any> dropped_global;
  std::shared_ptr<BlobFile> dropped_spill_file;
  pcl::PointCloud<PointType>::Ptr dropped_poses_3d;
  pcl::PointCloud<PoseType>::Ptr dropped_poses_6d;
  size_t removed_keyframes = 0;
  size_t removed_edges = 0;
  size_t kept_keyframes = 0;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    auto is_prior = [&](gtsam::Key k) { return prior_map_keys_.count(k) > 0; };

    // Keyframes: keep the prior-map ones in their order and re-index them 0..N-1.
    const size_t n = std::min({key_list_.size(), key_poses_3d_->size(), key_poses_6d_->size()});
    for (size_t i = 0; i < key_list_.size(); i++) {
      if (i >= n || !is_prior(key_list_[i])) removed_keyframes++;
    }
    if (removed_keyframes > 0) {
      auto poses_3d = pcl::make_shared<pcl::PointCloud<PointType>>();
      auto poses_6d = pcl::make_shared<pcl::PointCloud<PoseType>>();
      std::vector<gtsam::Key> key_list;
      std::map<gtsam::Key, int> key_to_cloud_index;
      for (size_t i = 0; i < n; i++) {
        const gtsam::Key k = key_list_[i];
        if (!is_prior(k)) continue;
        const int idx = static_cast<int>(key_list.size());
        PointType p3 = key_poses_3d_->points[i];
        PoseType p6 = key_poses_6d_->points[i];
        p3.intensity = static_cast<float>(idx);
        p6.intensity = static_cast<float>(idx);
        poses_3d->push_back(p3);
        poses_6d->push_back(p6);
        key_list.push_back(k);
        key_to_cloud_index[k] = idx;
      }
      for (auto it = key_owner_plugin_.begin(); it != key_owner_plugin_.end();) {
        it = is_prior(it->first) ? std::next(it) : key_owner_plugin_.erase(it);
      }
      dropped_poses_3d = key_poses_3d_;
      dropped_poses_6d = key_poses_6d_;
      key_poses_3d_ = poses_3d;
      key_poses_6d_ = poses_6d;
      key_list_ = std::move(key_list);
      key_to_cloud_index_ = std::move(key_to_cloud_index);
      kdtree_dirty_ = true;
    }
    kept_keyframes = key_list_.size();

    // Keyframe data of removed keyframes and of keys that never became keyframes.
    for (auto it = keyframe_data_.begin(); it != keyframe_data_.end();) {
      if (is_prior(it->first)) {
        ++it;
        continue;
      }
      for (auto & [data_key, slot] : it->second) unlinkLocked(slot);
      dropped_data.push_back(std::move(it->second));
      it = keyframe_data_.erase(it);
    }
    // New session data goes to a new spill file; the old one is deleted once nothing uses it.
    if (!dropped_data.empty()) dropped_spill_file = detachSpillLocked();

    // Edges with a removed end.
    for (auto it = edge_owners_.begin(); it != edge_owners_.end();) {
      if (is_prior(it->first.first) && is_prior(it->first.second)) {
        ++it;
        continue;
      }
      removed_edges++;
      it = edge_owners_.erase(it);
    }

    // Global data as the prior map held it (nothing without one).
    std::swap(global_data_, dropped_global);
    global_data_ = prior_global_data_;

    if (removed_keyframes > 0 || !dropped_data.empty() || removed_edges > 0) generation_++;
  }

  if (removed_keyframes > 0 || !dropped_data.empty() || removed_edges > 0) {
    RCLCPP_INFO(
      logger_,
      "\033[33m[MapManager]\033[0m Cleared the session: removed %zu keyframes, data of %zu keys and %zu edges; "
      "%zu prior-map keyframes kept",
      removed_keyframes,
      dropped_data.size(),
      removed_edges,
      kept_keyframes);
  }
  return removed_keyframes;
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
