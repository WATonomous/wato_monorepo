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

#include <gtsam/inference/Key.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <any>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "eidos/utils/types.hpp"

namespace eidos
{

namespace formats
{
class Format;
}  // namespace formats

/**
 * @brief Centralized keyframe pose + data store with SQLite persistence.
 *
 * By default all data lives in memory as std::any.
 * Persistence uses a single SQLite .map file. Plugins register their
 * data formats via registerKeyframeFormat/registerGlobalFormat — the
 * shared format registry handles serialization.
 *
 * The .map file is self-describing: a data_formats table records which
 * format handler each data_key uses, so a reader only needs the shared
 * format registry (linked via eidos_core) — not any plugin-specific code.
 *
 * With a memory budget (setMemoryBudget()) large keyframe data is also kept on disk, and only the recently
 * used entries stay in memory.
 */
class MapManager
{
public:
  /// @brief Construct the MapManager with empty keyframe and data stores.
  MapManager();

  /// @brief Stops the spill thread and deletes the spill file.
  ~MapManager();

  MapManager(const MapManager &) = delete;
  MapManager & operator=(const MapManager &) = delete;

  /// @brief Configure the MapManager with a logger for diagnostics.
  /// @param logger ROS logger from the parent node.
  void configure(rclcpp::Logger logger)
  {
    logger_ = logger;
  }

  // ---- Format registration ----

  /**
   * @brief Register a keyframe data format for persistence.
   *
   * Type contract: the std::any stored via store() for this data_key
   * must contain the C++ type that the named format expects. E.g. "pcl_pcd_binary"
   * expects pcl::PointCloud<PointType>::Ptr. A mismatch causes bad_any_cast at save time.
   *
   * @param data_key  Key used in store (e.g. "liso_factor/cloud").
   * @param format    Format name from the shared registry (e.g. "pcl_pcd_binary").
   */
  void registerKeyframeFormat(const std::string & data_key, const std::string & format);

  /**
   * @brief Register a global data format for persistence.
   *
   * Same type contract as registerKeyframeFormat: the std::any stored via
   * storeGlobal() for this data_key must match the C++ type expected by the
   * named format.
   * @param data_key Key used in storeGlobal (e.g. "global_map/cloud").
   * @param format   Format name from the shared registry.
   */
  void registerGlobalFormat(const std::string & data_key, const std::string & format);

  // ---- Keyframe pose management ----

  /**
   * @brief Add a new keyframe with its 6-DOF pose.
   *
   * Keys must be unique. If the key is already stored, that keyframe's pose and owner are replaced in place,
   * it stops being a prior-map key, and an error is logged. Its data and edges stay, because plugins store
   * the data of a new keyframe before the keyframe is added.
   * @param gtsam_key The GTSAM key identifying this keyframe.
   * @param pose      The 6-DOF pose (PointXYZIRPYT) for the keyframe.
   * @param owner     Name of the plugin that created this keyframe. Must not be empty.
   * @return True if a new keyframe was appended.
   */
  bool addKeyframe(gtsam::Key gtsam_key, const PoseType & pose, const std::string & owner);

  /**
   * @brief Get the name of the plugin that created a given keyframe.
   * @param gtsam_key The GTSAM key to look up.
   * @return The owner plugin name, or an empty string if not found.
   */
  std::string getOwnerPlugin(gtsam::Key gtsam_key) const;

  /// @brief A keyframe that applyOptimization() adds (arguments of addKeyframe()).
  struct NewKeyframe
  {
    gtsam::Key key;
    PoseType pose;
    std::string owner;
  };

  /**
   * @brief Apply one optimization: add the new factors' edges, move all keyframes to their optimized poses,
   *        and add the new keyframes.
   *
   * All under one lock, so that a save running meanwhile sees the store before or after it.
   * @param new_factors   Factors that entered the graph.
   * @param factor_owners Plugin that owns each factor.
   * @param optimized     All optimized values.
   * @param keyframes     The states the optimization added.
   */
  void applyOptimization(
    const gtsam::NonlinearFactorGraph & new_factors,
    const std::vector<std::string> & factor_owners,
    const gtsam::Values & optimized,
    const std::vector<NewKeyframe> & keyframes);

  /// @brief Get the 3D keyframe positions (XYZ only).
  /// @return Copy of the 3D key poses point cloud.
  pcl::PointCloud<PointType>::Ptr getKeyPoses3D() const;

  /// @brief Get the full 6-DOF keyframe poses (XYZ + RPY + time).
  /// @return Copy of the 6D key poses point cloud.
  pcl::PointCloud<PoseType>::Ptr getKeyPoses6D() const;

  /**
   * @brief Get a KD-tree built over the 3D keyframe positions.
   *
   * A tree returned earlier is never modified. Its indices are cloud indices at build time; use
   * getKeyframeSnapshot(true) to get it together with the keys and poses it indexes.
   */
  pcl::KdTreeFLANN<PointType>::Ptr getKdTree();

  /// @brief Get the total number of keyframes stored.
  /// @return Number of keyframes.
  int numKeyframes() const;

  /// @brief Get an ordered list of all GTSAM keys in insertion order.
  /// @return Vector of GTSAM keys.
  std::vector<gtsam::Key> getKeyList() const;

  /// @brief Keyframe keys and poses copied under one lock, so their indices agree.
  struct KeyframeSnapshot
  {
    std::vector<gtsam::Key> keys;  ///< keys[i] has cloud index i.
    pcl::PointCloud<PoseType>::Ptr poses_6d;  ///< poses_6d->points[i] is the pose of keys[i].
    /// KD-tree whose point i is keys[i] (null unless requested). Never modified later.
    pcl::KdTreeFLANN<PointType>::Ptr kdtree;
    std::vector<bool> is_prior;  ///< is_prior[i]: keys[i] is a prior-map key (isPriorMapKey()).
    std::uint64_t generation = 0;  ///< generation() when the snapshot was taken.
  };

  /**
   * @brief Copy of keys, poses and prior-map flags from one consistent state of the store.
   *
   * Do not mix its indices with those of another snapshot: loadMap(), reset() and clearSession() re-index
   * the keyframes (compare generation).
   * @param with_kdtree Also return the KD-tree over the same poses.
   */
  KeyframeSnapshot getKeyframeSnapshot(bool with_kdtree = false) const;

  /**
   * @brief Counter that changes whenever keyframes are removed or re-indexed (loadMap(), reset(),
   *        clearSession()); cloud indices, KD-trees and key lists obtained before are then invalid.
   */
  std::uint64_t generation() const;

  /**
   * @brief Map a GTSAM key to its index in the point cloud arrays.
   * @param gtsam_key The GTSAM key to look up.
   * @return The zero-based cloud index.
   */
  int getCloudIndex(gtsam::Key gtsam_key) const;

  /**
   * @brief Map a point cloud index back to its GTSAM key.
   * @param cloud_index The zero-based index in the point cloud.
   * @return The corresponding GTSAM key.
   */
  gtsam::Key getKeyFromCloudIndex(int cloud_index) const;

  // ---- Typed data storage (runtime, in-memory) ----
  // std::any is internal — plugins use store<T>() / retrieve<T>().

  /**
   * @brief Store typed keyframe data. T is wrapped in std::any internally.
   * @tparam T The data type to store.
   * @param key      The GTSAM key identifying the keyframe.
   * @param data_key A string key identifying the data slot (e.g. "liso_factor/cloud").
   * @param value    The value to store (moved into internal storage).
   * @note Thread-safe: acquires internal mutex.
   * @note Do not modify a stored object (e.g. the cloud behind a stored Ptr) afterwards: saveMap() and the
   *       spill thread serialize it without holding the lock. Store a new one instead.
   */
  template <typename T>
  void store(gtsam::Key key, const std::string & data_key, T value)
  {
    storeData(key, data_key, std::any(std::move(value)));
  }

  /**
   * @brief Retrieve typed keyframe data.
   *
   * With a memory budget an evicted entry is read back from disk, which can take milliseconds.
   * @tparam T The expected data type.
   * @param key      The GTSAM key identifying the keyframe.
   * @param data_key A string key identifying the data slot.
   * @return The stored value, or std::nullopt if it is missing, has another type, or could not be read back.
   * @note Thread-safe: acquires internal mutex.
   */
  template <typename T>
  std::optional<T> retrieve(gtsam::Key key, const std::string & data_key) const
  {
    std::any value = fetchData(key, data_key);
    if (!value.has_value()) return std::nullopt;
    try {
      return std::any_cast<T>(std::move(value));
    } catch (...) {
      return std::nullopt;
    }
  }

  /**
   * @brief Revision of a keyframe data entry (> 0), or 0 if it is not stored.
   *
   * Every store() gives the entry a new, unique revision, so a consumer that caches something derived from
   * it can detect a change without reading the entry back from disk.
   */
  std::uint64_t dataRevision(gtsam::Key key, const std::string & data_key) const;

  /**
   * @brief Store typed global (non-keyframe) data.
   * @tparam T The data type to store.
   * @param data_key A string key identifying the data slot.
   * @param value    The value to store (moved into internal storage).
   * @note Thread-safe: acquires internal mutex. Same immutability rule as store().
   */
  template <typename T>
  void storeGlobal(const std::string & data_key, T value)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    global_data_[data_key] = std::any(std::move(value));
  }

  /**
   * @brief Retrieve typed global (non-keyframe) data.
   * @tparam T The expected data type.
   * @param data_key A string key identifying the data slot.
   * @return The stored value, or std::nullopt if the key is missing or the
   *         stored type does not match T.
   * @note Thread-safe: acquires internal mutex.
   */
  template <typename T>
  std::optional<T> retrieveGlobal(const std::string & data_key) const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    auto it = global_data_.find(data_key);
    if (it == global_data_.end()) return std::nullopt;
    try {
      return std::any_cast<T>(it->second);
    } catch (...) {
      return std::nullopt;
    }
  }

  /**
   * @brief Remove a global data entry. Its registered format stays.
   * @return True if an entry was removed.
   */
  bool removeGlobal(const std::string & data_key);

  /**
   * @brief Check if keyframe data exists for a given key and data slot.
   * @param key      The GTSAM key identifying the keyframe.
   * @param data_key A string key identifying the data slot.
   * @return True if data is stored for that key/data_key pair.
   */
  bool hasKeyframeData(gtsam::Key key, const std::string & data_key) const;

  // ---- Graph adjacency ----

  /**
   * @brief Extract pairwise edges from new factors and add them to the
   *        edge list.
   *
   * Each pair is stored once, with the first plugin that connected it as its owner.
   * @param new_factors   Factors to scan for binary edges.
   * @param factor_owners Parallel vector of plugin names that own each factor
   *                      (may be empty).
   */
  void addEdges(const gtsam::NonlinearFactorGraph & new_factors, const std::vector<std::string> & factor_owners = {});

  /**
   * @brief Get the plugin name that owns the edge between two keys.
   * @param key_a First key of the edge.
   * @param key_b Second key of the edge.
   * @return The owner plugin name, or an empty string if not found.
   */
  std::string getEdgeOwner(gtsam::Key key_a, gtsam::Key key_b) const;

  /// @brief One undirected graph edge (a < b) and the plugin that created it.
  struct Edge
  {
    gtsam::Key a;
    gtsam::Key b;
    std::string owner;
  };

  /// @brief Every connected pair once, with its creator.
  std::vector<Edge> getEdges() const;

  /// @brief Owner plugin of every keyframe.
  std::map<gtsam::Key, std::string> getKeyOwners() const;

  /// @brief Keys that hold data in this slot, in ascending order.
  std::vector<gtsam::Key> getKeysWithData(const std::string & data_key) const;

  // ---- Persistence (single .map SQLite file) ----

  /**
   * @brief Save all keyframes, data, and adjacency to a SQLite .map file.
   *
   * Creates or overwrites the file at the given path. Writes <path>.tmp and renames it, so path always
   * names a complete map; an existing file is kept as <path>.bak, which the next save replaces.
   * @param path        Filesystem path for the .map file.
   * @param allow_empty Also save a store without keyframes, which is refused otherwise.
   * @return True on success, false on failure (logged). Never throws.
   */
  bool saveMap(const std::string & path, bool allow_empty = false);

  /**
   * @brief Load keyframes and data from a SQLite .map file.
   *
   * The file is read and validated completely first (schema version, keyframe count, unique keys, at least
   * one keyframe); on any failure the current store is kept. Data keys that no plugin registered keep the
   * file's format, so that saveMap() writes them back.
   * @param path Filesystem path of the .map file to load.
   * @return True on success, false on failure (logged). Never throws.
   */
  bool loadMap(const std::string & path);

  /// @brief Remove all keyframes, data and edges and forget the prior map. Registered formats stay.
  void reset();

  /**
   * @brief Remove everything a tracking session added and keep the loaded prior map.
   *
   * Removes the keyframes that are not in the prior map with their data and edges, data of keys that never
   * became keyframes, and restores the prior map's global data and edge owners. Without a prior map the
   * store is empty afterwards. Call it before a new session starts, whose frame differs from the previous
   * one's.
   * @return Number of keyframes removed.
   */
  size_t clearSession();

  /// @brief Check whether a prior map has been loaded.
  /// @return True if loadMap() succeeded previously.
  bool hasPriorMap() const;

  // ---- Memory ----

  /**
   * @brief Limit the memory held by keyframe data.
   *
   * With a limit:
   * - loadMap() reads entries of 4 KiB or more only on their first retrieve(). The map file stays open and
   *   must not be modified in place (saveMap() replaces it, which is safe).
   * - A background thread copies session data of that size with a registered format to a spill file,
   *   `eidos_spill_<pid>_<n>.sqlite`, which is deleted when no longer needed.
   * - Above the limit, the least recently used entries with a copy on disk are dropped from memory;
   *   retrieve() reads them back. Entries without such a copy are never dropped, so the limit is soft.
   *
   * Call it before loadMap(); a map that is already loaded is spilled like session data.
   * @param bytes           Memory budget in bytes; 0 = unlimited.
   * @param spill_directory Directory of the spill file; empty = system temp directory. Choose one on disk:
   *                        tmpfs saves no memory.
   */
  void setMemoryBudget(std::size_t bytes, const std::string & spill_directory = "");

  /// @brief Memory use of the keyframe data, see memoryStats().
  struct MemoryStats
  {
    std::size_t keyframes = 0;  ///< numKeyframes()
    std::size_t data_entries = 0;  ///< Keyframe data entries, in memory or on disk.
    std::size_t resident_entries = 0;  ///< Entries held in memory.
    std::size_t resident_bytes = 0;  ///< Estimated memory of the resident entries (Format::memoryBytes).
    std::size_t evicted_entries = 0;  ///< Entries only on disk (read back by retrieve()).
    std::size_t pending_spill = 0;  ///< Entries queued for the spill file.
    std::size_t budget_bytes = 0;  ///< setMemoryBudget() value; 0 = unlimited.
    std::uint64_t disk_reads = 0;  ///< retrieve() calls that read an entry from disk (total).
    std::uint64_t evictions = 0;  ///< Entries dropped from memory (total).
  };

  /// @brief Count and estimated size of the keyframe data. Holds the store lock for O(entries).
  MemoryStats memoryStats() const;

  /**
   * @brief Check whether a GTSAM key belongs to the loaded prior map.
   * @param key The GTSAM key to check.
   * @return True if the key came from a prior map load.
   */
  bool isPriorMapKey(gtsam::Key key) const;

private:
  class BlobFile;  ///< SQLite file with serialized entries (loaded map or spill file).

  /// One keyframe data entry: in memory (value), on disk (file/rowid), or both.
  struct DataSlot
  {
    std::any value;  ///< The stored object; empty while evicted.
    std::shared_ptr<BlobFile> file;  ///< Serialized copy on disk; null if none.
    std::int64_t rowid = 0;  ///< Row of the copy in file.
    formats::Format * file_format = nullptr;  ///< Format of the copy in file.
    std::size_t bytes = 0;  ///< Memory estimate of value (0 while evicted).
    std::uint64_t revision = 0;  ///< See dataRevision().
    gtsam::Key key = 0;
    std::string data_key;
    bool in_lru = false;  ///< Resident, at least kMinEvictBytes, listed in lru_.
    std::list<DataSlot *>::iterator lru_it{};
  };

  using SlotMap = std::map<gtsam::Key, std::unordered_map<std::string, DataSlot>>;

  bool saveMapImpl(const std::string & path, bool allow_empty);
  bool loadMapImpl(const std::string & path);

  void storeData(gtsam::Key key, const std::string & data_key, std::any value);
  std::any fetchData(gtsam::Key key, const std::string & data_key) const;

  // Helpers below are called with mtx_ held.
  bool addKeyframeLocked(gtsam::Key gtsam_key, const PoseType & pose, const std::string & owner);
  void updatePosesLocked(const gtsam::Values & optimized);
  void addEdgesLocked(const gtsam::NonlinearFactorGraph & new_factors, const std::vector<std::string> & factor_owners);
  formats::Format * keyframeFormatLocked(const std::string & data_key) const;
  DataSlot * findSlotLocked(gtsam::Key key, const std::string & data_key) const;
  /// Count a resident value in resident_bytes_ and list it as most recently used.
  void linkLocked(DataSlot & slot) const;
  /// Remove a slot from resident_bytes_ and lru_ (before its value is dropped or it is erased).
  void unlinkLocked(DataSlot & slot) const;
  /// Rebuild lru_ and resident_bytes_ after keyframe_data_ was replaced as a whole.
  void relinkAllLocked();
  /// Queue a resident slot without disk copy for the spill thread (budget set, big enough).
  void queueSpillLocked(const DataSlot & slot);
  /// Drop least recently used entries that have a disk copy until within the budget.
  void evictLocked(std::vector<std::any> & dropped) const;
  /// Forget the spill file (store replaced or session cleared); returns it, to be freed after the lock.
  std::shared_ptr<BlobFile> detachSpillLocked();
  void spillLoop();

  pcl::PointCloud<PointType>::Ptr key_poses_3d_;
  pcl::PointCloud<PoseType>::Ptr key_poses_6d_;

  std::map<gtsam::Key, int> key_to_cloud_index_;
  std::vector<gtsam::Key> key_list_;
  std::map<gtsam::Key, std::string> key_owner_plugin_;

  // retrieve() is const but loads evicted entries back and updates the LRU order.
  mutable SlotMap keyframe_data_;
  std::unordered_map<std::string, std::any> global_data_;
  std::map<std::pair<gtsam::Key, gtsam::Key>, std::string> edge_owners_;

  /// Rebuild the KD-tree if needed and return it. Caller holds mtx_.
  pcl::KdTreeFLANN<PointType>::Ptr kdTreeLocked() const;

  mutable pcl::KdTreeFLANN<PointType>::Ptr kdtree_;
  mutable bool kdtree_dirty_ = true;
  std::uint64_t generation_ = 0;  ///< See generation().

  std::set<gtsam::Key> prior_map_keys_;
  /// Global data as loadMap() left it, restored by clearSession().
  std::unordered_map<std::string, std::any> prior_global_data_;
  bool prior_map_loaded_ = false;
  size_t duplicate_keyframes_ = 0;  ///< addKeyframe() calls with an already stored key.

  // ---- Format registration ----
  std::unordered_map<std::string, std::string> keyframe_formats_;  ///< data_key → format name
  std::unordered_map<std::string, std::string> global_formats_;  ///< data_key → format name

  // ---- Memory budget (setMemoryBudget()) ----
  std::size_t budget_bytes_ = 0;  ///< 0 = unlimited.
  std::string spill_dir_;
  mutable std::list<DataSlot *> lru_;  ///< Evictable-size resident slots, most recent first.
  mutable std::size_t resident_bytes_ = 0;  ///< Sum of DataSlot::bytes.
  mutable std::uint64_t disk_reads_ = 0;
  mutable std::uint64_t evictions_ = 0;
  mutable std::size_t read_failures_ = 0;  ///< Evicted entries that could not be read back.
  std::atomic<std::uint64_t> next_revision_{1};
  std::size_t keyframes_since_report_ = 0;  ///< addKeyframe() calls since the last memory INFO line.

  struct SpillJob
  {
    gtsam::Key key;
    std::string data_key;
    std::uint64_t revision;
  };

  std::deque<SpillJob> spill_queue_;
  std::shared_ptr<BlobFile> spill_file_;  ///< Current spill file; created on the first spill.
  std::uint64_t spill_epoch_ = 0;  ///< Incremented when the spill file is detached.
  std::size_t spill_failures_ = 0;
  bool stop_spill_ = false;
  std::condition_variable spill_cv_;
  std::thread spill_thread_;

  rclcpp::Logger logger_{rclcpp::get_logger("map_manager")};
  mutable std::mutex mtx_;
};

}  // namespace eidos
