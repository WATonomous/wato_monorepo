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

// Keyframe data of the MapManager: access, memory budget and the spill file.

#include <gtsam/inference/Symbol.h>
#include <sys/vfs.h>

#include <algorithm>
#include <any>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "detail/map_manager_internal.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/map/registry.hpp"

namespace eidos
{

namespace
{

/// The spill thread serializes at most this much (estimated) per batch.
constexpr std::size_t kSpillBatchBytes = 16u << 20;

/// True if dir (or its closest existing parent) is on a RAM-backed tmpfs.
bool onTmpfs(const std::string & dir)
{
  std::error_code ec;
  std::filesystem::path p(dir);
  while (!p.empty() && !std::filesystem::exists(p, ec) && p.has_parent_path() && p != p.parent_path()) {
    p = p.parent_path();
  }
  struct statfs st{};
  if (p.empty() || statfs(p.c_str(), &st) != 0) return false;
  constexpr std::uint64_t kTmpfsMagic = 0x01021994;  // TMPFS_MAGIC, linux/magic.h
  return static_cast<std::uint64_t>(st.f_type) == kTmpfsMagic;
}

}  // namespace

void MapManager::storeData(gtsam::Key key, const std::string & data_key, std::any value)
{
  std::vector<std::any> dropped;  // replaced or evicted values and files, freed after the lock
  bool queued = false;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    DataSlot & slot = keyframe_data_[key][data_key];
    unlinkLocked(slot);
    if (slot.value.has_value()) dropped.push_back(std::move(slot.value));
    if (slot.file) dropped.emplace_back(std::move(slot.file));
    slot.file.reset();
    slot.rowid = 0;
    slot.file_format = nullptr;
    slot.value = std::move(value);
    formats::Format * format = keyframeFormatLocked(data_key);
    slot.bytes = format ? format->memoryBytes(slot.value) : 0;
    slot.revision = next_revision_++;
    slot.key = key;
    slot.data_key = data_key;
    linkLocked(slot);
    const std::size_t before = spill_queue_.size();
    queueSpillLocked(slot);
    queued = spill_queue_.size() > before;
    evictLocked(dropped);
  }
  if (queued) spill_cv_.notify_one();
}

std::any MapManager::fetchData(gtsam::Key key, const std::string & data_key) const
{
  std::shared_ptr<BlobFile> file;
  std::int64_t rowid = 0;
  formats::Format * format = nullptr;
  std::uint64_t revision = 0;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    DataSlot * slot = findSlotLocked(key, data_key);
    if (!slot) return {};
    if (slot->value.has_value()) {
      if (slot->in_lru) lru_.splice(lru_.begin(), lru_, slot->lru_it);
      return slot->value;
    }
    if (!slot->file || !slot->file_format) return {};
    file = slot->file;
    rowid = slot->rowid;
    format = slot->file_format;
    revision = slot->revision;
    disk_reads_++;
  }

  // Evicted (or not yet loaded): read and decode it without the store lock.
  std::any value;
  std::string error;
  try {
    std::vector<uint8_t> bytes;
    if (file->read(rowid, bytes, error)) {
      value = format->deserialize(bytes);
      if (!value.has_value()) error = "decode failed";
    }
  } catch (const std::exception & e) {
    value.reset();
    error = e.what();
  }
  if (!value.has_value()) {
    std::size_t failures = 0;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      failures = ++read_failures_;
    }
    if (logThisOne(failures)) {
      RCLCPP_ERROR(
        logger_,
        "\033[33m[MapManager]\033[0m Could not read keyframe data '%s' of %s from %s: %s (%zu such failures)",
        data_key.c_str(),
        gtsam::DefaultKeyFormatter(key).c_str(),
        file->path().c_str(),
        error.c_str(),
        failures);
    }
    return {};
  }

  std::vector<std::any> dropped;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    DataSlot * slot = findSlotLocked(key, data_key);
    // Keep it in memory unless the entry was replaced, removed or reloaded by another thread meanwhile.
    if (slot && slot->revision == revision && !slot->value.has_value()) {
      slot->value = value;
      slot->bytes = format->memoryBytes(slot->value);
      linkLocked(*slot);
      evictLocked(dropped);
    }
  }
  return value;
}

std::uint64_t MapManager::dataRevision(gtsam::Key key, const std::string & data_key) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  const DataSlot * slot = findSlotLocked(key, data_key);
  return slot ? slot->revision : 0;
}

formats::Format * MapManager::keyframeFormatLocked(const std::string & data_key) const
{
  auto it = keyframe_formats_.find(data_key);
  if (it == keyframe_formats_.end()) return nullptr;
  const auto & reg = formats::registry();
  auto fit = reg.find(it->second);
  return fit == reg.end() ? nullptr : fit->second.get();
}

MapManager::DataSlot * MapManager::findSlotLocked(gtsam::Key key, const std::string & data_key) const
{
  auto kf = keyframe_data_.find(key);
  if (kf == keyframe_data_.end()) return nullptr;
  auto it = kf->second.find(data_key);
  return it == kf->second.end() ? nullptr : &it->second;
}

void MapManager::linkLocked(DataSlot & slot) const
{
  if (!slot.value.has_value()) {
    slot.bytes = 0;
    return;
  }
  resident_bytes_ += slot.bytes;
  if (slot.bytes >= kMinEvictBytes) {
    lru_.push_front(&slot);
    slot.lru_it = lru_.begin();
    slot.in_lru = true;
  }
}

void MapManager::unlinkLocked(DataSlot & slot) const
{
  resident_bytes_ -= std::min(resident_bytes_, slot.bytes);
  slot.bytes = 0;
  if (slot.in_lru) {
    lru_.erase(slot.lru_it);
    slot.in_lru = false;
  }
}

void MapManager::relinkAllLocked()
{
  lru_.clear();
  resident_bytes_ = 0;
  for (auto & [key, slots] : keyframe_data_) {
    for (auto & [data_key, slot] : slots) {
      slot.in_lru = false;
      linkLocked(slot);  // in key order: the newest keyframes end up most recently used
    }
  }
}

void MapManager::queueSpillLocked(const DataSlot & slot)
{
  if (budget_bytes_ == 0 || slot.file || !slot.value.has_value() || slot.bytes < kMinEvictBytes) return;
  if (!keyframeFormatLocked(slot.data_key)) return;  // not persisted: stays in memory
  spill_queue_.push_back({slot.key, slot.data_key, slot.revision});
}

void MapManager::evictLocked(std::vector<std::any> & dropped) const
{
  if (budget_bytes_ == 0) return;
  for (auto it = lru_.end(); resident_bytes_ > budget_bytes_ && it != lru_.begin();) {
    --it;
    DataSlot & slot = **it;
    if (!slot.file) continue;  // no copy on disk (yet): cannot be dropped
    it = lru_.erase(it);
    slot.in_lru = false;
    resident_bytes_ -= std::min(resident_bytes_, slot.bytes);
    slot.bytes = 0;
    dropped.push_back(std::move(slot.value));
    slot.value.reset();
    evictions_++;
  }
}

std::shared_ptr<MapManager::BlobFile> MapManager::detachSpillLocked()
{
  spill_epoch_++;
  return std::move(spill_file_);
}

void MapManager::setMemoryBudget(std::size_t bytes, const std::string & spill_directory)
{
  std::error_code ec;
  std::string dir = spill_directory;
  if (dir.empty()) dir = std::filesystem::temp_directory_path(ec).string();
  if (dir.empty()) dir = "/tmp";
  std::vector<std::any> dropped;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    budget_bytes_ = bytes;
    spill_dir_ = dir;
    if (bytes > 0) {
      // Entries stored or loaded before the budget was set, least recently used first.
      for (auto it = lru_.rbegin(); it != lru_.rend(); ++it) queueSpillLocked(**it);
      evictLocked(dropped);
      if (!spill_thread_.joinable()) spill_thread_ = std::thread(&MapManager::spillLoop, this);
    }
  }
  spill_cv_.notify_one();
  if (bytes == 0) {
    RCLCPP_INFO(logger_, "\033[33m[MapManager]\033[0m No memory budget: keyframe data stays in memory");
    return;
  }
  RCLCPP_INFO(
    logger_,
    "\033[33m[MapManager]\033[0m Keyframe data memory budget %.0f MB: maps are loaded on demand, "
    "session data is spilled to %s",
    toMb(bytes),
    dir.c_str());
  if (onTmpfs(dir)) {
    RCLCPP_WARN(
      logger_,
      "\033[33m[MapManager]\033[0m Spill directory %s is on tmpfs (RAM): spilled data still uses memory; "
      "choose a directory on disk",
      dir.c_str());
  }
}

MapManager::MemoryStats MapManager::memoryStats() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  MemoryStats stats;
  stats.keyframes = key_list_.size();
  for (const auto & [key, slots] : keyframe_data_) {
    for (const auto & [data_key, slot] : slots) {
      stats.data_entries++;
      if (slot.value.has_value()) {
        stats.resident_entries++;
      } else if (slot.file) {
        stats.evicted_entries++;
      }
    }
  }
  stats.resident_bytes = resident_bytes_;
  stats.pending_spill = spill_queue_.size();
  stats.budget_bytes = budget_bytes_;
  stats.disk_reads = disk_reads_;
  stats.evictions = evictions_;
  return stats;
}

void MapManager::spillLoop()
{
  struct Job
  {
    SpillJob id;
    formats::Format * format;
    std::any value;
  };

  std::unique_lock<std::mutex> lock(mtx_);
  while (true) {
    spill_cv_.wait(lock, [this] { return stop_spill_ || !spill_queue_.empty(); });
    if (stop_spill_) return;

    // Copy a batch of entries that still need a disk copy (values are shared_ptrs, so this is cheap).
    std::vector<Job> jobs;
    std::size_t batch_bytes = 0;
    while (!spill_queue_.empty() && batch_bytes < kSpillBatchBytes) {
      SpillJob id = std::move(spill_queue_.front());
      spill_queue_.pop_front();
      DataSlot * slot = findSlotLocked(id.key, id.data_key);
      if (!slot || slot->revision != id.revision || slot->file || !slot->value.has_value()) continue;
      formats::Format * format = keyframeFormatLocked(id.data_key);
      if (!format) continue;
      batch_bytes += slot->bytes;
      jobs.push_back({std::move(id), format, slot->value});
    }
    if (jobs.empty()) continue;
    std::shared_ptr<BlobFile> file = spill_file_;
    const std::uint64_t epoch = spill_epoch_;
    const std::string dir = spill_dir_;
    lock.unlock();

    // Serialize and write without the store lock.
    std::string error;
    bool created = false;
    std::vector<std::vector<uint8_t>> blobs;
    std::vector<std::size_t> blob_job;  // blobs[i] belongs to jobs[blob_job[i]]
    std::vector<std::int64_t> rowids;
    bool written = false;
    // An exception escaping this thread would terminate the node and lose the unsaved map.
    try {
      if (!file) {
        file = BlobFile::createSpill(dir, error);
        created = file != nullptr;
      }
      if (file) {
        for (std::size_t i = 0; i < jobs.size(); i++) {
          try {
            auto bytes = jobs[i].format->serialize(jobs[i].value);
            if (!bytes.empty()) {
              blobs.push_back(std::move(bytes));
              blob_job.push_back(i);
            }
          } catch (const std::exception &) {
            // Wrong type for the format, or out of memory: the entry stays in memory only.
          }
          jobs[i].value.reset();
        }
      }
      for (auto & job : jobs) job.value.reset();
      written = file && (blobs.empty() || file->append(blobs, rowids, error));
    } catch (const std::exception & e) {
      error = std::string("exception: ") + e.what();
      written = false;
      rowids.clear();
    } catch (...) {
      error = "unknown exception";
      written = false;
      rowids.clear();
    }
    for (auto & job : jobs) job.value.reset();
    blobs.clear();

    lock.lock();
    std::size_t failures = 0;
    if (written) {
      if (created && !spill_file_ && epoch == spill_epoch_) spill_file_ = file;
      for (std::size_t b = 0; b < rowids.size(); b++) {
        const SpillJob & id = jobs[blob_job[b]].id;
        DataSlot * slot = findSlotLocked(id.key, id.data_key);
        if (!slot || slot->revision != id.revision || slot->file) continue;  // replaced or removed meanwhile
        slot->file = file;
        slot->rowid = rowids[b];
        slot->file_format = jobs[blob_job[b]].format;
      }
    } else {
      failures = ++spill_failures_;
    }
    std::vector<std::any> dropped;
    evictLocked(dropped);
    lock.unlock();

    // Free evicted values without the lock.
    dropped.clear();
    file.reset();
    if (failures > 0 && logThisOne(failures)) {
      RCLCPP_ERROR(
        logger_,
        "\033[33m[MapManager]\033[0m Could not write keyframe data to a spill file in %s (%s); it stays in memory "
        "(%zu such failures)",
        dir.c_str(),
        error.c_str(),
        failures);
    }
    lock.lock();
  }
}

}  // namespace eidos
