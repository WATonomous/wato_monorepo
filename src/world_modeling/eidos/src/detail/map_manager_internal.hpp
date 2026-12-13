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

#include <sqlite3.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "eidos/map/map_manager.hpp"

// Shared by the source files of MapManager; not installed.

namespace eidos
{

/// Smaller entries (GPS points, keys) are never spilled or evicted: no memory to gain.
inline constexpr std::size_t kMinEvictBytes = 4096;

inline bool execSql(sqlite3 * db, const char * sql)
{
  char * err = nullptr;
  int rc = sqlite3_exec(db, sql, nullptr, nullptr, &err);
  if (err) sqlite3_free(err);
  return rc == SQLITE_OK;
}

/// Log the first and then every 100th occurrence of a repeated error.
inline bool logThisOne(std::size_t count)
{
  return count == 1 || count % 100 == 0;
}

inline double toMb(std::size_t bytes)
{
  return static_cast<double>(bytes) / (1024.0 * 1024.0);
}

/// One SQLite file with serialized keyframe data: a loaded map (read-only, table keyframe_data) or the
/// session's spill file (table blobs, deleted on close). Rows are addressed by rowid. Every call takes the
/// file's own mutex, never the store lock.
class MapManager::BlobFile
{
public:
  BlobFile(sqlite3 * db, std::string path, std::string table, bool delete_on_close)
  : db_(db)
  , path_(std::move(path))
  , table_(std::move(table))
  , delete_on_close_(delete_on_close)
  {}

  ~BlobFile()
  {
    sqlite3_close(db_);
    if (delete_on_close_) {
      std::error_code ec;
      std::filesystem::remove(path_, ec);
    }
  }

  BlobFile(const BlobFile &) = delete;
  BlobFile & operator=(const BlobFile &) = delete;

  /// Create an empty spill file in dir; null (error set) on failure.
  static std::shared_ptr<BlobFile> createSpill(const std::string & dir, std::string & error)
  {
    namespace fs = std::filesystem;
    static std::atomic<unsigned> counter{0};
    std::error_code ec;
    fs::create_directories(dir, ec);
    const std::string path =
      (fs::path(dir) / ("eidos_spill_" + std::to_string(::getpid()) + "_" + std::to_string(counter++) + ".sqlite"))
        .string();
    fs::remove(path, ec);
    sqlite3 * db = nullptr;
    if (sqlite3_open_v2(path.c_str(), &db, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE, nullptr) != SQLITE_OK) {
      error = path + ": " + (db ? sqlite3_errmsg(db) : "out of memory");
      sqlite3_close(db);
      fs::remove(path, ec);
      return nullptr;
    }
    auto file = std::make_shared<BlobFile>(db, path, "blobs", true);  // closes and deletes it on failure
    // A scratch file: no durability needed, but keep a (memory) journal so ROLLBACK works.
    if (
      !execSql(db, "PRAGMA journal_mode=MEMORY;") || !execSql(db, "PRAGMA synchronous=OFF;") ||
      !execSql(db, "CREATE TABLE blobs (id INTEGER PRIMARY KEY, data BLOB);"))
    {
      error = path + ": " + sqlite3_errmsg(db);
      return nullptr;
    }
    return file;
  }

  /// Read the data column of a row into out. False (error set) on failure.
  bool read(std::int64_t rowid, std::vector<uint8_t> & out, std::string & error)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    sqlite3_blob * blob = nullptr;
    if (sqlite3_blob_open(db_, "main", table_.c_str(), "data", rowid, 0, &blob) != SQLITE_OK) {
      error = sqlite3_errmsg(db_);
      sqlite3_blob_close(blob);
      return false;
    }
    const int n = sqlite3_blob_bytes(blob);
    out.resize(static_cast<std::size_t>(std::max(n, 0)));
    const int rc = n > 0 ? sqlite3_blob_read(blob, out.data(), n, 0) : SQLITE_OK;
    if (rc != SQLITE_OK) error = sqlite3_errmsg(db_);
    sqlite3_blob_close(blob);
    return rc == SQLITE_OK;
  }

  /// Insert blobs (non-empty) in one transaction; rowids[i] is the row of blobs[i].
  bool append(const std::vector<std::vector<uint8_t>> & blobs, std::vector<std::int64_t> & rowids, std::string & error)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    rowids.clear();
    sqlite3_stmt * stmt = nullptr;
    auto fail = [&]() {
      error = sqlite3_errmsg(db_);
      sqlite3_finalize(stmt);
      sqlite3_exec(db_, "ROLLBACK;", nullptr, nullptr, nullptr);
      rowids.clear();
      return false;
    };
    if (!execSql(db_, "BEGIN;")) return fail();
    if (sqlite3_prepare_v2(db_, "INSERT INTO blobs(data) VALUES(?)", -1, &stmt, nullptr) != SQLITE_OK) return fail();
    for (const auto & b : blobs) {
      if (sqlite3_bind_blob64(stmt, 1, b.data(), b.size(), SQLITE_STATIC) != SQLITE_OK) return fail();
      if (sqlite3_step(stmt) != SQLITE_DONE) return fail();
      rowids.push_back(sqlite3_last_insert_rowid(db_));
      sqlite3_reset(stmt);
    }
    sqlite3_finalize(stmt);
    stmt = nullptr;
    if (!execSql(db_, "COMMIT;")) return fail();
    return true;
  }

  const std::string & path() const
  {
    return path_;
  }

private:
  std::mutex mtx_;
  sqlite3 * db_;
  std::string path_;
  std::string table_;
  bool delete_on_close_;
};

}  // namespace eidos
