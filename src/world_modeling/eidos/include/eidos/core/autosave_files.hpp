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

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <string>
#include <system_error>
#include <vector>

namespace eidos
{

/**
 * @brief The newest session's autosave file: map.autosave_path, else <save_path stem>.autosave<ext>
 *        next to map.save_path (never map.save_path itself: that file may be the map localization
 *        loads).
 * @return "" when both are empty (autosave has nowhere to write).
 */
inline std::string autosaveBasePath(const std::string & autosave_path, const std::string & save_path)
{
  if (!autosave_path.empty()) return autosave_path;
  if (save_path.empty()) return "";
  const std::filesystem::path path(save_path);
  return (path.parent_path() / (path.stem().string() + ".autosave" + path.extension().string())).string();
}

/// @brief Autosave of the index-th session before the newest one: <stem>.<index><ext> of base.
inline std::string olderAutosavePath(const std::string & base, int index)
{
  const std::filesystem::path path(base);
  return (path.parent_path() / (path.stem().string() + "." + std::to_string(index) + path.extension().string()))
    .string();
}

/**
 * @brief Make room for a new session's autosave at base, so that at most `keep` session files
 *        exist: base (the newest) and olderAutosavePath(base, 1 .. keep-1).
 *
 * Deletes every older file beyond that (also leftovers from a larger keep), moves .n to .n+1 and base
 * to .1, and deletes <base>.bak. Does nothing when base does not exist or keep <= 1 (the new save then
 * replaces base).
 * @return Problems met, one message each; the rotation goes on past them.
 */
inline std::vector<std::string> rotateAutosaves(const std::string & base, int keep)
{
  namespace fs = std::filesystem;
  std::vector<std::string> problems;
  std::error_code ec;
  if (keep <= 1 || !fs::exists(base, ec)) return problems;
  auto note = [&](const std::string & what, const std::string & path) {
    problems.push_back(what + " " + path + ": " + ec.message());
    ec.clear();
  };

  // Files at or beyond the oldest index kept: <stem>.<n><ext> with n >= keep-1
  const fs::path base_path(base);
  const fs::path dir = base_path.parent_path().empty() ? fs::path(".") : base_path.parent_path();
  const std::string prefix = base_path.stem().string() + ".";
  const std::string ext = base_path.extension().string();
  std::vector<fs::path> expired;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    const std::string name = it->path().filename().string();
    if (name.size() <= prefix.size() + ext.size()) continue;
    if (name.compare(0, prefix.size(), prefix) != 0) continue;
    if (name.compare(name.size() - ext.size(), ext.size(), ext) != 0) continue;
    const std::string digits = name.substr(prefix.size(), name.size() - prefix.size() - ext.size());
    if (digits.size() > 9 || !std::all_of(digits.begin(), digits.end(), [](unsigned char c) {
          return std::isdigit(c) != 0;
        }))
    {
      continue;
    }
    if (std::stoi(digits) >= keep - 1) expired.push_back(it->path());
  }
  if (ec) note("cannot list", dir.string());
  for (const auto & path : expired) {
    if (!fs::remove(path, ec) && ec) note("cannot delete", path.string());
  }

  for (int n = keep - 2; n >= 1; --n) {
    const std::string from = olderAutosavePath(base, n);
    if (!fs::exists(from, ec)) {
      ec.clear();
      continue;
    }
    fs::rename(from, olderAutosavePath(base, n + 1), ec);
    if (ec) note("cannot move", from);
  }
  fs::remove(base + ".bak", ec);
  ec.clear();
  fs::rename(base, olderAutosavePath(base, 1), ec);
  if (ec) note("cannot move", base);
  return problems;
}

}  // namespace eidos
