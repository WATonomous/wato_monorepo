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
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include "eidos/core/autosave_files.hpp"

namespace
{

namespace fs = std::filesystem;
using eidos::autosaveBasePath;
using eidos::olderAutosavePath;
using eidos::rotateAutosaves;

class AutosaveFiles : public ::testing::Test
{
protected:
  void SetUp() override
  {
    dir_ = fs::temp_directory_path() / ("eidos_autosave_test_" + std::to_string(::getpid()) + "_" +
                                        ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    base_ = (dir_ / "wrestrc.autosave.map").string();
  }

  void TearDown() override
  {
    fs::remove_all(dir_);
  }

  static void write(const std::string & path, const std::string & content)
  {
    std::ofstream(path) << content;
  }

  static std::string read(const std::string & path)
  {
    std::ifstream in(path);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }

  /// One session's autosave as EidosNode does it: rotate, then write the base file.
  void session(const std::string & content, int keep)
  {
    EXPECT_TRUE(rotateAutosaves(base_, keep).empty());
    write(base_, content);
  }

  size_t numFiles() const
  {
    return static_cast<size_t>(std::distance(fs::directory_iterator(dir_), fs::directory_iterator()));
  }

  fs::path dir_;
  std::string base_;
};

TEST(AutosavePaths, BaseAndOlderNames)
{
  EXPECT_EQ(autosaveBasePath("", "/maps/wrestrc.map"), "/maps/wrestrc.autosave.map");
  EXPECT_EQ(autosaveBasePath("/tmp/auto.map", "/maps/wrestrc.map"), "/tmp/auto.map");
  EXPECT_EQ(autosaveBasePath("", ""), "");
  EXPECT_EQ(olderAutosavePath("/maps/wrestrc.autosave.map", 1), "/maps/wrestrc.autosave.1.map");
  EXPECT_EQ(olderAutosavePath("/maps/auto", 2), "/maps/auto.2");
}

TEST_F(AutosaveFiles, KeepsTheNewestSessionsOnly)
{
  for (int i = 1; i <= 80; ++i) session("session " + std::to_string(i), 3);
  EXPECT_EQ(numFiles(), 3u);
  EXPECT_EQ(read(base_), "session 80");
  EXPECT_EQ(read(olderAutosavePath(base_, 1)), "session 79");
  EXPECT_EQ(read(olderAutosavePath(base_, 2)), "session 78");
  EXPECT_FALSE(fs::exists(olderAutosavePath(base_, 3)));
}

TEST_F(AutosaveFiles, FirstSaveAndKeepOneTouchNothing)
{
  // No earlier autosave: nothing to move
  EXPECT_TRUE(rotateAutosaves(base_, 3).empty());
  EXPECT_EQ(numFiles(), 0u);
  // keep 1: the save replaces the file in place (MapManager keeps the replaced one as .bak)
  write(base_, "old");
  EXPECT_TRUE(rotateAutosaves(base_, 1).empty());
  EXPECT_EQ(read(base_), "old");
  EXPECT_EQ(numFiles(), 1u);
}

TEST_F(AutosaveFiles, RemovesLeftoversAndTheSupersededBackupOnly)
{
  // Leftovers of a larger keep (.2 ... .5), a .bak of the base, and unrelated files
  write(base_, "newest");
  write(base_ + ".bak", "earlier save of the newest session");
  for (int i = 2; i <= 5; ++i) write(olderAutosavePath(base_, i), "old " + std::to_string(i));
  write((dir_ / "wrestrc.map").string(), "the production map");
  write((dir_ / "wrestrc.autosave.x.map").string(), "not ours");
  write(olderAutosavePath(base_, 2) + ".bak", "not ours either");

  EXPECT_TRUE(rotateAutosaves(base_, 2).empty());
  EXPECT_FALSE(fs::exists(base_));  // the next save writes it
  EXPECT_FALSE(fs::exists(base_ + ".bak"));
  EXPECT_EQ(read(olderAutosavePath(base_, 1)), "newest");
  for (int i = 2; i <= 5; ++i) EXPECT_FALSE(fs::exists(olderAutosavePath(base_, i))) << i;
  EXPECT_EQ(read((dir_ / "wrestrc.map").string()), "the production map");
  EXPECT_TRUE(fs::exists(dir_ / "wrestrc.autosave.x.map"));
  EXPECT_TRUE(fs::exists(olderAutosavePath(base_, 2) + ".bak"));
}

}  // namespace
