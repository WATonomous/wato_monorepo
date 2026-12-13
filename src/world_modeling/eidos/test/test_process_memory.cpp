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

#include <cstddef>
#include <vector>

#include "eidos/core/process_memory.hpp"

namespace
{

TEST(ProcessMemory, ResidentBytesFollowTouchedMemory)
{
  const auto before = eidos::processResidentBytes();
  ASSERT_TRUE(before.has_value());
  EXPECT_GT(*before, 1024u * 1024u);  // a running test binary holds more than 1 MB

  constexpr std::size_t kBytes = 64 * 1024 * 1024;
  std::vector<char> block(kBytes, 1);  // written, so resident
  const auto after = eidos::processResidentBytes();
  ASSERT_TRUE(after.has_value());
  EXPECT_GT(*after, *before + kBytes / 2);
  EXPECT_EQ(block[kBytes - 1], 1);
}

}  // namespace
