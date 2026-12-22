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

#include <any>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace eidos::formats
{

/// @brief Converts one C++ type, held in a std::any, to and from the bytes of a .map file BLOB.
class Format
{
public:
  virtual ~Format() = default;

  /// @throws std::bad_any_cast if data does not hold the format's type.
  virtual std::vector<uint8_t> serialize(const std::any & data) = 0;

  /// @return The object, or an empty std::any if bytes is empty or too small.
  virtual std::any deserialize(const std::vector<uint8_t> & bytes) = 0;

  /**
   * @brief Approximate heap memory of a stored object, for MapManager's memory budget.
   * @return Bytes; 0 for small objects, a null pointer or another type. Must not throw.
   */
  virtual std::size_t memoryBytes(const std::any & data) const
  {
    (void)data;
    return 0;
  }
};

}  // namespace eidos::formats
