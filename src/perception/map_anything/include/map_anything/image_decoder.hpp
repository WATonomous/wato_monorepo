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

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace wato::perception::map_anything
{

/// An encoded image (sensor_msgs/CompressedImage data and format).
struct EncodedImage
{
  const std::uint8_t * data = nullptr;
  std::size_t size = 0;
  std::string format;
};

/// A decoded interleaved RGB uint8 image in device memory, owned by the decoder and valid until its
/// next decode().
struct DeviceImage
{
  const std::uint8_t * rgb = nullptr;
  std::size_t pitch = 0;  ///< bytes per row
  int width = 0;
  int height = 0;
};

/// Decodes images straight into GPU memory: JPEGs with nvJPEG (the CPU Huffman phase of each image in
/// its own thread, the rest on the GPU), anything else (PNG) with OpenCV on the CPU and an upload.
/// All GPU work is ordered on the given stream.
class ImageDecoder
{
public:
  explicit ImageDecoder(void * stream);
  ~ImageDecoder();
  ImageDecoder(const ImageDecoder &) = delete;
  ImageDecoder & operator=(const ImageDecoder &) = delete;

  /// Throws std::runtime_error naming the image that cannot be decoded.
  std::vector<DeviceImage> decode(const std::vector<EncodedImage> & images);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wato::perception::map_anything
