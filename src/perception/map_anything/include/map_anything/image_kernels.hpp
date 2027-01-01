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

/// The CUDA side of the preprocessing (no Eigen, so nvcc compiles it quietly).
namespace wato::perception::map_anything
{

/// The region of an image the model sees, in image pixels.
struct CropBox
{
  int left = 0;
  int top = 0;
  int width = 0;
  int height = 0;

  bool operator==(const CropBox & other) const
  {
    return left == other.left && top == other.top && width == other.width && height == other.height;
  }
};

/// DINOv2 image normalization (ImageNet mean and std, RGB in [0, 1]).
constexpr float kImageMean[3] = {0.485f, 0.456f, 0.406f};
constexpr float kImageStd[3] = {0.229f, 0.224f, 0.225f};

/// Device-side resize weights of one camera's crop box (made once per box).
struct DeviceResampleWeights
{
  int taps_x = 0;
  int taps_y = 0;
  int * start_x = nullptr;
  int * start_y = nullptr;
  float * weights_x = nullptr;
  float * weights_y = nullptr;
};

/// Crop box of an interleaved RGB (or BGR, if bgr) uint8 image (row pitch in bytes) on the GPU,
/// resize it with the antialiased bicubic filter, clamp to [0, 1] and normalize, into a (3, H, W)
/// float32 model input. scratch holds box.height * model_width * 3 floats. Asynchronous on stream.
void launchModelImage(
  const std::uint8_t * rgb,
  std::size_t pitch,
  bool bgr,
  const CropBox & box,
  const DeviceResampleWeights & weights,
  int model_width,
  int model_height,
  float * scratch,
  float * out,
  void * stream);

/// As launchModelImage, into a float16 model input (the live frame buffer).
void launchModelImageHalf(
  const std::uint8_t * rgb,
  std::size_t pitch,
  bool bgr,
  const CropBox & box,
  const DeviceResampleWeights & weights,
  int model_width,
  int model_height,
  float * scratch,
  void * out,
  void * stream);

/// count float16 values -> float32. Asynchronous on stream.
void launchHalfToFloat(const void * in, float * out, std::size_t count, void * stream);

}  // namespace wato::perception::map_anything
