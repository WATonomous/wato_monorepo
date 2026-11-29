#!/usr/bin/env bash
# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# Builds and installs the SemVecNet SDK that the lanelets package links against.
# Usage: build_semvecnet_sdk.sh <CUDA-SemVecNet source dir>
# Needs WATONOMOUS_INSTALL to already contain onnxruntime_gpu_vendor.
set -euo pipefail

source_dir="$1"
build_dir="$(mktemp -d)"
trap 'rm -rf "$build_dir"' EXIT
gpu_ort="${WATONOMOUS_INSTALL}/onnxruntime_gpu_vendor"

cmake -S "$source_dir" -B "$build_dir" \
  -DCMAKE_CUDA_ARCHITECTURES="${CUDASM:-89}" \
  -DCMAKE_INSTALL_PREFIX="${WATONOMOUS_INSTALL}/semvecnet" \
  -DONNXRUNTIME_ROOT="${gpu_ort}" -DCMAKE_INSTALL_RPATH="${gpu_ort}/lib" -DBUILD_TESTING=OFF
cmake --build "$build_dir" --parallel 4
cmake --install "$build_dir"
