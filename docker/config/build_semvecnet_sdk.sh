#!/usr/bin/env bash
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
