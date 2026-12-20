#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-${ROOT_DIR}/build}"
BUILD_TYPE="${BUILD_TYPE:-RelWithDebInfo}"
GENERATOR="${CMAKE_GENERATOR:-Ninja}"

cmake \
  -S "${ROOT_DIR}" \
  -B "${BUILD_DIR}" \
  -G "${GENERATOR}" \
  -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
  -DMT_OBJSLAM_BUILD_GUI="${MT_OBJSLAM_BUILD_GUI:-ON}" \
  -DMT_OBJSLAM_BUILD_CLI="${MT_OBJSLAM_BUILD_CLI:-ON}" \
  -DMT_OBJSLAM_FETCH_PANGOLIN="${MT_OBJSLAM_FETCH_PANGOLIN:-ON}" \
  -DWITH_CUDA="${WITH_CUDA:-OFF}" \
  -DMT_OBJSLAM_CUDA_ARCHITECTURES="${MT_OBJSLAM_CUDA_ARCHITECTURES:-}" \
  -DWITH_FFMPEG="${WITH_FFMPEG:-OFF}" \
  -DWITH_OPENMP="${WITH_OPENMP:-ON}" \
  -DWITH_PNG="${WITH_PNG:-ON}"

if [[ -n "${CMAKE_BUILD_PARALLEL_LEVEL:-}" ]]; then
  cmake --build "${BUILD_DIR}" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL}"
else
  cmake --build "${BUILD_DIR}" --parallel
fi
