#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT_DIR}"

# g2o is retained for historical experiments but is not required by the
# current build. Pangolin is the only submodule needed for TrackerMapper.
git submodule update --init External/Pangolin

if [[ ! -f External/Pangolin/CMakeLists.txt ]]; then
  printf '%s\n' "Pangolin was not initialized. Set MT_OBJSLAM_FETCH_PANGOLIN=ON to let CMake fetch it." >&2
  exit 1
fi

printf '%s\n' "Dependencies ready. Configure with: cmake --preset cpu-release"
