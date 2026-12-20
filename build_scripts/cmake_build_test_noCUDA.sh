#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WITH_CUDA=OFF WITH_OPENMP=ON WITH_PNG=ON exec "${SCRIPT_DIR}/build.sh" "$@"
