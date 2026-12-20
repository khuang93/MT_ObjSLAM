#!/usr/bin/env bash
set -euo pipefail

if [[ "$#" -eq 0 ]]; then
  set -- TrackerMapper_CLI
fi

binary="$1"
shift
if [[ "$binary" != /* && "$binary" != */* ]]; then
  binary="/workspace/build/bin/${binary}"
fi

exec "${binary}" "$@"
