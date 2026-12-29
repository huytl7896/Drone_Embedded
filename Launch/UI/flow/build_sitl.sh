#!/usr/bin/env bash
set -euo pipefail
flow_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
flow_build="$(realpath -m "${flow_dir}/../.state-flow/build")"
flow_source="${BETAFLIGHT_SOURCE:-/home/huy/betaflight}"
mkdir -p "$flow_build"
CCACHE_DISABLE=1 make -C "$flow_source" TARGET=SITL OBJECT_DIR="$flow_build" \
  EXTRA_FLAGS='-DUSE_OPTICALFLOW_MT -DUSE_RANGEFINDER_MT' \
  "$(realpath "$flow_build")/betaflight_SITL.elf" -j4
