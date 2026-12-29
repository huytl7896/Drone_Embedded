#!/usr/bin/env bash
set -e
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_PATH="${repo_dir}/models:${GAZEBO_MODEL_PATH}"
export GAZEBO_PLUGIN_PATH="${repo_dir}/plugins/build:${GAZEBO_PLUGIN_PATH}"
if [[ ! -f "${repo_dir}/plugins/build/libBetaflightPlugin.so" || ! -f "${repo_dir}/plugins/build/libDroneOrbitCameraPlugin.so" || ! -f "${repo_dir}/plugins/build/libFlowSensorPlugin.so" ]]; then
  cmake -S "${repo_dir}/plugins" -B "${repo_dir}/plugins/build"
  cmake --build "${repo_dir}/plugins/build" -j2
fi
exec gazebo --verbose "${repo_dir}/worlds/${1:-betaloop_iris_arducopter_demo.world}"
