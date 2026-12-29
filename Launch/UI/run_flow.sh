#!/usr/bin/env bash
set -euo pipefail
ui_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export AEROLOOP_FLOW=1
if [[ ! -x "$ui_dir/.state-flow/build/betaflight_SITL.elf" ]]; then
  "$ui_dir/flow/build_sitl.sh"
fi
exec /usr/bin/python3 "$ui_dir/app.py" "$@"
