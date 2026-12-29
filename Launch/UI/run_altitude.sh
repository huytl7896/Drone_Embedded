#!/usr/bin/env bash
set -euo pipefail
ui_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# One sensor-equipped profile for both modes; this shortcut selects Altitude.
export AEROLOOP_ALTITUDE=1
exec "$ui_dir/run_flow.sh" "$@"
