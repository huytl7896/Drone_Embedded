#!/usr/bin/env bash
set -euo pipefail
ui_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
unset AEROLOOP_FLOW AEROLOOP_ALTITUDE
exec /usr/bin/python3 "$ui_dir/app.py" "$@"
