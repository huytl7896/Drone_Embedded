#!/usr/bin/env bash
set -euo pipefail
ui_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$ui_dir/run_altitude.sh" "$@"
