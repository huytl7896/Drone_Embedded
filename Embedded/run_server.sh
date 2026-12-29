#!/usr/bin/env bash
set -euo pipefail
embedded_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export OPENBLAS_NUM_THREADS=1
export PYTHONNOUSERSITE=1
exec "$embedded_dir/.venv/bin/python" "$embedded_dir/gesture_server.py" "$@"
