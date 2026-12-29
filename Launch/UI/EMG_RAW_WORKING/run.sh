#!/usr/bin/env bash
set -euo pipefail
emg_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export OPENBLAS_NUM_THREADS=1
exec /usr/bin/python3 "$emg_dir/emg/raw_test.py" --training "$emg_dir/data/OpenBCI-RAW-2026-11-06_13-26-30.txt" "$@"
