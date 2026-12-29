#!/usr/bin/env bash
set -euo pipefail
embedded_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$embedded_dir/.venv/bin/python" "$embedded_dir/test_cyton.py" "$@"
