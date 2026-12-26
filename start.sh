#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
if [[ $# -gt 1 ]]; then
  echo "用法: ./start.sh [地图.json]"
  exit 2
fi
map_args=()
if [[ -n "${1:-}" ]]; then
  map_args=(--map "$1")
fi
exec python3 simulator.py "${map_args[@]}"
