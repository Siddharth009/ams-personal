#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
DATA_DIR="$ROOT_DIR/data"

if [[ -n "${PYTHON_BIN:-}" ]]; then
    :
elif [[ -x "$ROOT_DIR/.venv/bin/python" ]]; then
    PYTHON_BIN="$ROOT_DIR/.venv/bin/python"
else
    PYTHON_BIN="python3"
fi

if ! command -v sips >/dev/null 2>&1; then
    echo "This script needs macOS 'sips' to convert the SVG plots to PNG" >&2
    exit 1
fi

shopt -s nullglob
sensor_dirs=("$DATA_DIR"/Sensor*)
sensor_count=0

for sensor_dir in "${sensor_dirs[@]}"; do
    [[ -d "$sensor_dir" && -f "$sensor_dir/data.bin" ]] || continue
    sensor_id="$(basename "$sensor_dir")"

    echo "=== Building accumulated map for $sensor_id ==="
    "$PYTHON_BIN" -m ams_personal.sensors.lidar.mapping \
        --sensor "$sensor_id" "$@"

    echo "Plot saved: $ROOT_DIR/outputs/kiss_icp/$sensor_id/accumulated_map_visualization.png"
    sensor_count=$((sensor_count + 1))
done

if (( sensor_count == 0 )); then
    echo "No data/Sensor*/data.bin recordings found" >&2
    exit 1
fi

echo "Built accumulated maps for $sensor_count sensor recording(s)."
