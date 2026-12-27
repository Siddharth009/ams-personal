# Project guide for coding agents

## Purpose

This project contains tools for decoding crane telemetry and Ouster LiDAR
recordings, inspecting sensor metadata, viewing point clouds, and building
KISS-ICP maps. Raw recordings and sensor metadata live under `data/`; generated
files belong under `outputs/`.

## Layout

```text
src/ams_personal/
  constants.py                 Shared paths, fixed values, and assumptions
  crane/
    decoder.py                 Crane packet decoder and CSV writer
    analyzer.py                Crane statistics and time-series plots
  sensors/lidar/
    packet_io.py               Wrapped recording and Ouster packet handling
    metadata.py                Ouster metadata loading
    decoder.py                 Raw recording to preview PLY files
    inspector.py               Metadata and packet inspection
    point_cloud.py             PLY writing and interactive Open3D viewer
    svg_plot.py                Static SVG preview used by map generation
    mapping.py                 KISS-ICP accumulated map workflow
scripts/
  sensors/
    decode_and_plot_all.sh     Batch KISS-ICP map launcher
tests/                         Focused unit tests
data/                          Input recordings and supplied sensor metadata
outputs/                       Generated files; do not treat as source data
```

## Environment and commands

Use the project virtual environment and install the package in editable mode:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

Install the package to expose its console commands:

```bash
crane-decode
crane-analyze
lidar-decode --sensor Sensor122448001690
lidar-inspect
lidar-view outputs/decoded/Sensor122448001690/scan_000000.ply
lidar-map --sensor Sensor122448001690 --max-scans 100
```

Use `scripts/sensors/decode_and_plot_all.sh` to build maps for every available
sensor recording.

`lidar-decode` writes preview PLY files under
`outputs/decoded/<sensor-id>/`. `lidar-view` opens an interactive Open3D
window and colors points by height in the individual sensor frame. It does
not estimate the sensor's position in the crane/world frame.

`lidar-map` writes the map and SVG preview before converting the SVG to PNG
with macOS `sips`; that PNG conversion requires `sips` to be installed.

## Architecture and change rules

- Keep command-line parsing in each module's `main()`. Put reusable code in
  `src/ams_personal/`, not in shell launchers.
- Put stateful workflows in small classes (for example `CraneDecoder`,
  `LidarDecoder`, `PointCloudViewer`, and `KissIcpMapper`). Keep shared packet,
  metadata, and point-cloud operations in their domain modules rather than
  duplicating them between commands.
- Define fixed values and assumptions in `ams_personal.constants`. Do not
  reintroduce duplicate sensor IDs, packet sizes, units, output paths, map
  defaults, or visualization defaults in workflow modules.
- Preserve raw files under `data/`. Write generated reports, CSVs, PLYs, and
  maps under `outputs/`.
- Surface malformed packet, missing file, and visualization errors; do not
  silently substitute data or suppress failures.
- Add tests for new parsing or transformation behavior. Avoid opening an
  interactive Open3D window in automated tests.

## Data-format assumptions

- Every wrapped sensor packet starts with a big-endian 64-bit payload length
  and a big-endian 64-bit recording timestamp, followed by the UDP payload.
- Crane UDP payloads are 64 bytes. Position/load values are millimeters,
  rotation is centidegrees, and the embedded measurement timestamp is
  little-endian nanoseconds.
- The supplied LiDAR format describes 1024 columns per frame and 32 pixels
  per column. The decoder uses 10 frames per second as the SDK metadata value.
- LiDAR XYZ output is in the sensor frame. The current identity
  `lidar_to_sensor_transform` is provisional and **not verified calibration**;
  do not claim world-frame placement until the measured factory/mounting
  transform is available.
- KISS-ICP map coordinates use an arbitrary initial odometry pose; they are
  not crane/world coordinates.
