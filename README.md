# AMS Personal

Tools for decoding and analyzing crane telemetry and Ouster LiDAR recordings.
The project can export LiDAR scans as PLY files, view them interactively with
Open3D, inspect recordings, and build accumulated maps with KISS-ICP.

## Project structure

```text
.
├── AGENTS.md                   Guidance for coding agents
├── data/                       Local input data (ignored by Git)
│   ├── Crane/data.bin
│   ├── Sensor122448001690/
│   ├── Sensor122449000982/
│   ├── Sensor122450000300/
│   └── Sensor122451000631/
├── outputs/                    Generated reports, CSVs, PLYs, and maps
├── pyproject.toml              Package metadata, dependencies, CLI commands
├── requirements.txt            Editable project install
├── scripts/sensors/
│   └── decode_and_plot_all.sh  Batch KISS-ICP map launcher
├── src/ams_personal/
│   ├── constants.py            Shared paths, fixed values, and assumptions
│   ├── crane/
│   │   ├── decoder.py          Crane packet decoder and CSV writer
│   │   └── analyzer.py         Crane statistics and time-series plots
│   └── sensors/lidar/
│       ├── packet_io.py        Wrapped recording and SDK packet handling
│       ├── metadata.py         Ouster metadata loading
│       ├── decoder.py          Recording to preview PLY files
│       ├── inspector.py        Metadata and packet inspection
│       ├── point_cloud.py      PLY writing and Open3D viewer
│       ├── mapping.py          KISS-ICP accumulated maps
│       └── svg_plot.py         Static SVG map preview
└── tests/                      Focused unit tests
```

## Input data

**The data files are required to run the tools, but are intentionally excluded
from Git.** The root `.gitignore` ignores `data/` and `outputs/`. After cloning
or copying the code, place the recordings and their metadata at these paths:

```text
data/
├── Crane/
│   └── data.bin
├── Sensor122448001690/
│   ├── data.bin
│   ├── beam.json
│   ├── conf.json
│   ├── lidar_data_format.json
│   ├── ptp.json
│   └── ptp_profile.json
├── Sensor122449000982/         Same files as the first sensor
├── Sensor122450000300/         Same files as the first sensor
└── Sensor122451000631/         Same files as the first sensor
```

The decoder needs `data.bin`, `beam.json`, `conf.json`, and
`lidar_data_format.json` for each LiDAR sensor. The inspector also reports on
`ptp.json` and `ptp_profile.json`. See [`data/README.md`](data/README.md) for
recording formats and the sensor API notes. Obtain the data separately; it is
not downloaded by the setup commands.

## Setup

Python 3.10 or newer is required. From the project root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

This installs the package in editable mode and makes its command-line tools
available in the virtual environment. Dependencies are declared in
[`pyproject.toml`](pyproject.toml). On Windows, activate the environment with
`.venv\Scripts\activate`.

## Commands

Run commands from the project root with `.venv` activated.

### Crane telemetry

Decode the crane recording to `outputs/crane_telemetry.csv`, then summarize
and plot it:

```bash
crane-decode
crane-analyze
```

The decoder and analyzer accept `--input`; the decoder also accepts `--output`,
and the analyzer accepts `--output-dir` and `--no-show`.

### LiDAR

Inspect one sensor, or inspect all configured sensors by default:

```bash
lidar-inspect --sensor Sensor122448001690
lidar-inspect
```

Decode preview scans to `outputs/decoded/<sensor-id>/`:

```bash
lidar-decode --sensor Sensor122448001690
```

Open a decoded scan in an interactive Open3D window:

```bash
lidar-view outputs/decoded/Sensor122448001690/scan_000000.ply
```

The viewer colors points by height (blue low, red high) and shows the sensor
axes. Change point size with `--point-size`, for example
`--point-size 3`.

Build a KISS-ICP map:

```bash
lidar-map --sensor Sensor122448001690 --max-scans 100
```

Omit `--max-scans` to process the full recording. The batch script
`scripts/sensors/decode_and_plot_all.sh` processes all available LiDAR sensor
recordings. PNG conversion in the mapping workflow uses macOS `sips`.

## Coordinates and calibration

- Decoded LiDAR PLY coordinates are in the individual sensor frame; decoding
  does not locate the sensor in a crane or world frame.
- The identity `lidar_to_sensor_transform` is provisional and uncalibrated.
  The metadata loader emits a warning about this assumption.
- KISS-ICP map coordinates use an arbitrary initial odometry pose and are not
  crane/world coordinates.

## Development

Run the focused tests without opening the interactive viewer:

```bash
python -m unittest discover -v
```

Shared paths, protocol values, visualization defaults, and assumptions belong
in [`src/ams_personal/constants.py`](src/ams_personal/constants.py). Keep
workflow code in its domain module and follow [`AGENTS.md`](AGENTS.md) when
adding or changing project code.
