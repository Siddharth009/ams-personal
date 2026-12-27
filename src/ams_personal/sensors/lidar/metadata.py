"""Load Ouster metadata and construct SDK sensor information."""

from __future__ import annotations

import json
import warnings
from pathlib import Path

from ouster.sdk import core

from ams_personal.constants import LIDAR


class SensorMetadataLoader:
    """Build ``SensorInfo`` from the metadata bundled with a recording."""

    def load(self, sensor_dir: Path) -> core.SensorInfo:
        metadata_paths = {
            name: sensor_dir / name for name in LIDAR.required_metadata_files
        }
        for path in metadata_paths.values():
            if not path.is_file():
                raise FileNotFoundError(f"Missing metadata file: {path}")

        beam = self._read_json(metadata_paths["beam.json"])
        config = self._read_json(metadata_paths["conf.json"])
        data_format = self._read_json(metadata_paths["lidar_data_format.json"])

        metadata = json.loads(core.SensorInfo().to_json_string())
        metadata["beam_intrinsics"] = {
            key: beam[key]
            for key in (
                "beam_altitude_angles",
                "beam_azimuth_angles",
                "beam_to_lidar_transform",
                "lidar_origin_to_beam_origin_mm",
            )
        }
        metadata["config_params"] = config
        metadata["lidar_data_format"].update(data_format)
        metadata["lidar_data_format"]["fps"] = (
            LIDAR.recording_frames_per_second
        )
        metadata["lidar_intrinsics"]["lidar_to_sensor_transform"] = list(
            LIDAR.identity_lidar_to_sensor_transform
        )
        if not LIDAR.calibration_is_verified:
            warnings.warn(
                LIDAR.calibration_note,
                UserWarning,
                stacklevel=2,
            )

        sensor_info = core.SensorInfo(json.dumps(metadata))
        if (
            sensor_info.w != LIDAR.expected_columns_per_frame
            or sensor_info.h != LIDAR.expected_pixels_per_column
        ):
            raise RuntimeError(
                f"Unexpected dimensions: width={sensor_info.w}, "
                f"height={sensor_info.h}"
            )

        return sensor_info

    @staticmethod
    def _read_json(path: Path) -> dict:
        with path.open(encoding="utf-8") as stream:
            return json.load(stream)
