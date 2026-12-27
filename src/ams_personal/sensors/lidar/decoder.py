"""Decode wrapped Ouster packets into preview point clouds."""

from __future__ import annotations

import argparse
import csv
import sys
from collections import Counter

import numpy as np
from ouster.sdk import core

from ams_personal.constants import DATA_DIR, LIDAR, OUTPUT_DIR
from ams_personal.sensors.lidar.metadata import SensorMetadataLoader
from ams_personal.sensors.lidar.packet_io import (
    LidarPacketFactory,
    WrappedPacketReader,
)
from ams_personal.sensors.lidar.point_cloud import PlyPointCloudWriter


class LidarDecoder:
    """Decode a wrapped sensor recording and export PLY previews."""

    def __init__(
        self,
        sensor_id: str = LIDAR.default_sensor_id,
        preview_count: int = LIDAR.preview_scan_count,
    ) -> None:
        if preview_count < 0:
            raise ValueError("preview_count cannot be negative")
        self.sensor_id = sensor_id
        self.preview_count = preview_count
        self.sensor_dir = DATA_DIR / sensor_id
        self.recording_path = self.sensor_dir / LIDAR.recording_filename
        self.output_dir = OUTPUT_DIR / LIDAR.decoded_output_directory / sensor_id
        self.metadata_loader = SensorMetadataLoader()
        self.packet_factory = LidarPacketFactory()
        self.point_cloud_writer = PlyPointCloudWriter()

    def run(self) -> None:
        if not self.recording_path.is_file():
            raise FileNotFoundError(f"Recording not found: {self.recording_path}")
        self.output_dir.mkdir(parents=True, exist_ok=True)

        info = self.metadata_loader.load(self.sensor_dir)
        packet_size = core.PacketFormat.from_info(info).lidar_packet_size
        xyz_lookup = core.XYZLut(info)
        batcher = core.ScanBatcher(info)
        scan = core.LidarScan(info)

        packet_count = 0
        invalid_count = 0
        completed_scans = 0
        packet_sizes: Counter[int] = Counter()
        first_timestamp: int | None = None
        last_timestamp: int | None = None
        scan_rows: list[dict[str, int]] = []

        for wrapped_packet in WrappedPacketReader(self.recording_path):
            packet_count += 1
            packet_sizes[len(wrapped_packet.payload)] += 1
            if first_timestamp is None:
                first_timestamp = wrapped_packet.recording_timestamp_ns
            last_timestamp = wrapped_packet.recording_timestamp_ns

            try:
                packet = self.packet_factory.create(
                    wrapped_packet.payload,
                    packet_size,
                )
            except ValueError as error:
                invalid_count += 1
                if invalid_count <= LIDAR.invalid_packet_log_limit:
                    print(
                        f"Invalid packet {wrapped_packet.number}: {error}",
                        file=sys.stderr,
                    )
                continue

            if not batcher(packet, scan):
                continue

            ranges = np.asarray(scan.field(core.ChanField.RANGE))
            xyz = np.asarray(xyz_lookup(scan), dtype=np.float32)
            if xyz.ndim != 3 or xyz.shape[-1] != LIDAR.coordinate_count:
                raise ValueError(f"Unexpected XYZ shape: {xyz.shape}")

            valid_mask = (ranges > 0) & np.isfinite(xyz).all(axis=2)
            points = xyz[valid_mask]
            completed_scans += 1
            frame_id = int(scan.frame_id)

            scan_rows.append(
                {
                    "scan_number": completed_scans,
                    "frame_id": frame_id,
                    "valid_points": len(points),
                    "columns": info.w,
                    "rows": info.h,
                }
            )

            if completed_scans <= self.preview_count:
                ply_path = self.output_dir / (
                    f"{LIDAR.preview_filename_prefix}"
                    f"{completed_scans - 1:06d}.ply"
                )
                self.point_cloud_writer.write(ply_path, points)

            if (
                completed_scans <= LIDAR.invalid_packet_log_limit
                or completed_scans % LIDAR.progress_log_scan_interval == 0
            ):
                print(
                    f"Scan {completed_scans}: frame={frame_id}, "
                    f"valid points={len(points)}"
                )

            scan = core.LidarScan(info)

        duration = (
            (last_timestamp - first_timestamp)
            / LIDAR.timestamp_units_per_second
            if first_timestamp is not None and last_timestamp is not None
            else 0.0
        )
        self._write_summary(
            scan_rows,
            packet_count,
            invalid_count,
            packet_sizes,
            duration,
        )
        print("\n========== DECODER SUMMARY ==========")
        print("Packets read:", packet_count)
        print("Invalid packets:", invalid_count)
        print("Completed scans:", completed_scans)
        print(f"Recording duration: {duration:.3f} seconds")
        print("Packet sizes:", dict(packet_sizes))
        print("Output directory:", self.output_dir)

    def _write_summary(
        self,
        scan_rows: list[dict[str, int]],
        packet_count: int,
        invalid_count: int,
        packet_sizes: Counter[int],
        duration: float,
    ) -> None:
        summary_path = self.output_dir / LIDAR.scan_summary_filename
        fieldnames = [
            "scan_number",
            "frame_id",
            "valid_points",
            "columns",
            "rows",
        ]
        with summary_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(scan_rows)

        report_path = self.output_dir / LIDAR.decoder_report_filename
        report_path.write_text(
            "\n".join(
                [
                    f"Sensor: {self.sensor_id}",
                    f"Packets read: {packet_count}",
                    f"Invalid packets: {invalid_count}",
                    f"Completed scans: {len(scan_rows)}",
                    f"Recording duration: {duration:.3f} seconds",
                    f"Packet sizes: {dict(packet_sizes)}",
                    f"Preview scans exported: "
                    f"{min(len(scan_rows), self.preview_count)}",
                    "",
                ]
            ),
            encoding="utf-8",
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sensor",
        default=LIDAR.default_sensor_id,
        choices=LIDAR.sensor_ids,
        help="Sensor folder name",
    )
    parser.add_argument(
        "--preview-scans",
        type=int,
        default=LIDAR.preview_scan_count,
        help="Number of scans to export as PLY previews",
    )
    args = parser.parse_args()
    if args.preview_scans < 0:
        parser.error("--preview-scans cannot be negative")
    LidarDecoder(args.sensor, args.preview_scans).run()


if __name__ == "__main__":
    main()
