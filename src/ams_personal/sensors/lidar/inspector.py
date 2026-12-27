"""Inspect Ouster metadata and wrapped LiDAR recordings."""

from __future__ import annotations

import argparse
import json
import struct
from collections import Counter

from ouster.sdk import core

from ams_personal.constants import DATA_DIR, LIDAR
from ams_personal.sensors.lidar.metadata import SensorMetadataLoader
from ams_personal.sensors.lidar.packet_io import (
    LidarPacketFactory,
    WrappedPacket,
    WrappedPacketReader,
)


class LidarInspector:
    """Collect and print diagnostic information for one sensor recording."""

    def __init__(self, sensor_id: str) -> None:
        self.sensor_id = sensor_id
        self.sensor_dir = DATA_DIR / sensor_id
        self.recording_path = self.sensor_dir / LIDAR.recording_filename
        self.metadata: dict[str, object] = {}
        self.first_packet: WrappedPacket | None = None

    def inspect_metadata(self) -> None:
        print(f"\n========== METADATA: {self.sensor_id} ==========")
        for filename in LIDAR.metadata_files:
            path = self.sensor_dir / filename
            print(f"\n--- {filename} ---")
            if not path.is_file():
                print("File not found")
                continue

            with path.open(encoding="utf-8") as stream:
                data = json.load(stream)
            self.metadata[filename] = data
            print("Data type:", type(data).__name__)
            if isinstance(data, dict):
                print("Keys:", list(data))
                if filename == "conf.json":
                    print(json.dumps(data, indent=2)[:3000])
                elif filename == "lidar_data_format.json":
                    print(json.dumps(data, indent=2))
                elif filename == "beam.json":
                    print(json.dumps(data, indent=2)[:2000])
            elif isinstance(data, list):
                print("List length:", len(data))
            else:
                print("Value:", data)

    def inspect_recording(self) -> None:
        print(f"\n========== RECORDING: {self.sensor_id} ==========")
        if not self.recording_path.is_file():
            raise FileNotFoundError(f"Recording not found: {self.recording_path}")

        packet_count = 0
        packet_sizes: Counter[int] = Counter()
        first_timestamp: int | None = None
        last_timestamp: int | None = None
        self.first_packet = None

        for packet in WrappedPacketReader(self.recording_path):
            packet_count += 1
            packet_sizes[len(packet.payload)] += 1
            if self.first_packet is None:
                self.first_packet = packet
                first_timestamp = packet.recording_timestamp_ns
            last_timestamp = packet.recording_timestamp_ns
            if packet_count <= LIDAR.invalid_packet_log_limit:
                print(
                    f"Packet {packet.number}: size={len(packet.payload)}, "
                    f"timestamp={packet.recording_timestamp_ns}"
                )

        print("\nTotal packets:", packet_count)
        print("Packet sizes:", packet_sizes)
        if first_timestamp is not None and last_timestamp is not None:
            duration = (
                last_timestamp - first_timestamp
            ) / LIDAR.timestamp_units_per_second
            print("Duration (seconds):", duration)
            if duration > 0:
                print("Average packets per second:", round(packet_count / duration, 2))

    def inspect_raw_packet(self) -> None:
        if self.first_packet is None:
            raise ValueError("No first packet available")

        payload = self.first_packet.payload
        print("\nFirst 64 payload bytes:")
        print(" ".join(f"{byte:02x}" for byte in payload[:64]))

        word_count = min(LIDAR.inspection_word_count, len(payload) // 4)
        for byte_order, prefix in (("little", "<"), ("big", ">")):
            words = struct.unpack(
                f"{prefix}{word_count}I",
                payload[: word_count * 4],
            )
            print(f"\nFirst {word_count} uint32 words ({byte_order}-endian):")
            print(list(words))

    def inspect_columns(self) -> None:
        if self.first_packet is None:
            raise ValueError("No first packet available")
        payload = self.first_packet.payload
        if len(payload) % LIDAR.columns_per_packet:
            raise ValueError(
                "Payload cannot be evenly divided into "
                f"{LIDAR.columns_per_packet} columns"
            )

        column_size = len(payload) // LIDAR.columns_per_packet
        print("\nPayload size:", len(payload))
        print("Columns per packet:", LIDAR.columns_per_packet)
        print("Bytes per column:", column_size)
        for index in range(
            min(
                LIDAR.inspection_column_sample_count,
                LIDAR.columns_per_packet,
            )
        ):
            column = payload[index * column_size : (index + 1) * column_size]
            print(f"\nColumn {index} ({len(column)} bytes)")
            header_bytes = LIDAR.inspection_header_sample_bytes
            measurement_end = (
                header_bytes + LIDAR.inspection_measurement_sample_bytes
            )
            print(
                "Header sample:",
                " ".join(f"{byte:02x}" for byte in column[:header_bytes]),
            )
            print(
                "Measurement sample:",
                " ".join(
                    f"{byte:02x}" for byte in column[header_bytes:measurement_end]
                ),
            )

    def validate_first_packet(self) -> None:
        if self.first_packet is None:
            raise ValueError("No first packet available")

        sensor_info = SensorMetadataLoader().load(self.sensor_dir)
        packet_format = core.PacketFormat.from_info(sensor_info)
        print("\nExpected packet size:", packet_format.lidar_packet_size)
        print("Actual packet size:", len(self.first_packet.payload))
        packet = LidarPacketFactory.create(
            self.first_packet.payload,
            packet_format.lidar_packet_size,
        )
        result = packet.validate(sensor_info, packet_format)
        print("SDK packet validation:", result)

        print("Payload byte count:", len(self.first_packet.payload))

    def inspect_all(self) -> None:
        print(f"\n========== INSPECTING SENSOR: {self.sensor_id} ==========")
        print("Sensor directory:", self.sensor_dir)
        print("Recording file:", self.recording_path)
        self.inspect_metadata()
        self.inspect_recording()
        self.inspect_raw_packet()
        self.inspect_columns()
        self.validate_first_packet()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sensor",
        action="append",
        choices=LIDAR.sensor_ids,
        help="Sensor to inspect; may be repeated (default: all sensors)",
    )
    args = parser.parse_args()
    for sensor_id in args.sensor or LIDAR.sensor_ids:
        LidarInspector(sensor_id).inspect_all()


if __name__ == "__main__":
    main()
