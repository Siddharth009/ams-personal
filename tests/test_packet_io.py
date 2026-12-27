from __future__ import annotations

import struct
import tempfile
import unittest
from pathlib import Path

from ams_personal.constants import LIDAR
from ams_personal.sensors.lidar.packet_io import WrappedPacketReader


class WrappedPacketReaderTests(unittest.TestCase):
    def test_reads_payload_and_recording_timestamp(self) -> None:
        payload = b"lidar"
        timestamp = 1_748_960_098_704_000_494
        wrapped = struct.pack(
            LIDAR.wrapped_header_format,
            len(payload),
            timestamp,
        ) + payload

        with tempfile.TemporaryDirectory() as directory:
            recording = Path(directory) / "recording.bin"
            recording.write_bytes(wrapped)

            packets = list(WrappedPacketReader(recording))

        self.assertEqual(1, len(packets))
        self.assertEqual(0, packets[0].number)
        self.assertEqual(timestamp, packets[0].recording_timestamp_ns)
        self.assertEqual(payload, packets[0].payload)

    def test_rejects_truncated_payload(self) -> None:
        wrapped = struct.pack(LIDAR.wrapped_header_format, 5, 10) + b"xy"

        with tempfile.TemporaryDirectory() as directory:
            recording = Path(directory) / "recording.bin"
            recording.write_bytes(wrapped)

            with self.assertRaisesRegex(ValueError, "Truncated payload"):
                list(WrappedPacketReader(recording))


if __name__ == "__main__":
    unittest.main()
