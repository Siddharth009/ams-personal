from __future__ import annotations

import struct
import tempfile
import unittest
from pathlib import Path

from ams_personal.constants import CRANE
from ams_personal.crane.decoder import CraneDecoder


class CraneDecoderTests(unittest.TestCase):
    def test_decodes_measurements_using_declared_units(self) -> None:
        inner_timestamp = 1_748_960_098_592_566_323
        payload = bytearray(CRANE.packet_size_bytes)
        struct.pack_into(
            CRANE.measurements_format,
            payload,
            CRANE.measurements_offset_bytes,
            3,
            1000,
            -2000,
            3000,
            4500,
            5000,
        )
        struct.pack_into(
            CRANE.timestamp_format,
            payload,
            CRANE.timestamp_offset_bytes,
            inner_timestamp,
        )
        wrapped = (
            struct.pack(CRANE.wrapper_integer_format, len(payload))
            + struct.pack(CRANE.wrapper_integer_format, inner_timestamp + 1)
            + payload
        )

        with tempfile.TemporaryDirectory() as directory:
            recording = Path(directory) / "crane.bin"
            recording.write_bytes(wrapped)
            records = CraneDecoder().decode_file(recording)

        self.assertEqual(1, len(records))
        self.assertEqual(1.0, records[0].load_height_m)
        self.assertEqual(-2.0, records[0].crane_pos_m)
        self.assertEqual(45.0, records[0].trolley_rot_deg)
        self.assertTrue(records[0].timestamp_utc.endswith("+00:00"))


if __name__ == "__main__":
    unittest.main()
