"""Decode the custom-wrapped crane telemetry recording."""

from __future__ import annotations

import argparse
import csv
import struct
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path

from ams_personal.constants import CRANE


@dataclass(frozen=True)
class CraneRecord:
    packet_number: int
    outer_timestamp_ns: int
    inner_timestamp_ns: int
    param_set: int
    load_height_m: float
    crane_pos_m: float
    trolley_pos_m: float
    trolley_rot_deg: float
    hoist_pos_m: float
    timestamp_utc: str


class CraneDecoder:
    """Decode crane packets and write their measurements to CSV."""

    def decode_file(self, input_file: Path) -> list[CraneRecord]:
        records = []

        with input_file.open("rb") as stream:
            packet_number = 0

            while True:
                size_bytes = stream.read(CRANE.wrapper_field_size_bytes)
                if not size_bytes:
                    break
                if len(size_bytes) != CRANE.wrapper_field_size_bytes:
                    raise ValueError("Incomplete packet-size header")

                packet_size = struct.unpack(CRANE.wrapper_integer_format, size_bytes)[0]
                outer_bytes = stream.read(CRANE.wrapper_field_size_bytes)
                if len(outer_bytes) != CRANE.wrapper_field_size_bytes:
                    raise ValueError("Incomplete outer timestamp")

                outer_timestamp = struct.unpack(
                    CRANE.wrapper_integer_format,
                    outer_bytes,
                )[0]
                payload = stream.read(packet_size)
                if len(payload) != packet_size:
                    raise ValueError("Incomplete UDP payload")
                if packet_size != CRANE.packet_size_bytes:
                    raise ValueError(
                        f"Unexpected crane packet size: {packet_size}"
                    )

                (
                    param_set,
                    load_height,
                    crane_pos,
                    trolley_pos,
                    trolley_rot,
                    hoist_pos,
                ) = struct.unpack_from(
                    CRANE.measurements_format,
                    payload,
                    CRANE.measurements_offset_bytes,
                )
                inner_timestamp = struct.unpack_from(
                    CRANE.timestamp_format,
                    payload,
                    CRANE.timestamp_offset_bytes,
                )[0]

                records.append(
                    CraneRecord(
                        packet_number=packet_number,
                        outer_timestamp_ns=outer_timestamp,
                        inner_timestamp_ns=inner_timestamp,
                        param_set=param_set,
                        load_height_m=(
                            load_height / CRANE.position_units_per_meter
                        ),
                        crane_pos_m=(
                            crane_pos / CRANE.position_units_per_meter
                        ),
                        trolley_pos_m=(
                            trolley_pos / CRANE.position_units_per_meter
                        ),
                        trolley_rot_deg=(
                            trolley_rot / CRANE.rotation_units_per_degree
                        ),
                        hoist_pos_m=(
                            hoist_pos / CRANE.position_units_per_meter
                        ),
                        timestamp_utc=datetime.fromtimestamp(
                            inner_timestamp / CRANE.timestamp_units_per_second,
                            tz=timezone.utc,
                        ).isoformat(),
                    )
                )
                packet_number += 1

        return records

    @staticmethod
    def write_csv(records: list[CraneRecord], output_file: Path) -> None:
        if not records:
            raise ValueError("No crane records found")

        output_file.parent.mkdir(parents=True, exist_ok=True)
        with output_file.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(
                stream,
                fieldnames=list(asdict(records[0])),
            )
            writer.writeheader()
            writer.writerows(asdict(record) for record in records)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=CRANE.input_file)
    parser.add_argument("--output", type=Path, default=CRANE.output_file)
    args = parser.parse_args()

    decoder = CraneDecoder()
    records = decoder.decode_file(args.input)
    decoder.write_csv(records, args.output)

    print("Crane decoding completed!")
    print("Total records:", len(records))
    print("First record:", records[0])
    print("Last record:", records[-1])
    print("Saved to:", args.output)


if __name__ == "__main__":
    main()
