"""Read the recording wrapper and construct Ouster SDK packets."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator

from ouster.sdk import core

from ams_personal.constants import LIDAR


@dataclass(frozen=True)
class WrappedPacket:
    number: int
    recording_timestamp_ns: int
    payload: bytes


class WrappedPacketReader:
    """Iterate packets from the project's length/timestamp wrapper."""

    def __init__(self, recording_path: Path) -> None:
        self.recording_path = recording_path

    def __iter__(self) -> Iterator[WrappedPacket]:
        with self.recording_path.open("rb") as stream:
            packet_number = 0

            while True:
                header = stream.read(LIDAR.wrapped_header_size_bytes)
                if not header:
                    break
                if len(header) != LIDAR.wrapped_header_size_bytes:
                    raise ValueError(
                        f"Truncated wrapper header at packet {packet_number}"
                    )

                payload_size, recording_timestamp = struct.unpack(
                    LIDAR.wrapped_header_format,
                    header,
                )
                if (
                    payload_size <= 0
                    or payload_size > LIDAR.maximum_packet_size_bytes
                ):
                    raise ValueError(
                        f"Suspicious payload size {payload_size} "
                        f"at packet {packet_number}"
                    )

                payload = stream.read(payload_size)
                if len(payload) != payload_size:
                    raise ValueError(
                        f"Truncated payload at packet {packet_number}: "
                        f"expected {payload_size}, got {len(payload)}"
                    )

                yield WrappedPacket(
                    number=packet_number,
                    recording_timestamp_ns=recording_timestamp,
                    payload=payload,
                )
                packet_number += 1


class LidarPacketFactory:
    """Validate wrapped payloads and convert them to SDK packets."""

    @staticmethod
    def create(payload: bytes, expected_size: int) -> core.LidarPacket:
        if len(payload) != expected_size:
            raise ValueError(
                f"Unexpected packet size: expected {expected_size}, "
                f"got {len(payload)}"
            )

        packet = core.LidarPacket(len(payload))
        packet.buf[:] = list(payload)
        return packet
