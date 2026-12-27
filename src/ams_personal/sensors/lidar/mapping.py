"""Build an accumulated LiDAR map with KISS-ICP."""

from __future__ import annotations

import argparse
import csv
import subprocess
from pathlib import Path

import numpy as np
from kiss_icp.config import load_config
from kiss_icp.kiss_icp import KissICP
from ouster.sdk import core

from ams_personal.constants import DATA_DIR, LIDAR, OUTPUT_DIR
from ams_personal.sensors.lidar.metadata import SensorMetadataLoader
from ams_personal.sensors.lidar.packet_io import (
    LidarPacketFactory,
    WrappedPacketReader,
)
from ams_personal.sensors.lidar.point_cloud import PlyPointCloudWriter
from ams_personal.sensors.lidar.svg_plot import SvgMapPlotter


class KissIcpMapper:
    """Register scans and persist an accumulated odometry-frame point cloud."""

    def __init__(
        self,
        sensor_id: str = LIDAR.default_sensor_id,
        max_range: float = LIDAR.kiss_icp_max_range_m,
        map_voxel_size: float = LIDAR.map_voxel_size_m,
        merge_every: int = LIDAR.map_merge_every_scans,
        max_scans: int | None = None,
        max_plot_points: int = LIDAR.map_max_plot_points,
    ) -> None:
        if max_range <= 0 or map_voxel_size <= 0:
            raise ValueError("max_range and map_voxel_size must be positive")
        if merge_every <= 0 or max_plot_points <= 0:
            raise ValueError("merge_every and max_plot_points must be positive")
        if max_scans is not None and max_scans <= 0:
            raise ValueError("max_scans must be positive")
        self.sensor_id = sensor_id
        self.max_range = max_range
        self.map_voxel_size = map_voxel_size
        self.merge_every = merge_every
        self.max_scans = max_scans
        self.max_plot_points = max_plot_points
        self.recording_path = DATA_DIR / sensor_id / LIDAR.recording_filename
        self.output_dir = OUTPUT_DIR / LIDAR.map_output_directory / sensor_id
        self.metadata_loader = SensorMetadataLoader()
        self.packet_factory = LidarPacketFactory()
        self.point_cloud_writer = PlyPointCloudWriter()

    @staticmethod
    def merge_voxel_map(
        current: np.ndarray,
        new_chunks: list[np.ndarray],
        voxel_size: float,
    ) -> np.ndarray:
        if voxel_size <= 0:
            raise ValueError("voxel_size must be positive")
        chunks = ([current] if len(current) else []) + new_chunks
        if not chunks:
            return current
        points = np.concatenate(chunks, axis=0)
        voxel_indices = np.floor(points / voxel_size).astype(np.int32)
        _, first_indices = np.unique(
            voxel_indices,
            axis=0,
            return_index=True,
        )
        return points[np.sort(first_indices)]

    @staticmethod
    def save_poses(
        path: Path,
        frame_ids: list[int],
        poses: list[np.ndarray],
    ) -> None:
        matrix_fields = [
            f"t{row}{column}" for row in range(4) for column in range(4)
        ]
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["scan_number", "frame_id", *matrix_fields])
            for index, (frame_id, pose) in enumerate(
                zip(frame_ids, poses),
                start=1,
            ):
                writer.writerow([index, frame_id, *pose.reshape(-1)])

    def run(self) -> None:
        if not self.recording_path.is_file():
            raise FileNotFoundError(f"Recording not found: {self.recording_path}")
        self.output_dir.mkdir(parents=True, exist_ok=True)

        info = self.metadata_loader.load(self.recording_path.parent)
        packet_size = core.PacketFormat.from_info(info).lidar_packet_size
        xyz_lookup = core.XYZLut(info)
        batcher = core.ScanBatcher(info)
        scan = core.LidarScan(info)

        config = load_config(None)
        config.data.max_range = self.max_range
        config.data.deskew = LIDAR.kiss_icp_deskew
        odometry = KissICP(config)
        scan_timestamps = np.broadcast_to(
            np.linspace(
                LIDAR.scan_timestamp_start_fraction,
                LIDAR.scan_timestamp_end_fraction,
                info.w,
                endpoint=False,
                dtype=np.float64,
            ),
            (info.h, info.w),
        )

        map_points = np.empty(
            (0, LIDAR.coordinate_count),
            dtype=np.float32,
        )
        pending_chunks: list[np.ndarray] = []
        frame_ids: list[int] = []
        poses: list[np.ndarray] = []
        packet_count = 0
        scans_processed = 0
        points_processed = 0

        for wrapped_packet in WrappedPacketReader(self.recording_path):
            packet_count += 1
            packet = self.packet_factory.create(
                wrapped_packet.payload,
                packet_size,
            )
            if not batcher(packet, scan):
                continue

            ranges = np.asarray(scan.field(core.ChanField.RANGE))
            xyz = np.asarray(xyz_lookup(scan), dtype=np.float64)
            valid = (ranges > 0) & np.isfinite(xyz).all(axis=2)
            points = xyz[valid]
            timestamps = scan_timestamps[valid]
            if not len(points):
                scan = core.LidarScan(info)
                continue

            deskewed, _ = odometry.register_frame(points, timestamps)
            pose = odometry.last_pose.copy()
            world_points = (
                deskewed @ pose[:3, :3].T + pose[:3, 3]
            ).astype(np.float32)
            pending_chunks.append(world_points)
            frame_ids.append(int(scan.frame_id))
            poses.append(pose)
            scans_processed += 1
            points_processed += len(points)

            if scans_processed % self.merge_every == 0:
                map_points = self.merge_voxel_map(
                    map_points,
                    pending_chunks,
                    self.map_voxel_size,
                )
                pending_chunks.clear()

            if scans_processed % LIDAR.progress_log_scan_interval == 0:
                print(
                    f"Scans {scans_processed}: frame={int(scan.frame_id)}, "
                    f"input points={len(points)}, map points={len(map_points)}"
                )

            scan = core.LidarScan(info)
            if self.max_scans is not None and scans_processed >= self.max_scans:
                break

        if pending_chunks:
            map_points = self.merge_voxel_map(
                map_points,
                pending_chunks,
                self.map_voxel_size,
            )
        if not scans_processed:
            raise RuntimeError("No complete scans were decoded")

        self._save_outputs(
            map_points,
            frame_ids,
            poses,
            packet_count,
            scans_processed,
            points_processed,
        )

    def _save_outputs(
        self,
        map_points: np.ndarray,
        frame_ids: list[int],
        poses: list[np.ndarray],
        packet_count: int,
        scans_processed: int,
        points_processed: int,
    ) -> None:
        map_path = self.output_dir / LIDAR.map_filename
        poses_path = self.output_dir / LIDAR.map_poses_filename
        svg_path = self.output_dir / LIDAR.map_svg_filename
        png_path = self.output_dir / LIDAR.map_png_filename
        self.point_cloud_writer.write(map_path, map_points)
        self.save_poses(poses_path, frame_ids, poses)

        if len(map_points) > self.max_plot_points:
            rng = np.random.default_rng(LIDAR.map_random_seed)
            selected = rng.choice(
                len(map_points),
                self.max_plot_points,
                replace=False,
            )
            plot_points = map_points[selected]
        else:
            plot_points = map_points
        SvgMapPlotter.write(plot_points, svg_path)
        subprocess.run(
            [
                "sips",
                "-s",
                "format",
                "png",
                str(svg_path),
                "--out",
                str(png_path),
            ],
            check=True,
            stdout=subprocess.DEVNULL,
        )

        report_path = self.output_dir / LIDAR.map_report_filename
        report_path.write_text(
            "\n".join(
                [
                    f"Sensor: {self.sensor_id}",
                    f"KISS-ICP version: {LIDAR.kiss_icp_version}",
                    f"Packets read: {packet_count}",
                    f"Scans processed: {scans_processed}",
                    f"Input valid points: {points_processed}",
                    f"Accumulated map points: {len(map_points)}",
                    f"Map voxel size: {self.map_voxel_size:.3f} m",
                    f"KISS-ICP max range: {self.max_range:.1f} m",
                    f"Deskew: {LIDAR.kiss_icp_deskew}; "
                    "scan-column time normalized to [0, 1]",
                    "Map coordinates: KISS-ICP odometry frame; arbitrary initial pose",
                    "",
                ]
            ),
            encoding="utf-8",
        )

        print(f"Processed scans: {scans_processed}")
        print(f"Accumulated map: {map_path} ({len(map_points)} points)")
        print(f"Visualization: {png_path}")
        print(f"Estimated poses: {poses_path}")
        print(f"Run report: {report_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sensor",
        default=LIDAR.default_sensor_id,
        choices=LIDAR.sensor_ids,
    )
    parser.add_argument(
        "--max-range",
        type=float,
        default=LIDAR.kiss_icp_max_range_m,
    )
    parser.add_argument(
        "--map-voxel-size",
        type=float,
        default=LIDAR.map_voxel_size_m,
    )
    parser.add_argument(
        "--merge-every",
        type=int,
        default=LIDAR.map_merge_every_scans,
    )
    parser.add_argument("--max-scans", type=int)
    parser.add_argument(
        "--max-plot-points",
        type=int,
        default=LIDAR.map_max_plot_points,
    )
    args = parser.parse_args()

    if args.max_range <= 0 or args.map_voxel_size <= 0:
        parser.error("--max-range and --map-voxel-size must be positive")
    if args.merge_every <= 0 or args.max_plot_points <= 0:
        parser.error("--merge-every and --max-plot-points must be positive")
    if args.max_scans is not None and args.max_scans <= 0:
        parser.error("--max-scans must be positive")

    KissIcpMapper(
        sensor_id=args.sensor,
        max_range=args.max_range,
        map_voxel_size=args.map_voxel_size,
        merge_every=args.merge_every,
        max_scans=args.max_scans,
        max_plot_points=args.max_plot_points,
    ).run()


if __name__ == "__main__":
    main()
