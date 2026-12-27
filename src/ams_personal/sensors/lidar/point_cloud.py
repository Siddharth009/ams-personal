"""Write XYZ PLY files and view them interactively with Open3D."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import open3d as o3d

from ams_personal.constants import LIDAR


class PlyPointCloudWriter:
    """Write point arrays as ASCII PLY in XYZ sensor coordinates."""

    @staticmethod
    def write(path: Path, points: np.ndarray) -> None:
        points = np.asarray(points, dtype=np.float32).reshape(
            -1,
            LIDAR.coordinate_count,
        )
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", encoding="utf-8") as stream:
            stream.write("ply\n")
            stream.write("format ascii 1.0\n")
            stream.write(f"element vertex {len(points)}\n")
            stream.write("property float x\n")
            stream.write("property float y\n")
            stream.write("property float z\n")
            stream.write("end_header\n")
            np.savetxt(stream, points, fmt=LIDAR.ply_float_format)


class PointCloudViewer:
    """Show a PLY in Open3D with height coloring and sensor axes."""

    @staticmethod
    def color_by_height(points: np.ndarray) -> np.ndarray:
        heights = points[:, 2]
        lower, upper = np.percentile(
            heights,
            LIDAR.height_color_percentiles,
        )
        if upper == lower:
            normalized = np.full(len(heights), 0.5)
        else:
            normalized = np.clip(
                (heights - lower) / (upper - lower),
                0.0,
                1.0,
            )

        palette = (
            np.asarray(LIDAR.height_color_stops, dtype=float)
            / LIDAR.color_channel_max
        )
        positions = normalized * (len(palette) - 1)
        indices = np.minimum(positions.astype(int), len(palette) - 2)
        fractions = positions - indices
        return (
            palette[indices] * (1 - fractions[:, None])
            + palette[indices + 1] * fractions[:, None]
        )

    def show(
        self,
        input_ply: Path,
        point_size: float = LIDAR.viewer_point_size,
    ) -> None:
        if not input_ply.is_file():
            raise FileNotFoundError(f"PLY file not found: {input_ply}")

        point_cloud = o3d.io.read_point_cloud(str(input_ply))
        points = np.asarray(point_cloud.points)
        if len(points) == 0:
            raise ValueError(f"PLY contains no points: {input_ply}")

        finite_points = np.isfinite(points).all(axis=1)
        point_cloud = point_cloud.select_by_index(np.flatnonzero(finite_points))
        points = np.asarray(point_cloud.points)
        if len(points) == 0:
            raise ValueError(f"PLY contains no finite XYZ points: {input_ply}")

        point_cloud.colors = o3d.utility.Vector3dVector(
            self.color_by_height(points)
        )
        axis_size = max(
            float(np.ptp(points, axis=0).max()) * LIDAR.coordinate_frame_scale,
            LIDAR.coordinate_frame_min_size,
        )
        coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
            size=axis_size
        )

        visualizer = o3d.visualization.Visualizer()
        if not visualizer.create_window(
            window_name=f"{input_ply.stem} - LiDAR point cloud",
            width=LIDAR.viewer_width,
            height=LIDAR.viewer_height,
        ):
            raise RuntimeError("Open3D could not create a visualization window")

        try:
            for geometry in (point_cloud, coordinate_frame):
                if not visualizer.add_geometry(geometry):
                    raise RuntimeError(
                        "Open3D could not add geometry to the viewer"
                    )

            render_options = visualizer.get_render_option()
            render_options.point_size = point_size
            render_options.background_color = np.asarray(
                LIDAR.viewer_background_rgb
            )
            print(f"Loaded {len(points):,} points from {input_ply}")
            print("Color: blue = low Z, red = high Z (sensor frame)")
            visualizer.run()
        finally:
            visualizer.destroy_window()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_ply", type=Path)
    parser.add_argument(
        "--point-size",
        type=float,
        default=LIDAR.viewer_point_size,
        help="Displayed point size in pixels (default: %(default)s)",
    )
    args = parser.parse_args()
    if args.point_size <= 0:
        parser.error("--point-size must be greater than zero")

    PointCloudViewer().show(args.input_ply, args.point_size)


if __name__ == "__main__":
    main()
