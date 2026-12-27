from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np
import open3d as o3d

from ams_personal.sensors.lidar.point_cloud import (
    PointCloudViewer,
    PlyPointCloudWriter,
)


class PointCloudTests(unittest.TestCase):
    def test_height_colors_are_rgb_values_in_unit_range(self) -> None:
        points = np.array(
            [
                (0.0, 0.0, -2.0),
                (0.0, 0.0, 0.0),
                (0.0, 0.0, 4.0),
            ]
        )

        colors = PointCloudViewer.color_by_height(points)

        self.assertEqual((3, 3), colors.shape)
        self.assertTrue(np.isfinite(colors).all())
        self.assertTrue(((colors >= 0) & (colors <= 1)).all())

    def test_ply_writer_round_trips_xyz_points(self) -> None:
        points = np.array([(1.0, 2.0, 3.0), (-4.0, 5.0, 6.0)])

        with tempfile.TemporaryDirectory() as directory:
            ply_path = Path(directory) / "preview.ply"
            PlyPointCloudWriter.write(ply_path, points)
            loaded = o3d.io.read_point_cloud(str(ply_path))

        np.testing.assert_allclose(np.asarray(loaded.points), points, atol=1e-5)


if __name__ == "__main__":
    unittest.main()
