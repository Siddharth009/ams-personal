from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np

from ams_personal.sensors.lidar.svg_plot import SvgMapPlotter


class SvgMapPlotterTests(unittest.TestCase):
    def test_writes_both_map_views_and_height_legend(self) -> None:
        points = np.array(
            [
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 1.0),
                (0.0, 1.0, 2.0),
            ]
        )

        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "map_visualization.svg"
            SvgMapPlotter.write(points, output)
            svg = output.read_text(encoding="utf-8")

        self.assertIn("3D perspective", svg)
        self.assertIn("Top-down (X-Y)", svg)
        self.assertIn("height Z (m)", svg)
        self.assertEqual(6, svg.count("<circle "))


if __name__ == "__main__":
    unittest.main()
