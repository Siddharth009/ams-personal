from __future__ import annotations

import unittest

import numpy as np

from ams_personal.sensors.lidar.mapping import KissIcpMapper


class KissIcpMapperTests(unittest.TestCase):
    def test_voxel_merge_keeps_one_point_per_voxel(self) -> None:
        current = np.array([(0.0, 0.0, 0.0)], dtype=np.float32)
        new_chunks = [
            np.array(
                [
                    (0.1, 0.1, 0.1),
                    (1.1, 0.0, 0.0),
                ],
                dtype=np.float32,
            )
        ]

        merged = KissIcpMapper.merge_voxel_map(current, new_chunks, 1.0)

        self.assertEqual(2, len(merged))
        self.assertTrue(np.any(np.all(merged == (0.0, 0.0, 0.0), axis=1)))
        self.assertTrue(
            np.any(np.all(np.isclose(merged, (1.1, 0.0, 0.0)), axis=1))
        )


if __name__ == "__main__":
    unittest.main()
