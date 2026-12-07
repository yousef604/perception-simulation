import math
import unittest

from gazebo_object_perception.geometry import sampled_depth_points, points_in_mask


class GeometryTests(unittest.TestCase):
    def test_projection_and_invalid_depth(self):
        depth = [[1.0, math.nan], [2.0, math.inf]]
        points = sampled_depth_points(depth, fx=2, fy=2, cx=0, cy=0,
                                      stride=1, min_depth=0.2, max_depth=3)
        self.assertEqual(points, [(0, 0, 0.0, 0.0, 1.0),
                                  (0, 1, 0.0, 1.0, 2.0)])

    def test_mask_keeps_only_its_object(self):
        points = sampled_depth_points([[1, 1], [1, 1]], 2, 2, 0, 0,
                                      stride=1)
        selected = points_in_mask(points, [[0, 1], [0, 0]])
        self.assertEqual([(p[0], p[1]) for p in selected], [(1, 0)])
        self.assertAlmostEqual(selected[0][2], 0.5)

    def test_stride_and_depth_limits(self):
        depth = [[0.1, 9, 2], [9, 9, 9], [3, 9, 6]]
        points = sampled_depth_points(depth, 1, 1, 0, 0,
                                      stride=2, min_depth=0.2, max_depth=5)
        self.assertEqual([(p[0], p[1]) for p in points], [(2, 0), (0, 2)])


if __name__ == '__main__':
    unittest.main()
