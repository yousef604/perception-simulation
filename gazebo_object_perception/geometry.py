"""Camera optical-frame projection shared by the ROS node and local tests."""

import math


def sampled_depth_points(depth, fx, fy, cx, cy, stride=3,
                         min_depth=0.2, max_depth=5.0):
    """Return (u, v, x, y, z) for valid sampled pixels; depth is in metres.

    Optical-frame axes: X right, Y down, Z forward. `depth` may be a NumPy
    array or any rectangular sequence of row sequences.
    """
    if fx <= 0 or fy <= 0 or stride < 1 or not 0 < min_depth < max_depth:
        raise ValueError('invalid camera intrinsics or sampling limits')
    height = len(depth)
    width = len(depth[0]) if height else 0
    points = []
    for v in range(0, height, stride):
        for u in range(0, width, stride):
            z = float(depth[v][u])
            if not math.isfinite(z) or not min_depth <= z <= max_depth:
                continue
            points.append((u, v, (u-cx)*z/fx, (v-cy)*z/fy, z))
    return points


def points_in_mask(points, mask):
    """Select projected samples covered by one binary instance mask."""
    return [point for point in points if mask[point[1]][point[0]] > 0.5]
