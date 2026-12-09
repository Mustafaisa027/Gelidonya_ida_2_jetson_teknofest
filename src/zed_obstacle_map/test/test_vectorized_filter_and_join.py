import math
import struct

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

from zed_obstacle_map.obstacle_bridge_node import StampJoin
from zed_obstacle_map.pointcloud_filter_node import filter_xyz, xyz_array


def reference(points, mode='ros', voxel=0.05, limit=20000):
    output, used = [], set()
    input_count = roi_count = 0
    for x, y, z in points:
        if not all(math.isfinite(value) for value in (x, y, z)):
            continue
        input_count += 1
        axes = (z, -x, -y) if mode == 'optical' else (x, y, z)
        forward, lateral, height = axes
        if not (0.30 <= forward <= 3.00 and abs(lateral) <= 4.00 and
                0.05 <= height <= 1.20):
            continue
        roi_count += 1
        key = tuple(int(value / voxel) for value in axes) if voxel > 0 else None
        if key is not None and key in used:
            continue
        if key is not None:
            used.add(key)
        output.append((x, y, z))
        if len(output) >= limit:
            break
    return np.asarray(output, dtype=np.float32).reshape(-1, 3), input_count, roi_count


def run_vector(points, mode='ros', limit=20000):
    _finite, _axes, output, inputs, roi = filter_xyz(
        points, mode, 0.30, 3.00, 4.00, 0.05, 1.20, 0.05, limit)
    return output, inputs, roi


def test_vectorized_filter_matches_reference_geometry_voxels_and_counts():
    points = np.array([
        [0.29, 0.0, 0.5], [0.30, 0.0, 0.5],
        [0.31, 0.01, 0.51], [3.00, 4.0, 1.20],
        [3.01, 0.0, 0.5], [1.0, 4.01, 0.5],
        [1.0, 0.0, 0.049], [np.nan, 0.0, 0.5],
        [2.0, -1.0, 0.8],
    ], dtype=np.float32)
    expected = reference(points)
    actual = run_vector(points)
    np.testing.assert_array_equal(actual[0], expected[0])
    assert actual[1:] == expected[1:]


def test_vectorized_filter_preserves_legacy_early_limit_counts():
    points = np.array([[0.4 + index * 0.1, 0.0, 0.5]
                       for index in range(10)], dtype=np.float32)
    expected = reference(points, limit=3)
    actual = run_vector(points, limit=3)
    np.testing.assert_array_equal(actual[0], expected[0])
    assert actual[1:] == expected[1:]


def test_vectorized_optical_coordinate_mode_matches_reference():
    points = np.array([
        [0.0, -0.50, 0.30], [0.01, -0.51, 0.31],
        [-4.0, -1.20, 3.00], [0.0, -0.04, 1.00],
        [0.0, -0.50, 3.01], [math.inf, 0.0, 1.0],
    ], dtype=np.float32)
    expected = reference(points, mode='optical')
    actual = run_vector(points, mode='optical')
    np.testing.assert_array_equal(actual[0], expected[0])
    assert actual[1:] == expected[1:]


def cloud(bigendian=False):
    msg = PointCloud2()
    msg.height, msg.width = 2, 2
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)]
    msg.is_bigendian = bigendian
    msg.point_step, msg.row_step = 16, 36
    endian = '>' if bigendian else '<'
    rows = []
    values = iter(((1., 2., 3.), (4., 5., 6.),
                   (7., 8., 9.), (10., 11., 12.)))
    for _row in range(2):
        row = bytearray()
        for _column in range(2):
            row.extend(struct.pack(endian + 'fffxxxx', *next(values)))
        row.extend(b'PAD!')
        rows.append(row)
    msg.data = b''.join(rows)
    return msg


def test_xyz_array_honors_row_padding_offsets_stride_and_endianness():
    expected = np.array([[1., 2., 3.], [7., 8., 9.]], dtype=np.float32)
    np.testing.assert_array_equal(xyz_array(cloud(False), 2), expected)
    np.testing.assert_array_equal(xyz_array(cloud(True), 2), expected)


def test_stamp_join_accepts_both_orders_and_suppresses_duplicates():
    for first in ('cloud', 'status'):
        join = StampJoin(max_items=2, timeout_s=0.1)
        if first == 'cloud':
            assert join.add_cloud(10, 'cloud', 0.0) is None
            assert join.add_status(10, 'status', 0.01) == ('cloud', 'status')
        else:
            assert join.add_status(10, 'status', 0.0) is None
            assert join.add_cloud(10, 'cloud', 0.01) == ('cloud', 'status')
        assert join.add_cloud(10, 'duplicate', 0.02) is None
        assert join.add_status(10, 'duplicate', 0.02) is None


def test_stamp_join_is_bounded_and_expires_unmatched_cloud_for_invalid_scan():
    join = StampJoin(max_items=2, timeout_s=0.1)
    join.add_cloud(1, 'old', 0.0)
    join.add_cloud(2, 'newer', 0.05)
    join.add_cloud(3, 'newest', 0.06)
    assert len(join.clouds) == 2
    assert join.expire(0.20) == ['newer', 'newest']
