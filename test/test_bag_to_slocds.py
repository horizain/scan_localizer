#!/usr/bin/env python3
# Copyright 2026 horizain
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Unit tests for tools/bag_to_slocds.py."""

import math
from pathlib import Path
import struct
import tempfile
import unittest

from tools import bag_to_slocds


class BagToSlocdsTest(unittest.TestCase):
    """Test geometry helpers, fast ROS 1 scan unpack, and ROS 2 bag conversion."""

    def test_fast_unpack_ros1_scan(self):
        fid = b'laser'
        hdr = struct.pack('<IIII', 1, 10, 500000000, len(fid)) + fid
        meta = struct.pack('<7f', -1.5, 1.5, 0.5, 0.0, 0.0, 0.05, 12.0)
        ranges = struct.pack('<I3f', 3, 1.25, float('nan'), 3.5)
        raw = hdr + meta + ranges

        stamp, amin, ainc, rmax, arr = (
            bag_to_slocds._fast_unpack_ros1_scan_header_and_ranges(raw)
        )
        self.assertAlmostEqual(stamp, 10.5, places=6)
        self.assertAlmostEqual(amin, -1.5, places=5)
        self.assertAlmostEqual(ainc, 0.5, places=5)
        self.assertAlmostEqual(rmax, 12.0, places=5)
        self.assertEqual(len(arr), 3)
        formatted = bag_to_slocds._format_ranges_fast(arr)
        self.assertEqual(formatted, '1.2500 0.0 3.5000')

    def test_fast_unpack_ros1_scan_with_intensities(self):
        fid = b'laser'
        hdr = struct.pack('<IIII', 1, 10, 500000000, len(fid)) + fid
        meta = struct.pack('<7f', -1.5, 1.5, 0.5, 0.0, 0.0, 0.05, 12.0)
        ranges = struct.pack('<I3f', 3, 1.25, 2.5, 3.5)
        intens = struct.pack('<I3f', 3, 12.0, 48.5, 99.0)
        raw = hdr + meta + ranges + intens

        stamp, amin, ainc, rmax, arr, iarr = (
            bag_to_slocds._fast_unpack_ros1_scan_with_intensities(raw)
        )
        self.assertAlmostEqual(stamp, 10.5, places=6)
        self.assertEqual(len(arr), 3)
        self.assertEqual(len(iarr), 3)
        self.assertEqual(bag_to_slocds._format_intensities_fast(iarr), '12.000 48.500 99.000')

    def test_tf_chain_lookup(self):
        t_bl = bag_to_slocds._make_tf(0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        t_li = bag_to_slocds._make_tf(0.0, 0.1, 0.0, 0.0, 0.0, 1.0, 0.0)
        edges = {('base_link', 'laser'): t_bl, ('laser', 'imu'): t_li}
        res = bag_to_slocds._lookup_tf(edges, 'base_link', 'imu')
        self.assertIsNotNone(res)
        self.assertAlmostEqual(float(res[0][3]), 0.2, places=6)
        self.assertAlmostEqual(float(res[1][3]), 0.1, places=6)
        self.assertAlmostEqual(float(res[0][0]), -1.0, places=6)

    def test_convert_ros2_bag_end_to_end(self):
        try:
            import numpy as np
            from rosbags.rosbag2 import Writer
            from rosbags.typesys import Stores, get_typestore
        except ImportError:
            self.skipTest('numpy or rosbags package not installed')

        ts = get_typestore(Stores.ROS2_JAZZY)
        Header = ts.types['std_msgs/msg/Header']
        Time = ts.types['builtin_interfaces/msg/Time']
        Point = ts.types['geometry_msgs/msg/Point']
        Quat = ts.types['geometry_msgs/msg/Quaternion']
        Vec3 = ts.types['geometry_msgs/msg/Vector3']
        Pose = ts.types['geometry_msgs/msg/Pose']
        PoseCov = ts.types['geometry_msgs/msg/PoseWithCovariance']
        TwistCov = ts.types['geometry_msgs/msg/TwistWithCovariance']
        Odometry = ts.types['nav_msgs/msg/Odometry']
        LaserScan = ts.types['sensor_msgs/msg/LaserScan']
        Imu = ts.types['sensor_msgs/msg/Imu']
        Transform = ts.types['geometry_msgs/msg/Transform']
        TfStamped = ts.types['geometry_msgs/msg/TransformStamped']
        TFMessage = ts.types['tf2_msgs/msg/TFMessage']

        with tempfile.TemporaryDirectory() as tmpdir:
            bag_dir = Path(tmpdir) / 'demo_ros2_bag'
            out_slocds = Path(tmpdir) / 'out.slocds'
            out_gt = Path(tmpdir) / 'gt.txt'

            with Writer(bag_dir, version=9) as w:
                c_tf = w.add_connection(
                    '/tf_static', 'tf2_msgs/msg/TFMessage', typestore=ts)
                c_odom = w.add_connection(
                    '/odom', 'nav_msgs/msg/Odometry', typestore=ts)
                c_scan = w.add_connection(
                    '/scan', 'sensor_msgs/msg/LaserScan', typestore=ts)
                c_imu = w.add_connection(
                    '/imu', 'sensor_msgs/msg/Imu', typestore=ts)
                c_gt = w.add_connection(
                    '/gt', 'tf2_msgs/msg/TFMessage', typestore=ts)

                # base_link -> laser at (+0.2, 0, 0), base_link -> imu upside down (pi around X)
                tf_msg = TFMessage(transforms=[
                    TfStamped(
                        header=Header(stamp=Time(sec=1, nanosec=0), frame_id='base_link'),
                        child_frame_id='laser',
                        transform=Transform(
                            translation=Vec3(x=0.2, y=0.0, z=0.0),
                            rotation=Quat(x=0.0, y=0.0, z=0.0, w=1.0),
                        ),
                    ),
                    TfStamped(
                        header=Header(stamp=Time(sec=1, nanosec=0), frame_id='base_link'),
                        child_frame_id='imu_link',
                        transform=Transform(
                            translation=Vec3(x=0.0, y=0.0, z=0.0),
                            rotation=Quat(x=1.0, y=0.0, z=0.0, w=0.0),
                        ),
                    ),
                ])
                w.write(
                    c_tf, 1_000_000_000,
                    ts.serialize_cdr(tf_msg, 'tf2_msgs/msg/TFMessage'))

                # Odom at t=1.0 (x=0) and t=2.0 (x=2.0) -> at scan t=1.5 base x=1.0, laser x=1.2
                for sec, bx in [(1, 0.0), (2, 2.0)]:
                    om = Odometry(
                        header=Header(stamp=Time(sec=sec, nanosec=0), frame_id='odom'),
                        child_frame_id='base_link',
                        pose=PoseCov(
                            pose=Pose(
                                position=Point(x=bx, y=0.0, z=0.0),
                                orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0),
                            ),
                            covariance=np.zeros(36, dtype=np.float64),
                        ),
                        twist=TwistCov(
                            twist=ts.types['geometry_msgs/msg/Twist'](
                                linear=Vec3(x=0.0, y=0.0, z=0.0),
                                angular=Vec3(x=0.0, y=0.0, z=0.0),
                            ),
                            covariance=np.zeros(36, dtype=np.float64),
                        ),
                    )
                    w.write(
                        c_odom, sec * 1_000_000_000,
                        ts.serialize_cdr(om, 'nav_msgs/msg/Odometry'))

                # IMU upside down: wz=+0.5 in imu_link => wz=-0.5 in base_link
                im = Imu(
                    header=Header(stamp=Time(sec=1, nanosec=250_000_000), frame_id='imu_link'),
                    orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0),
                    orientation_covariance=np.zeros(9, dtype=np.float64),
                    angular_velocity=Vec3(x=0.0, y=0.0, z=0.5),
                    angular_velocity_covariance=np.zeros(9, dtype=np.float64),
                    linear_acceleration=Vec3(x=0.0, y=0.0, z=9.81),
                    linear_acceleration_covariance=np.zeros(9, dtype=np.float64),
                )
                w.write(c_imu, 1_250_000_000, ts.serialize_cdr(im, 'sensor_msgs/msg/Imu'))

                # Scan at t=1.5
                sc = LaserScan(
                    header=Header(stamp=Time(sec=1, nanosec=500_000_000), frame_id='laser'),
                    angle_min=-1.0,
                    angle_max=1.0,
                    angle_increment=0.5,
                    time_increment=0.0,
                    scan_time=0.025,
                    range_min=0.05,
                    range_max=10.0,
                    ranges=np.array([1.0, 2.0, 3.0, 4.0, 5.0], dtype=np.float32),
                    intensities=np.array([], dtype=np.float32),
                )
                w.write(
                    c_scan, 1_500_000_000,
                    ts.serialize_cdr(sc, 'sensor_msgs/msg/LaserScan'))

                # GT at t=1.5
                gt_msg = TFMessage(transforms=[
                    TfStamped(
                        header=Header(stamp=Time(sec=1, nanosec=500_000_000), frame_id='gt_map'),
                        child_frame_id='base_link',
                        transform=Transform(
                            translation=Vec3(x=1.0, y=0.0, z=0.0),
                            rotation=Quat(x=0.0, y=0.0, z=0.0, w=1.0),
                        ),
                    ),
                ])
                w.write(
                    c_gt, 1_500_000_000,
                    ts.serialize_cdr(gt_msg, 'tf2_msgs/msg/TFMessage'))

            stats = bag_to_slocds.convert_bag(bag_dir, out_slocds, out_gt=out_gt)
            self.assertEqual(stats['scans'], 1)
            self.assertEqual(stats['imus'], 1)
            self.assertEqual(stats['gt'], 1)

            lines = out_slocds.read_text(encoding='utf-8').splitlines()
            self.assertEqual(len(lines), 2)
            self.assertTrue(lines[0].startswith('IMU 1.250000 -0.500000'))
            scan_toks = lines[1].split()
            self.assertEqual(scan_toks[0], 'SCAN')
            self.assertAlmostEqual(float(scan_toks[1]), 1.5, places=5)
            self.assertAlmostEqual(float(scan_toks[2]), 1.2, places=4)  # 1.0 + 0.2 lever arm

            gt_toks = out_gt.read_text(encoding='utf-8').strip().split()
            self.assertAlmostEqual(float(gt_toks[1]), 1.2, places=4)
            self.assertTrue(math.isfinite(float(gt_toks[7])))


if __name__ == '__main__':
    unittest.main()
