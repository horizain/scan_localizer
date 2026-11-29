#!/usr/bin/env python3
# Copyright 2026 ruijianding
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

"""Unit tests for tools/calibrate_extrinsics_and_odom.py."""

import importlib.util
import math
import os
import tempfile
import unittest


def _load_module():
    """Load tools/calibrate_extrinsics_and_odom.py dynamically."""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    mod_path = os.path.join(root, 'tools', 'calibrate_extrinsics_and_odom.py')
    spec = importlib.util.spec_from_file_location('calibrate_extrinsics_and_odom', mod_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _make_synthetic_pairs(lx, ly, lth, lin_scale, ang_scale):
    """Generate synthetic figure-8 odom/scan incremental motion pairs."""
    rows = []
    c_l = math.cos(lth)
    s_l = math.sin(lth)
    motions = [
        (0.20, 0.0, 0.0),
        (0.18, 0.0, 0.15),
        (0.18, 0.0, -0.15),
        (0.0, 0.0, 0.25),
        (0.0, 0.0, -0.25),
    ]
    for _ in range(5):
        for true_dx, true_dy, true_dth in motions:
            c_o = math.cos(true_dth)
            s_o = math.sin(true_dth)
            # R(lth) * t_scan = (R(true_dth) - I) * [lx, ly] + [true_dx, true_dy]
            rhs_x = (c_o - 1.0) * lx - s_o * ly + true_dx
            rhs_y = s_o * lx + (c_o - 1.0) * ly + true_dy
            scan_dx = c_l * rhs_x + s_l * rhs_y
            scan_dy = -s_l * rhs_x + c_l * rhs_y
            rows.append({
                'odom_dx': true_dx / lin_scale,
                'odom_dy': true_dy / lin_scale,
                'odom_dtheta': true_dth / ang_scale,
                'scan_dx': scan_dx,
                'scan_dy': scan_dy,
                'scan_dtheta': true_dth,
            })
    return rows


class TestCalibrateExtrinsicsAndOdom(unittest.TestCase):
    """Tests for extrinsic & odometry scale solver and factory tolerance gates."""

    def setUp(self):
        """Load target calibration module."""
        self.mod = _load_module()

    def test_recovers_ground_truth_and_passes_gate(self):
        """Verify solver recovers scales and 2D extrinsics within tight bounds."""
        rows = _make_synthetic_pairs(
            lx=0.258, ly=-0.006, lth=0.012, lin_scale=1.015, ang_scale=0.985
        )
        res = self.mod.calibrate_from_pairs(
            rows, nominal_x=0.250, nominal_y=0.0, nominal_theta=0.0
        )
        self.assertAlmostEqual(res['odom_linear_scale'], 1.015, places=3)
        self.assertAlmostEqual(res['odom_angular_scale'], 0.985, places=3)
        self.assertAlmostEqual(res['laser_x'], 0.258, places=3)
        self.assertAlmostEqual(res['laser_y'], -0.006, places=3)
        self.assertAlmostEqual(res['laser_theta'], 0.012, places=3)
        self.assertLess(res['rms_residual_mm'], 0.5)

        ok, failures = self.mod.evaluate_factory_gate(res)
        self.assertTrue(ok)
        self.assertEqual(failures, [])

        with tempfile.TemporaryDirectory() as td:
            yp = os.path.join(td, 'site_override.yaml')
            self.mod.write_site_override_yaml(yp, res, sn='AMR-001')
            with open(yp, encoding='utf-8') as yf:
                content = yf.read()
            self.assertIn('laser_x: 0.25800', content)
            self.assertIn('SN=AMR-001', content)

    def test_rejects_excessive_mechanical_misalignment(self):
        """Verify 3 deg laser yaw error triggers factory rework FAIL."""
        rows = _make_synthetic_pairs(
            lx=0.250, ly=0.0, lth=math.radians(3.0), lin_scale=1.0, ang_scale=1.0
        )
        res = self.mod.calibrate_from_pairs(
            rows, nominal_x=0.250, nominal_y=0.0, nominal_theta=0.0
        )
        ok, failures = self.mod.evaluate_factory_gate(res)
        self.assertFalse(ok)
        self.assertTrue(any('laser_theta_offset' in f for f in failures))


if __name__ == '__main__':
    unittest.main()
