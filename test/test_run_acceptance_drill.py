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

"""Unit tests for tools/run_acceptance_drill.py."""

import importlib.util
import os
import unittest


def _load_module():
    """Load tools/run_acceptance_drill.py dynamically without sys.path pollution."""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    mod_path = os.path.join(root, 'tools', 'run_acceptance_drill.py')
    spec = importlib.util.spec_from_file_location('run_acceptance_drill', mod_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestAcceptanceDrill(unittest.TestCase):
    """Tests for benchmark output parsing and acceptance threshold gates."""

    def setUp(self):
        """Load target module before each test."""
        self.mod = _load_module()

    def test_parse_and_pass_gates(self):
        """Verify valid benchmark metrics pass default production gates."""
        sample = (
            'composed | 19.9mm/6.46ms | 19.8mm/3.31ms\n'
            'A: LocalizerCore + composed mean = 17.6 mm, max = 31.4 mm\n'
            '10% carpet slip +IMU accept = 97.1%\n'
        )
        m = self.mod.parse_benchmark_metrics(sample)
        self.assertAlmostEqual(m['e6_360_ms'], 3.31, places=2)
        self.assertAlmostEqual(m['e9_mean_mm'], 17.6, places=1)
        self.assertAlmostEqual(m['e9_max_mm'], 31.4, places=1)
        self.assertAlmostEqual(m['e10_imu_accept_pct'], 97.1, places=1)
        ok, failures = self.mod.evaluate_gates(m)
        self.assertTrue(ok)
        self.assertEqual(failures, [])

    def test_fail_gates_on_regression(self):
        """Verify latency and accuracy regressions fail production gates."""
        bad = {
            'e6_360_ms': 22.0,
            'e9_mean_mm': 65.0,
            'e9_max_mm': 180.0,
            'e10_imu_accept_pct': 75.0,
        }
        ok, failures = self.mod.evaluate_gates(bad)
        self.assertFalse(ok)
        self.assertEqual(len(failures), 4)


if __name__ == '__main__':
    unittest.main()
