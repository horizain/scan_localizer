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
import json
import math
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


def _make_payload(overrides=None, unit_overrides=None, schema_version=1):
    """Build a versioned ACCEPTANCE_JSON stdout line."""
    units = {
        'e6_360_ms': 'ms',
        'e9_mean_mm': 'mm',
        'e9_max_mm': 'mm',
        'e10_imu_accept_pct': 'pct',
    }
    if unit_overrides:
        units.update(unit_overrides)
    metrics = {
        'e6_360_ms': 1.601,
        'e9_mean_mm': 17.5,
        'e9_max_mm': 33.4,
        'e10_imu_accept_pct': 100.0,
    }
    if overrides:
        metrics.update(overrides)
    body = {
        'schema_version': schema_version,
        'units': units,
        'metrics': metrics,
    }
    return 'ACCEPTANCE_JSON: ' + json.dumps(body) + '\n'


def _make_mapper_payload(overrides=None, unit_overrides=None, schema_version=1):
    """Build a versioned MAPPER_ACCEPTANCE_JSON stdout line."""
    units = {
        'm1_async_ate_mean_mm': 'mm',
        'm1_async_ate_max_mm': 'mm',
        'm1_async_ms_med': 'ms',
        'm2_noloop_along_max_mm': 'mm',
        'm2_loop_along_max_mm': 'mm',
        'm2_loop_ate_mean_mm': 'mm',
        'm3_dyn_ghost_pct': 'pct',
        'm6_handoff_accept_pct': 'pct',
        'm6_handoff_pos_mean_mm': 'mm',
        'm7_5cm_ms_p99': 'ms',
        'm7_5cm_mapbuild_ms': 'ms',
    }
    if unit_overrides:
        units.update(unit_overrides)
    metrics = {
        'm1_async_ate_mean_mm': 61.8,
        'm1_async_ate_max_mm': 142.3,
        'm1_async_ms_med': 2.03,
        'm2_noloop_along_max_mm': 278.0,
        'm2_loop_along_max_mm': 217.5,
        'm2_loop_ate_mean_mm': 108.2,
        'm3_dyn_ghost_pct': 0.0,
        'm6_handoff_accept_pct': 100.0,
        'm6_handoff_pos_mean_mm': 81.9,
        'm7_5cm_ms_p99': 4.34,
        'm7_5cm_mapbuild_ms': 165.7,
    }
    if overrides:
        metrics.update(overrides)
    body = {
        'schema_version': schema_version,
        'units': units,
        'metrics': metrics,
    }
    return 'MAPPER_ACCEPTANCE_JSON: ' + json.dumps(body) + '\n'


class TestAcceptanceDrill(unittest.TestCase):
    """Tests for localizer and mapper benchmark parsing and acceptance gates."""

    def setUp(self):
        """Load target module before each test."""
        self.mod = _load_module()

    def test_parse_and_pass_gates(self):
        """Verify valid versioned JSON metrics pass default production gates."""
        sample = 'header\n' + _make_payload() + 'benchmark done.\n'
        m = self.mod.parse_benchmark_metrics(sample)
        self.assertAlmostEqual(m['e6_360_ms'], 1.601, places=3)
        self.assertAlmostEqual(m['e9_mean_mm'], 17.5, places=1)
        self.assertAlmostEqual(m['e9_max_mm'], 33.4, places=1)
        self.assertAlmostEqual(m['e10_imu_accept_pct'], 100.0, places=1)
        ok, failures = self.mod.evaluate_gates(m)
        self.assertTrue(ok)
        self.assertEqual(failures, [])

    def test_empty_output_fails_gates(self):
        """Verify missing JSON or unparseable output never passes silently."""
        m = self.mod.parse_benchmark_metrics('benchmark done.\n')
        self.assertEqual(m, {})
        ok, failures = self.mod.evaluate_gates(m)
        self.assertFalse(ok)
        self.assertEqual(len(failures), len(self.mod.REQUIRED_METRICS))

    def test_deleting_any_required_metric_fails_gates(self):
        """Verify removing any single required metric causes gate failure."""
        base = {
            'e6_360_ms': 1.6,
            'e9_mean_mm': 17.5,
            'e9_max_mm': 33.4,
            'e10_imu_accept_pct': 100.0,
        }
        for key in self.mod.REQUIRED_METRICS:
            partial = dict(base)
            del partial[key]
            ok, failures = self.mod.evaluate_gates(partial)
            self.assertFalse(ok, f'missing {key} must fail')
            self.assertTrue(any(key in f for f in failures))

    def test_rejects_bad_schema_units_or_non_finite(self):
        """Verify schema mismatch, unit mismatch, and non-finite values fail."""
        bad_schema = self.mod.parse_benchmark_metrics(_make_payload(schema_version=99))
        self.assertEqual(bad_schema, {})
        ok, _ = self.mod.evaluate_gates(bad_schema)
        self.assertFalse(ok)

        bad_unit = self.mod.parse_benchmark_metrics(
            _make_payload(unit_overrides={'e9_mean_mm': 'm'})
        )
        self.assertNotIn('e9_mean_mm', bad_unit)
        ok, _ = self.mod.evaluate_gates(bad_unit)
        self.assertFalse(ok)

        bad_nan = {
            'e6_360_ms': math.nan,
            'e9_mean_mm': 17.5,
            'e9_max_mm': 33.4,
            'e10_imu_accept_pct': 100.0,
        }
        ok, failures = self.mod.evaluate_gates(bad_nan)
        self.assertFalse(ok)
        self.assertTrue(any('non-finite' in f for f in failures))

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

    def test_mapper_parse_and_pass_gates(self):
        """Verify valid versioned mapper JSON metrics pass default gates."""
        sample = 'header\n' + _make_mapper_payload() + 'mapper benchmark done.\n'
        m = self.mod.parse_mapper_metrics(sample)
        self.assertAlmostEqual(m['m1_async_ate_mean_mm'], 61.8, places=1)
        self.assertAlmostEqual(m['m2_loop_along_max_mm'], 217.5, places=1)
        self.assertAlmostEqual(m['m7_5cm_mapbuild_ms'], 165.7, places=1)
        ok, failures = self.mod.evaluate_mapper_gates(m)
        self.assertTrue(ok)
        self.assertEqual(failures, [])

    def test_mapper_deleting_any_required_metric_fails_gates(self):
        """Verify removing any single required mapper metric causes gate failure."""
        base = self.mod.parse_mapper_metrics(_make_mapper_payload())
        for key in self.mod.MAPPER_REQUIRED_METRICS:
            partial = dict(base)
            del partial[key]
            ok, failures = self.mod.evaluate_mapper_gates(partial)
            self.assertFalse(ok, f'missing {key} must fail')
            self.assertTrue(any(key in f for f in failures))

    def test_mapper_rejects_bad_schema_units_or_corridor_negative_gain(self):
        """Verify bad schema/units and corridor loop negative gain fail mapper gates."""
        bad_schema = self.mod.parse_mapper_metrics(_make_mapper_payload(schema_version=2))
        self.assertEqual(bad_schema, {})
        ok, _ = self.mod.evaluate_mapper_gates(bad_schema)
        self.assertFalse(ok)

        bad_unit = self.mod.parse_mapper_metrics(
            _make_mapper_payload(unit_overrides={'m7_5cm_mapbuild_ms': 's'})
        )
        self.assertNotIn('m7_5cm_mapbuild_ms', bad_unit)
        ok, _ = self.mod.evaluate_mapper_gates(bad_unit)
        self.assertFalse(ok)

        # Corridor loop negative gain: loop along_max 310mm vs no-loop 250mm (> +30mm tol)
        neg_gain = self.mod.parse_mapper_metrics(
            _make_mapper_payload(
                overrides={
                    'm2_noloop_along_max_mm': 250.0,
                    'm2_loop_along_max_mm': 310.0,
                }
            )
        )
        ok, failures = self.mod.evaluate_mapper_gates(neg_gain)
        self.assertFalse(ok)
        self.assertTrue(any('m2_noloop_along_max_mm+tol' in f for f in failures))

    def test_live_benchmark_binary_when_configured(self):
        """Verify actual scan_slam_benchmark --quick output passes acceptance drill."""
        bin_path = os.environ.get('SCAN_SLAM_BENCHMARK_BIN', '')
        if not bin_path:
            self.skipTest('SCAN_SLAM_BENCHMARK_BIN not set')
        report = self.mod.run_drill(bin_path, repeat=1, quick=True)
        self.assertTrue(report['passed'], f"Acceptance drill failed: {report['runs']}")
        metrics = report['runs'][0]['metrics']
        for key in self.mod.REQUIRED_METRICS:
            self.assertIn(key, metrics)

    def test_live_mapper_benchmark_binary_when_configured(self):
        """Verify actual scan_mapper_benchmark --quick output passes acceptance drill."""
        bin_path = os.environ.get('SCAN_SLAM_MAPPER_BENCHMARK_BIN', '')
        if not bin_path:
            self.skipTest('SCAN_SLAM_MAPPER_BENCHMARK_BIN not set')
        report = self.mod.run_mapper_drill(bin_path, repeat=1, quick=True)
        self.assertTrue(report['passed'], f"Mapper acceptance drill failed: {report['runs']}")
        metrics = report['runs'][0]['metrics']
        for key in self.mod.MAPPER_REQUIRED_METRICS:
            self.assertIn(key, metrics)


if __name__ == '__main__':
    unittest.main()
