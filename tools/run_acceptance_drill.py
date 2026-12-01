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

"""Production acceptance and endurance benchmark harness for scan_slam."""

import argparse
import json
import math
import os
import platform
import subprocess
import sys
import time


EXPECTED_SCHEMA_VERSION = 1

REQUIRED_UNITS = {
    'e6_360_ms': 'ms',
    'e9_mean_mm': 'mm',
    'e9_max_mm': 'mm',
    'e10_imu_accept_pct': 'pct',
}

REQUIRED_METRICS = tuple(REQUIRED_UNITS.keys())

DEFAULT_GATES = {
    'max_e6_360_ms': 15.0,
    'max_e9_mean_mm': 50.0,
    'max_e9_max_mm': 120.0,
    'min_e10_imu_accept_pct': 90.0,
}

ACCEPTANCE_PREFIX = 'ACCEPTANCE_JSON:'

MAPPER_REQUIRED_UNITS = {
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

MAPPER_REQUIRED_METRICS = tuple(MAPPER_REQUIRED_UNITS.keys())

MAPPER_DEFAULT_GATES = {
    'max_m1_async_ate_mean_mm': 150.0,
    'max_m1_async_ate_max_mm': 350.0,
    'max_m1_async_ms_med': 15.0,
    'max_m2_loop_along_max_mm': 350.0,
    'max_m2_loop_degrade_mm': 30.0,
    'max_m2_loop_ate_mean_mm': 180.0,
    'max_m3_dyn_ghost_pct': 15.0,
    'min_m6_handoff_accept_pct': 95.0,
    'max_m6_handoff_pos_mean_mm': 150.0,
    'max_m7_5cm_ms_p99': 25.0,
    'max_m7_5cm_mapbuild_ms': 600.0,
}

MAPPER_ACCEPTANCE_PREFIX = 'MAPPER_ACCEPTANCE_JSON:'


def _parse_versioned_json_metrics(output_text, prefix, required_units):
    """Extract versioned JSON metrics with strict schema, unit, and finite checks."""
    payload = None
    for line in output_text.splitlines():
        stripped = line.strip()
        if stripped.startswith(prefix):
            raw = stripped[len(prefix):].strip()
            try:
                payload = json.loads(raw)
            except json.JSONDecodeError:
                return {}

    if not isinstance(payload, dict):
        return {}
    if payload.get('schema_version') != EXPECTED_SCHEMA_VERSION:
        return {}

    units = payload.get('units')
    raw_metrics = payload.get('metrics')
    if not isinstance(units, dict) or not isinstance(raw_metrics, dict):
        return {}

    metrics = {}
    for key, expected_unit in required_units.items():
        if units.get(key) != expected_unit:
            continue
        if key not in raw_metrics:
            continue
        val = raw_metrics[key]
        if isinstance(val, bool) or not isinstance(val, (int, float)):
            continue
        val_f = float(val)
        if not math.isfinite(val_f):
            continue
        metrics[key] = val_f
    return metrics


def _validate_required_metrics(metrics, required_keys):
    """Ensure metrics dict contains finite numeric values for every required key."""
    if not isinstance(metrics, dict):
        return ['metrics payload is not a dict']
    failures = []
    for key in required_keys:
        if key not in metrics:
            failures.append(f'missing required metric: {key}')
            continue
        val = metrics[key]
        if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
            failures.append(f'invalid non-finite metric: {key}={val}')
    return failures


def parse_benchmark_metrics(output_text):
    """Extract versioned JSON acceptance metrics from localizer benchmark stdout."""
    return _parse_versioned_json_metrics(output_text, ACCEPTANCE_PREFIX, REQUIRED_UNITS)


def parse_mapper_metrics(output_text):
    """Extract versioned JSON acceptance metrics from mapper benchmark stdout."""
    return _parse_versioned_json_metrics(
        output_text, MAPPER_ACCEPTANCE_PREFIX, MAPPER_REQUIRED_UNITS
    )


def evaluate_gates(metrics, gates=None):
    """Evaluate parsed localizer metrics against production acceptance thresholds."""
    cfg = dict(DEFAULT_GATES)
    if gates:
        cfg.update(gates)

    failures = _validate_required_metrics(metrics, REQUIRED_METRICS)
    if failures:
        return False, failures

    if metrics['e6_360_ms'] > cfg['max_e6_360_ms']:
        failures.append(
            f"e6_360_ms={metrics['e6_360_ms']:.2f} > {cfg['max_e6_360_ms']:.2f}"
        )
    if metrics['e9_mean_mm'] > cfg['max_e9_mean_mm']:
        failures.append(
            f"e9_mean_mm={metrics['e9_mean_mm']:.2f} > {cfg['max_e9_mean_mm']:.2f}"
        )
    if metrics['e9_max_mm'] > cfg['max_e9_max_mm']:
        failures.append(
            f"e9_max_mm={metrics['e9_max_mm']:.2f} > {cfg['max_e9_max_mm']:.2f}"
        )
    if metrics['e10_imu_accept_pct'] < cfg['min_e10_imu_accept_pct']:
        failures.append(
            f"e10_imu_accept_pct={metrics['e10_imu_accept_pct']:.1f} < "
            f"{cfg['min_e10_imu_accept_pct']:.1f}"
        )
    return (len(failures) == 0), failures


def evaluate_mapper_gates(metrics, gates=None):
    """Evaluate parsed mapper metrics against production acceptance thresholds."""
    cfg = dict(MAPPER_DEFAULT_GATES)
    if gates:
        cfg.update(gates)

    failures = _validate_required_metrics(metrics, MAPPER_REQUIRED_METRICS)
    if failures:
        return False, failures

    upper_checks = (
        ('m1_async_ate_mean_mm', 'max_m1_async_ate_mean_mm'),
        ('m1_async_ate_max_mm', 'max_m1_async_ate_max_mm'),
        ('m1_async_ms_med', 'max_m1_async_ms_med'),
        ('m2_loop_along_max_mm', 'max_m2_loop_along_max_mm'),
        ('m2_loop_ate_mean_mm', 'max_m2_loop_ate_mean_mm'),
        ('m3_dyn_ghost_pct', 'max_m3_dyn_ghost_pct'),
        ('m6_handoff_pos_mean_mm', 'max_m6_handoff_pos_mean_mm'),
        ('m7_5cm_ms_p99', 'max_m7_5cm_ms_p99'),
        ('m7_5cm_mapbuild_ms', 'max_m7_5cm_mapbuild_ms'),
    )
    for key, gate_key in upper_checks:
        if metrics[key] > cfg[gate_key]:
            failures.append(f'{key}={metrics[key]:.2f} > {cfg[gate_key]:.2f}')

    if metrics['m6_handoff_accept_pct'] < cfg['min_m6_handoff_accept_pct']:
        failures.append(
            f"m6_handoff_accept_pct={metrics['m6_handoff_accept_pct']:.1f} < "
            f"{cfg['min_m6_handoff_accept_pct']:.1f}"
        )

    max_allowed_loop = metrics['m2_noloop_along_max_mm'] + cfg['max_m2_loop_degrade_mm']
    if metrics['m2_loop_along_max_mm'] > max_allowed_loop:
        failures.append(
            f"m2_loop_along_max_mm={metrics['m2_loop_along_max_mm']:.2f} > "
            f"m2_noloop_along_max_mm+tol={max_allowed_loop:.2f}"
        )
    return (len(failures) == 0), failures


def _run_suite_drill(binary_path, parser_fn, eval_fn, repeat=1, quick=True, output_json=''):
    """Execute a benchmark binary repeat times and evaluate structured acceptance gates."""
    cmd = [binary_path]
    if quick:
        cmd.append('--quick')

    runs = []
    all_passed = True
    for idx in range(max(1, repeat)):
        t0 = time.monotonic()
        proc = subprocess.run(
            cmd, capture_output=True, text=True, check=False
        )
        elapsed_s = time.monotonic() - t0
        metrics = parser_fn(proc.stdout)
        ok_gates, failures = eval_fn(metrics)
        ok = (proc.returncode == 0) and ok_gates
        if not ok:
            all_passed = False
        runs.append({
            'iteration': idx + 1,
            'returncode': proc.returncode,
            'elapsed_s': round(elapsed_s, 3),
            'metrics': metrics,
            'passed': ok,
            'failures': failures,
        })

    report = {
        'host': {
            'machine': platform.machine(),
            'platform': platform.platform(),
            'cpu_count': os.cpu_count(),
        },
        'binary': binary_path,
        'quick': quick,
        'repeat': len(runs),
        'passed': all_passed,
        'runs': runs,
    }
    if output_json:
        with open(output_json, 'w', encoding='utf-8') as f:
            json.dump(report, f, indent=2)
    return report


def run_drill(binary_path, repeat=1, quick=True, output_json=''):
    """Execute localizer benchmark binary repeat times and generate acceptance report."""
    return _run_suite_drill(
        binary_path,
        parse_benchmark_metrics,
        evaluate_gates,
        repeat=repeat,
        quick=quick,
        output_json=output_json,
    )


def run_mapper_drill(binary_path, repeat=1, quick=True, output_json=''):
    """Execute mapper benchmark binary repeat times and generate acceptance report."""
    return _run_suite_drill(
        binary_path,
        parse_mapper_metrics,
        evaluate_mapper_gates,
        repeat=repeat,
        quick=quick,
        output_json=output_json,
    )


def main(argv=None):
    """CLI entry point for production acceptance drill."""
    parser = argparse.ArgumentParser(
        description='Run scan_slam production acceptance and endurance drill.'
    )
    parser.add_argument(
        '--binary', default='',
        help='Path to scan_slam_benchmark executable',
    )
    parser.add_argument(
        '--mapper-binary', default='',
        help='Path to scan_mapper_benchmark executable',
    )
    parser.add_argument(
        '--repeat', type=int, default=1,
        help='Number of consecutive benchmark iterations for endurance check',
    )
    parser.add_argument(
        '--full', action='store_true',
        help='Run full benchmark instead of --quick',
    )
    parser.add_argument(
        '--output-json', default='',
        help='Optional path to write JSON acceptance report',
    )
    args = parser.parse_args(argv)
    if not args.binary and not args.mapper_binary:
        parser.error('at least one of --binary or --mapper-binary is required')

    quick = not args.full
    loc_report = None
    map_report = None
    if args.binary:
        loc_report = run_drill(args.binary, repeat=args.repeat, quick=quick)
    if args.mapper_binary:
        map_report = run_mapper_drill(args.mapper_binary, repeat=args.repeat, quick=quick)

    if loc_report and map_report:
        overall_passed = loc_report['passed'] and map_report['passed']
        combined = {
            'host': loc_report['host'],
            'quick': quick,
            'repeat': args.repeat,
            'passed': overall_passed,
            'localizer': loc_report,
            'mapper': map_report,
        }
    else:
        combined = loc_report if loc_report is not None else map_report
        overall_passed = combined['passed']

    if args.output_json:
        with open(args.output_json, 'w', encoding='utf-8') as f:
            json.dump(combined, f, indent=2)

    status = 'PASS' if overall_passed else 'FAIL'
    arch = combined['host']['machine']
    print(f'[acceptance] {status} ({args.repeat} run(s), arch={arch})')
    return 0 if overall_passed else 1


if __name__ == '__main__':
    sys.exit(main())
