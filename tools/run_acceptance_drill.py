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


def parse_benchmark_metrics(output_text):
    """Extract versioned JSON acceptance metrics from benchmark stdout."""
    payload = None
    for line in output_text.splitlines():
        stripped = line.strip()
        if stripped.startswith(ACCEPTANCE_PREFIX):
            raw = stripped[len(ACCEPTANCE_PREFIX):].strip()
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
    for key, expected_unit in REQUIRED_UNITS.items():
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


def evaluate_gates(metrics, gates=None):
    """Evaluate parsed metrics against production acceptance thresholds."""
    cfg = dict(DEFAULT_GATES)
    if gates:
        cfg.update(gates)

    failures = []
    if not isinstance(metrics, dict):
        return False, ['metrics payload is not a dict']

    for key in REQUIRED_METRICS:
        if key not in metrics:
            failures.append(f'missing required metric: {key}')
            continue
        val = metrics[key]
        if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
            failures.append(f'invalid non-finite metric: {key}={val}')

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


def run_drill(binary_path, repeat=1, quick=True, output_json=''):
    """Execute benchmark binary repeat times and generate acceptance report."""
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
        metrics = parse_benchmark_metrics(proc.stdout)
        ok_gates, failures = evaluate_gates(metrics)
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


def main(argv=None):
    """CLI entry point for production acceptance drill."""
    parser = argparse.ArgumentParser(
        description='Run scan_slam production acceptance and endurance drill.'
    )
    parser.add_argument(
        '--binary', required=True,
        help='Path to scan_slam_benchmark executable',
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
    report = run_drill(
        args.binary,
        repeat=args.repeat,
        quick=(not args.full),
        output_json=args.output_json,
    )
    status = 'PASS' if report['passed'] else 'FAIL'
    print(f"[acceptance] {status} ({report['repeat']} run(s), arch={report['host']['machine']})")
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
