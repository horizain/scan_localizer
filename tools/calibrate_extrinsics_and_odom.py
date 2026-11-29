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

"""Offline & factory-line 2D LiDAR extrinsic and odometry scale calibrator."""

import argparse
import csv
import json
import math
import sys
import time


DEFAULT_TOLERANCES = {
    'max_abs_laser_xy_mm': 20.0,
    'max_abs_laser_theta_deg': 1.5,
    'max_linear_scale_err_pct': 3.0,
    'max_angular_scale_err_pct': 3.0,
    'min_turning_samples': 10,
}


def load_motion_pairs_csv(csv_path):
    """Load synchronized (odom_dx, odom_dy, odom_dtheta, scan_dx, scan_dy, scan_dtheta) rows."""
    rows = []
    with open(csv_path, 'r', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append({
                'odom_dx': float(row['odom_dx']),
                'odom_dy': float(row['odom_dy']),
                'odom_dtheta': float(row['odom_dtheta']),
                'scan_dx': float(row['scan_dx']),
                'scan_dy': float(row['scan_dy']),
                'scan_dtheta': float(row['scan_dtheta']),
            })
    return rows


def _solve_3x3(mat, rhs):
    """Solve 3x3 linear system using Gaussian elimination with partial pivoting."""
    a = [list(r) + [rhs[i]] for i, r in enumerate(mat)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(a[r][col]))
        if abs(a[piv][col]) < 1e-12:
            return None
        a[col], a[piv] = a[piv], a[col]
        div = a[col][col]
        for j in range(col, 4):
            a[col][j] /= div
        for r in range(3):
            if r == col:
                continue
            fac = a[r][col]
            for j in range(col, 4):
                a[r][j] -= fac * a[col][j]
    return [a[0][3], a[1][3], a[2][3]]


def calibrate_from_pairs(rows, nominal_x=0.0, nominal_y=0.0, nominal_theta=0.0):
    """Estimate odom linear/angular scales and 2D laser extrinsic (x, y, theta)."""
    # 1) Odom angular scale from turning segments
    num_w = 0.0
    den_w = 0.0
    turning_cnt = 0
    for r in rows:
        ow = r['odom_dtheta']
        sw = r['scan_dtheta']
        if abs(ow) >= 0.02:
            num_w += ow * sw
            den_w += ow * ow
            turning_cnt += 1
    odom_angular_scale = (num_w / den_w) if den_w > 1e-9 else 1.0

    # 2) Odom linear scale from straight-dominant segments (|dtheta| < 0.02 rad)
    num_v = 0.0
    den_v = 0.0
    for r in rows:
        ds_o = math.hypot(r['odom_dx'], r['odom_dy'])
        ds_s = math.hypot(r['scan_dx'], r['scan_dy'])
        if ds_o >= 0.02 and abs(r['odom_dtheta']) < 0.02:
            num_v += ds_o * ds_s
            den_v += ds_o * ds_o
    odom_linear_scale = (num_v / den_v) if den_v > 1e-9 else 1.0

    # 3) Solve 2D hand-eye SE(2) extrinsic T_bl = (lx, ly, lth) via Gauss-Newton
    #    Relation: R(lth) * t_scan = (R(dth_o) - I) * [lx, ly]^T + t_odom_scaled
    lx = nominal_x
    ly = nominal_y
    lth = nominal_theta
    for _ in range(15):
        jtj = [[1e-6, 0.0, 0.0], [0.0, 1e-6, 0.0], [0.0, 0.0, 1e-6]]
        jtr = [0.0, 0.0, 0.0]
        c_l = math.cos(lth)
        s_l = math.sin(lth)
        for r in rows:
            dth = r['odom_dtheta'] * odom_angular_scale
            ox = r['odom_dx'] * odom_linear_scale
            oy = r['odom_dy'] * odom_linear_scale
            sx = r['scan_dx']
            sy = r['scan_dy']
            c_o = math.cos(dth)
            s_o = math.sin(dth)

            # Residual e = (R(dth)-I)*[lx,ly] + [ox,oy] - R(lth)*[sx,sy]
            ex = (c_o - 1.0) * lx - s_o * ly + ox - (c_l * sx - s_l * sy)
            ey = s_o * lx + (c_o - 1.0) * ly + oy - (s_l * sx + c_l * sy)

            # Jacobian rows for ex and ey w.r.t [lx, ly, lth]
            jx = [c_o - 1.0, -s_o, s_l * sx + c_l * sy]
            jy = [s_o, c_o - 1.0, -c_l * sx + s_l * sy]
            for a_i in range(3):
                jtr[a_i] -= jx[a_i] * ex + jy[a_i] * ey
                for b_i in range(3):
                    jtj[a_i][b_i] += jx[a_i] * jx[b_i] + jy[a_i] * jy[b_i]
        step = _solve_3x3(jtj, jtr)
        if step is None:
            break
        lx += step[0]
        ly += step[1]
        lth += step[2]
        if max(abs(step[0]), abs(step[1]), abs(step[2])) < 1e-9:
            break

    # Compute RMS residual after convergence
    sq_err = 0.0
    c_l = math.cos(lth)
    s_l = math.sin(lth)
    for r in rows:
        dth = r['odom_dtheta'] * odom_angular_scale
        ox = r['odom_dx'] * odom_linear_scale
        oy = r['odom_dy'] * odom_linear_scale
        c_o = math.cos(dth)
        s_o = math.sin(dth)
        ex = (c_o - 1.0) * lx - s_o * ly + ox - (c_l * r['scan_dx'] - s_l * r['scan_dy'])
        ey = s_o * lx + (c_o - 1.0) * ly + oy - (s_l * r['scan_dx'] + c_l * r['scan_dy'])
        sq_err += ex * ex + ey * ey
    rms_m = math.sqrt(sq_err / max(1, len(rows)))

    return {
        'samples': len(rows),
        'turning_samples': turning_cnt,
        'odom_linear_scale': odom_linear_scale,
        'odom_angular_scale': odom_angular_scale,
        'laser_x': lx,
        'laser_y': ly,
        'laser_theta': lth,
        'delta_laser_x_mm': (lx - nominal_x) * 1000.0,
        'delta_laser_y_mm': (ly - nominal_y) * 1000.0,
        'delta_laser_theta_deg': math.degrees(lth - nominal_theta),
        'rms_residual_mm': rms_m * 1000.0,
    }


def evaluate_factory_gate(result, tolerances=None):
    """Evaluate calibration result against mechanical-rework factory tolerances."""
    tol = dict(DEFAULT_TOLERANCES)
    if tolerances:
        tol.update(tolerances)
    failures = []
    if result['turning_samples'] < tol['min_turning_samples']:
        failures.append(
            f"insufficient turning excitation ({result['turning_samples']} < "
            f"{tol['min_turning_samples']})"
        )
    xy_err = math.hypot(result['delta_laser_x_mm'], result['delta_laser_y_mm'])
    if xy_err > tol['max_abs_laser_xy_mm']:
        failures.append(
            f"laser_xy_offset={xy_err:.1f}mm > {tol['max_abs_laser_xy_mm']:.1f}mm"
        )
    if abs(result['delta_laser_theta_deg']) > tol['max_abs_laser_theta_deg']:
        failures.append(
            f"laser_theta_offset={result['delta_laser_theta_deg']:.2f}deg > "
            f"{tol['max_abs_laser_theta_deg']:.2f}deg"
        )
    lin_err_pct = abs(result['odom_linear_scale'] - 1.0) * 100.0
    if lin_err_pct > tol['max_linear_scale_err_pct']:
        failures.append(
            f"odom_linear_scale_err={lin_err_pct:.2f}% > {tol['max_linear_scale_err_pct']:.2f}%"
        )
    ang_err_pct = abs(result['odom_angular_scale'] - 1.0) * 100.0
    if ang_err_pct > tol['max_angular_scale_err_pct']:
        failures.append(
            f"odom_angular_scale_err={ang_err_pct:.2f}% > {tol['max_angular_scale_err_pct']:.2f}%"
        )
    return (len(failures) == 0), failures


def write_site_override_yaml(path, result, sn=''):
    """Export calibrated laser extrinsics into a site_override.yaml fragment."""
    content = (
        f"# Auto-generated factory calibration override (SN={sn or 'unknown'})\n"
        f"# odom_linear_scale={result['odom_linear_scale']:.5f}, "
        f"odom_angular_scale={result['odom_angular_scale']:.5f}\n"
        '/**:\n'
        '  ros__parameters:\n'
        f"    laser_x: {result['laser_x']:.5f}\n"
        f"    laser_y: {result['laser_y']:.5f}\n"
        f"    laser_theta: {result['laser_theta']:.6f}\n"
    )
    with open(path, 'w', encoding='utf-8') as f:
        f.write(content)


def main(argv=None):
    """CLI entry point for factory extrinsic & odometry calibration."""
    parser = argparse.ArgumentParser(
        description='Calibrate 2D LiDAR extrinsics and odom scale with factory PASS/FAIL gate.'
    )
    parser.add_argument('--csv', required=True, help='Input synchronized motion pairs CSV')
    parser.add_argument('--sn', default='', help='Robot serial number for traceability')
    parser.add_argument('--nominal-x', type=float, default=0.0)
    parser.add_argument('--nominal-y', type=float, default=0.0)
    parser.add_argument('--nominal-theta', type=float, default=0.0)
    parser.add_argument('--output-json', default='', help='Optional JSON certificate path')
    parser.add_argument('--output-yaml', default='', help='Optional site_override.yaml path')
    args = parser.parse_args(argv)

    rows = load_motion_pairs_csv(args.csv)
    res = calibrate_from_pairs(
        rows,
        nominal_x=args.nominal_x,
        nominal_y=args.nominal_y,
        nominal_theta=args.nominal_theta,
    )
    passed, failures = evaluate_factory_gate(res)
    cert = {
        'sn': args.sn,
        'timestamp_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
        'passed': passed,
        'failures': failures,
        'calibration': res,
    }
    if args.output_json:
        with open(args.output_json, 'w', encoding='utf-8') as f:
            json.dump(cert, f, indent=2)
    if args.output_yaml and passed:
        write_site_override_yaml(args.output_yaml, res, sn=args.sn)

    status = 'PASS' if passed else 'FAIL'
    print(
        f"[calibration] {status} SN={args.sn or 'n/a'} "
        f"laser=({res['laser_x']:.4f}, {res['laser_y']:.4f}, {res['laser_theta']:.4f}rad) "
        f"scales=(lin={res['odom_linear_scale']:.4f}, ang={res['odom_angular_scale']:.4f}) "
        f"rms={res['rms_residual_mm']:.2f}mm"
    )
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
