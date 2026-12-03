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
"""Offline inspector, CRC32 verifier, and diagnostic CSV exporter for SLOCRAW1 recordings."""

from __future__ import annotations

import argparse
from collections import Counter
import csv
import json
import struct
import sys
from typing import Any
import zlib

MAGIC = b'SLOCRAW1'
FILE_HEADER_FMT = '<8sHHI'
FILE_HEADER_SIZE = struct.calcsize(FILE_HEADER_FMT)
REC_HEADER_FMT = '<BBHI'
REC_HEADER_SIZE = struct.calcsize(REC_HEADER_FMT)
CRC_SIZE = 4

REC_META = 1
REC_ODOM = 2
REC_IMU = 3
REC_RAW_SCAN = 4
REC_MAPPER_RESULT = 5
REC_LOCALIZER_RESULT = 6
REC_FAULT = 7

FLAG_HAVE_ODOM = 1 << 0
FLAG_HAS_INTENSITIES = 1 << 1
FLAG_HAS_REL_TIMES = 1 << 2
FLAG_HAS_ORIGINS = 1 << 3
FLAG_HAS_SENSOR_IDS = 1 << 4

FAULT_SOURCE_NAMES = {
    0: 'UNKNOWN',
    1: 'LOCALIZER',
    2: 'MAPPER',
    3: 'SENSOR',
    4: 'SYSTEM',
}
FAULT_SEVERITY_NAMES = {
    0: 'INFO',
    1: 'WARN',
    2: 'ERROR',
    3: 'CRITICAL',
}
LOC_STATE_NAMES = {
    0: 'UNINIT',
    1: 'TRACKING',
    2: 'GLOBAL',
    3: 'LOST',
    4: 'DEGRADED',
}


def _read_str(buf: bytes, off: int) -> tuple[str, int]:
    if off + 4 > len(buf):
        raise ValueError('truncated string length')
    (n,) = struct.unpack_from('<I', buf, off)
    off += 4
    if off + n > len(buf):
        raise ValueError('truncated string payload')
    return buf[off:off + n].decode('utf-8', errors='replace'), off + n


def parse_slocraw(path: str) -> dict[str, Any]:
    """Parse and CRC32-verify a SLOCRAW1 recording file."""
    with open(path, 'rb') as f:
        data = f.read()
    if len(data) < FILE_HEADER_SIZE:
        raise ValueError('file too small for SLOCRAW1 header')
    magic, version, _flags, _res = struct.unpack_from(FILE_HEADER_FMT, data, 0)
    if magic != MAGIC:
        raise ValueError(f'invalid magic: {magic!r}, expected {MAGIC!r}')

    result: dict[str, Any] = {
        'version': version,
        'metas': [],
        'odoms': [],
        'imus': [],
        'scans': [],
        'mapper_results': [],
        'localizer_results': [],
        'faults': [],
        'total_records': 0,
        'crc_errors': 0,
        'truncated_tail': False,
    }

    off = FILE_HEADER_SIZE
    nbytes = len(data)
    while off < nbytes:
        if off + REC_HEADER_SIZE > nbytes:
            result['truncated_tail'] = True
            break
        rtype, rflags, _rres, plen = struct.unpack_from(REC_HEADER_FMT, data, off)
        frame_end = off + REC_HEADER_SIZE + plen + CRC_SIZE
        if frame_end > nbytes:
            result['truncated_tail'] = True
            break
        frame_wo_crc = data[off:off + REC_HEADER_SIZE + plen]
        (stored_crc,) = struct.unpack_from('<I', data, off + REC_HEADER_SIZE + plen)
        calc_crc = zlib.crc32(frame_wo_crc) & 0xFFFFFFFF
        off = frame_end
        if calc_crc != stored_crc:
            result['crc_errors'] += 1
            continue

        payload = frame_wo_crc[REC_HEADER_SIZE:]
        poff = 0
        try:
            if rtype == REC_META:
                k, poff = _read_str(payload, poff)
                v, poff = _read_str(payload, poff)
                result['metas'].append((k, v))
            elif rtype == REC_ODOM:
                stamp, x, y, th, vx, vy, wz = struct.unpack_from('<ddddfff', payload, poff)
                result['odoms'].append({
                    'stamp_s': stamp, 'x': x, 'y': y, 'theta': th,
                    'vx': vx, 'vy': vy, 'wz': wz,
                })
            elif rtype == REC_IMU:
                stamp, wz = struct.unpack_from('<dd', payload, poff)
                result['imus'].append({'stamp_s': stamp, 'wz': wz})
            elif rtype == REC_RAW_SCAN:
                stamp, ox, oy, oth, npts = struct.unpack_from('<ddddI', payload, poff)
                poff += 36
                xy_bytes = npts * 8
                poff += xy_bytes
                has_int = bool(rflags & FLAG_HAS_INTENSITIES)
                has_rt = bool(rflags & FLAG_HAS_REL_TIMES)
                has_ori = bool(rflags & FLAG_HAS_ORIGINS)
                has_sid = bool(rflags & FLAG_HAS_SENSOR_IDS)
                if has_int:
                    poff += npts * 4
                if has_rt:
                    poff += npts * 4
                if has_ori:
                    poff += npts * 8
                if has_sid:
                    poff += npts
                if poff > len(payload):
                    raise ValueError('raw scan payload overrun')
                result['scans'].append({
                    'stamp_s': stamp,
                    'have_odom': bool(rflags & FLAG_HAVE_ODOM),
                    'odom_x': ox, 'odom_y': oy, 'odom_theta': oth,
                    'num_points': npts,
                    'has_intensities': has_int,
                    'has_rel_times': has_rt,
                    'has_origins': has_ori,
                    'has_sensor_ids': has_sid,
                })
            elif rtype == REC_MAPPER_RESULT:
                vals = struct.unpack_from('<dddddddfffffiIIIIIIB', payload, poff)
                bflags = vals[19]
                result['mapper_results'].append({
                    'stamp_s': vals[0],
                    'pose_x': vals[1], 'pose_y': vals[2], 'pose_theta': vals[3],
                    'm2o_x': vals[4], 'm2o_y': vals[5], 'm2o_theta': vals[6],
                    'match_score': vals[7], 'match_inlier_ratio': vals[8],
                    'known_overlap_ratio': vals[9], 'match_cpu_ms': vals[10],
                    'gyro_bias': vals[11], 'keyframe_id': vals[12],
                    'num_keyframes': vals[13], 'num_finished_submaps': vals[14],
                    'num_loop_closures': vals[15], 'new_loop_closures': vals[16],
                    'consecutive_match_failures': vals[17], 'fault_flags': vals[18],
                    'keyframe_inserted': bool(bflags & 1),
                    'match_accepted': bool(bflags & 2),
                    'map_write_allowed': bool(bflags & 4),
                })
            elif rtype == REC_LOCALIZER_RESULT:
                vals = struct.unpack_from('<dddddddfffffffffffiIBH', payload, poff)
                bflags = vals[21]
                result['localizer_results'].append({
                    'stamp_s': vals[0],
                    'pose_x': vals[1], 'pose_y': vals[2], 'pose_theta': vals[3],
                    'm2o_x': vals[4], 'm2o_y': vals[5], 'm2o_theta': vals[6],
                    'score': vals[7], 'inlier_ratio': vals[8],
                    'raw_score': vals[9], 'raw_inlier': vals[10],
                    'wall_visibility': vals[11], 'frontier_visibility': vals[12],
                    'short_ratio': vals[13], 'frontier_ratio': vals[14],
                    'mahal_dist': vals[15], 'match_cpu_ms': vals[16],
                    'gyro_bias': vals[17], 'reject_streak': vals[18],
                    'reject_flags': vals[19],
                    'state': LOC_STATE_NAMES.get(vals[20], str(vals[20])),
                    'accepted': bool(bflags & 1),
                    'fine_on': bool(bflags & 2),
                    'odom_jump': bool(bflags & 4),
                    'kidnap_triggered': bool(bflags & 8),
                    'ekf_solve_failed': bool(bflags & 16),
                    'ekf_update_clamped': bool(bflags & 32),
                    'gyro_bias_saturated': bool(bflags & 64),
                    'global_timeout_lost': bool(bflags & 128),
                })
            elif rtype == REC_FAULT:
                stamp, src_u, sev_u, code_u, val, thr = struct.unpack_from(
                    '<dBBHdd', payload, poff)
                msg, poff = _read_str(payload, poff + 28)
                result['faults'].append({
                    'stamp_s': stamp,
                    'source': FAULT_SOURCE_NAMES.get(src_u, str(src_u)),
                    'severity': FAULT_SEVERITY_NAMES.get(sev_u, str(sev_u)),
                    'code': code_u,
                    'value': val,
                    'threshold': thr,
                    'message': msg,
                })
            result['total_records'] += 1
        except (struct.error, ValueError):
            result['crc_errors'] += 1
    return result


def build_summary(rec: dict[str, Any]) -> dict[str, Any]:
    """Compute high-level integrity, timing, and fault summary from parsed SLOCRAW1."""
    scans = rec['scans']
    dts = [
        scans[i]['stamp_s'] - scans[i - 1]['stamp_s']
        for i in range(1, len(scans))
    ]
    dur = (scans[-1]['stamp_s'] - scans[0]['stamp_s']) if len(scans) >= 2 else 0.0
    fault_by_sev = Counter(f['severity'] for f in rec['faults'])
    fault_by_code = Counter(f['code'] for f in rec['faults'])
    return {
        'format': 'SLOCRAW1',
        'version': rec['version'],
        'metas': dict(rec['metas']),
        'total_records': rec['total_records'],
        'crc_errors': rec['crc_errors'],
        'truncated_tail': rec['truncated_tail'],
        'counts': {
            'scans': len(scans),
            'odoms': len(rec['odoms']),
            'imus': len(rec['imus']),
            'mapper_results': len(rec['mapper_results']),
            'localizer_results': len(rec['localizer_results']),
            'faults': len(rec['faults']),
        },
        'scan_features': {
            'with_rel_times': sum(1 for s in scans if s['has_rel_times']),
            'with_intensities': sum(1 for s in scans if s['has_intensities']),
            'with_origins': sum(1 for s in scans if s['has_origins']),
            'with_sensor_ids': sum(1 for s in scans if s['has_sensor_ids']),
        },
        'duration_s': round(dur, 3),
        'max_scan_dt_s': round(max(dts), 4) if dts else 0.0,
        'faults_by_severity': dict(fault_by_sev),
        'faults_by_code': dict(fault_by_code),
    }


def export_results_csv(rec: dict[str, Any], csv_path: str) -> int:
    """Export online algorithm results (mapper or localizer) to CSV for offline diffing."""
    rows = rec['mapper_results'] if rec['mapper_results'] else rec['localizer_results']
    if not rows:
        return 0
    fieldnames = list(rows[0].keys())
    with open(csv_path, 'w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    return len(rows)


def main(argv: list[str] | None = None) -> int:
    """CLI entry point."""
    parser = argparse.ArgumentParser(
        description='Inspect, CRC32-verify, and export diagnostics from SLOCRAW1 recordings')
    parser.add_argument('recording', help='Path to SLOCRAW1 recording file')
    parser.add_argument('--json-out', default='', help='Optional path to write JSON summary')
    parser.add_argument(
        '--csv-out', default='',
        help='Optional path to export online algorithm results timeline CSV')
    args = parser.parse_args(argv)

    rec = parse_slocraw(args.recording)
    summary = build_summary(rec)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    if args.json_out:
        with open(args.json_out, 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2, ensure_ascii=False)
    if args.csv_out:
        n = export_results_csv(rec, args.csv_out)
        print(f'Exported {n} algorithm result rows -> {args.csv_out}')
    return 0 if summary['crc_errors'] == 0 else 2


if __name__ == '__main__':
    sys.exit(main())
