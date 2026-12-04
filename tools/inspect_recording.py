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
"""Offline inspector, CRC32 verifier, CSV exporter, and replay-diff tool for SLOCRAW1."""

from __future__ import annotations

import argparse
from bisect import bisect_left
from collections import Counter
import csv
import gzip
import json
import math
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
REC_SYS_STAT = 8
REC_SYS_PROC_SNAPSHOT = 9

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


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _load_bytes(path: str) -> bytes:
    with open(path, 'rb') as f:
        head = f.read(2)
    if head == b'\x1f\x8b':
        with gzip.open(path, 'rb') as gz:
            return gz.read()
    with open(path, 'rb') as f:
        return f.read()


def parse_slocraw(path: str) -> dict[str, Any]:
    """Parse and CRC32-verify a SLOCRAW1 (or .gz compressed) recording file."""
    data = _load_bytes(path)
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
        'sys_stats': [],
        'sys_proc_snapshots': [],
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
                poff += 36 + npts * 8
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
            elif rtype == REC_SYS_STAT:
                stamp, rss, mcpu, wcpu, qd, rdrop, wdrop, tfaults = struct.unpack_from(
                    '<dfffIQQQ', payload, poff)
                entry: dict[str, Any] = {
                    'stamp_s': stamp,
                    'rss_mb': rss,
                    'match_cpu_ms': mcpu,
                    'worker_cpu_ms': wcpu,
                    'queue_depth': qd,
                    'recorder_dropped': rdrop,
                    'worker_dropped': wdrop,
                    'total_faults': tfaults,
                }
                if poff + 58 <= len(payload):
                    sys_cpu, max_temp, gov_st, shed_lvl = struct.unpack_from(
                        '<ffBB', payload, poff + 48)
                    entry.update({
                        'system_cpu_pct': sys_cpu,
                        'max_temp_c': max_temp,
                        'governor_state': gov_st,
                        'shed_level': shed_lvl,
                    })
                if poff + 112 <= len(payload):
                    ext2 = struct.unpack_from('<BB11fII', payload, poff + 58)
                    entry.update({
                        'temp_valid': bool(ext2[0] & 1),
                        'cpu_freq_valid': bool(ext2[0] & 2),
                        'disk_valid': bool(ext2[0] & 4),
                        'iowait_pct': ext2[2],
                        'cpu_freq_ratio': ext2[3],
                        'psi_cpu_some10': ext2[4],
                        'psi_mem_some10': ext2[5],
                        'psi_io_some10': ext2[6],
                        'mem_available_mb': ext2[7],
                        'swap_used_mb': ext2[8],
                        'disk_free_mb': ext2[9],
                        'loadavg_1m': ext2[10],
                        'wakeup_jitter_ms': ext2[11],
                        'clock_jump_ms': ext2[12],
                        'd_state_count': ext2[13],
                        'pgmajfault_delta': ext2[14],
                    })
                result['sys_stats'].append(entry)
            elif rtype == REC_SYS_PROC_SNAPSHOT:
                (s_stamp,) = struct.unpack_from('<d', payload, poff)
                poff += 8
                trig_reason, poff = _read_str(payload, poff)
                hv = struct.unpack_from('<15fIIB', payload, poff)
                poff += struct.calcsize('<15fIIB')

                def _read_procs(cur_off: int) -> tuple[list[dict[str, Any]], int]:
                    (cnt,) = struct.unpack_from('<H', payload, cur_off)
                    cur_off += 2
                    items: list[dict[str, Any]] = []
                    for _ in range(cnt):
                        pid, tid, cpu_p, rss_m, st_b = struct.unpack_from(
                            '<iiffB', payload, cur_off)
                        cur_off += 17
                        comm, cur_off = _read_str(payload, cur_off)
                        cmd, cur_off = _read_str(payload, cur_off)
                        items.append({
                            'pid': pid, 'tid': tid, 'comm': comm, 'cmdline': cmd,
                            'cpu_pct': round(cpu_p, 2), 'rss_mb': round(rss_m, 2),
                            'state': chr(st_b),
                        })
                    return items, cur_off

                top_cpu, poff = _read_procs(poff)
                top_mem, poff = _read_procs(poff)
                result['sys_proc_snapshots'].append({
                    'stamp_s': s_stamp,
                    'trigger_reason': trig_reason,
                    'system_cpu_pct': round(hv[0], 2),
                    'iowait_pct': round(hv[1], 2),
                    'max_temp_c': round(hv[2], 2),
                    'cpu_freq_ratio': round(hv[3], 3),
                    'psi_cpu_some10': round(hv[4], 2),
                    'psi_mem_some10': round(hv[5], 2),
                    'psi_io_some10': round(hv[6], 2),
                    'mem_available_mb': round(hv[8], 1),
                    'swap_used_mb': round(hv[9], 1),
                    'loadavg_1m': round(hv[10], 2),
                    'disk_free_mb': round(hv[11], 1),
                    'wakeup_jitter_ms': round(hv[12], 2),
                    'clock_jump_ms': round(hv[13], 2),
                    'd_state_count': hv[15],
                    'top_cpu': top_cpu,
                    'top_mem': top_mem,
                })
            result['total_records'] += 1
        except (struct.error, ValueError):
            result['crc_errors'] += 1
    return result


def build_summary(rec: dict[str, Any]) -> dict[str, Any]:
    """Compute high-level integrity, timing, sys-stat, and fault summary from SLOCRAW1."""
    scans = rec['scans']
    dts = [
        scans[i]['stamp_s'] - scans[i - 1]['stamp_s']
        for i in range(1, len(scans))
    ]
    dur = (scans[-1]['stamp_s'] - scans[0]['stamp_s']) if len(scans) >= 2 else 0.0
    fault_by_sev = Counter(f['severity'] for f in rec['faults'])
    fault_by_code = Counter(f['code'] for f in rec['faults'])
    stats = rec['sys_stats']
    sys_summary: dict[str, Any] = {
        'samples': len(stats),
        'peak_rss_mb': round(max((s['rss_mb'] for s in stats), default=0.0), 2),
        'max_match_cpu_ms': round(max((s['match_cpu_ms'] for s in stats), default=0.0), 2),
        'max_worker_cpu_ms': round(max((s['worker_cpu_ms'] for s in stats), default=0.0), 2),
        'peak_queue_depth': max((s['queue_depth'] for s in stats), default=0),
        'max_recorder_dropped': max((s['recorder_dropped'] for s in stats), default=0),
        'max_worker_dropped': max((s['worker_dropped'] for s in stats), default=0),
    }
    sys_summary['peak_system_cpu_pct'] = round(
        max((s.get('system_cpu_pct', 0.0) for s in stats), default=0.0), 2)
    sys_summary['peak_temp_c'] = round(
        max((s.get('max_temp_c', 0.0) for s in stats), default=0.0), 2)
    sys_summary['max_shed_level'] = max((s.get('shed_level', 0) for s in stats), default=0)
    full_stats = [s for s in stats if 'iowait_pct' in s]
    if full_stats:
        sys_summary.update({
            'peak_iowait_pct': round(max(s['iowait_pct'] for s in full_stats), 2),
            'min_cpu_freq_ratio': round(min(s['cpu_freq_ratio'] for s in full_stats), 3),
            'peak_psi_cpu10': round(max(s['psi_cpu_some10'] for s in full_stats), 2),
            'peak_psi_mem10': round(max(s['psi_mem_some10'] for s in full_stats), 2),
            'peak_psi_io10': round(max(s['psi_io_some10'] for s in full_stats), 2),
            'min_mem_available_mb': round(min(s['mem_available_mb'] for s in full_stats), 1),
            'peak_swap_used_mb': round(max(s['swap_used_mb'] for s in full_stats), 1),
            'max_wakeup_jitter_ms': round(max(s['wakeup_jitter_ms'] for s in full_stats), 2),
            'max_clock_jump_ms': round(max(s['clock_jump_ms'] for s in full_stats), 2),
            'max_d_state_count': max(s['d_state_count'] for s in full_stats),
        })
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
            'sys_stats': len(stats),
            'sys_proc_snapshots': len(rec['sys_proc_snapshots']),
        },
        'scan_features': {
            'with_rel_times': sum(1 for s in scans if s['has_rel_times']),
            'with_intensities': sum(1 for s in scans if s['has_intensities']),
            'with_origins': sum(1 for s in scans if s['has_origins']),
            'with_sensor_ids': sum(1 for s in scans if s['has_sensor_ids']),
        },
        'duration_s': round(dur, 3),
        'max_scan_dt_s': round(max(dts), 4) if dts else 0.0,
        'sys_stats': sys_summary,
        'faults_by_severity': dict(fault_by_sev),
        'faults_by_code': dict(fault_by_code),
        'sensor_health': build_sensor_health(rec),
    }


def _pearson_corr(xs: list[float], ys: list[float]) -> float | None:
    """Return Pearson correlation coefficient or None if variance is degenerate."""
    n = len(xs)
    if n < 5 or n != len(ys):
        return None
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = 0.0
    syy = 0.0
    sxy = 0.0
    for x, y in zip(xs, ys):
        dx = x - mx
        dy = y - my
        sxx += dx * dx
        syy += dy * dy
        sxy += dx * dy
    if sxx <= 1e-12 or syy <= 1e-12:
        return None
    return sxy / math.sqrt(sxx * syy)


def build_sensor_health(rec: dict[str, Any]) -> dict[str, Any]:
    """Compute hardware-vs-software attribution metrics from scans, odom, IMU, and results."""
    scans = rec['scans']
    mres = rec['mapper_results']
    imus = rec['imus']
    stats = rec['sys_stats']
    faults = rec['faults']

    hints: list[str] = []
    if stats:
        if max(s['worker_dropped'] for s in stats) >= 10:
            hints.append('LOOP_WORKER_SATURATED')
        if max(s['queue_depth'] for s in stats) >= 50:
            hints.append('RECORDER_ROTATION_SPIKE')
        rss_faults = sum(1 for f in faults if f['code'] == 20)
        if rss_faults >= max(5, int(0.8 * len(stats))):
            hints.append('RSS_LIMIT_EXCEEDED_FROM_START')

    if not scans or not mres or len(scans) != len(mres):
        return {
            'odom_embedded_frames': sum(1 for s in scans if s.get('have_odom')),
            'odom_embedded_ratio': (
                round(sum(1 for s in scans if s.get('have_odom')) / len(scans), 4)
                if scans else 0.0
            ),
            'attribution_hints': hints,
        }

    n = len(scans)
    odom_frames = sum(1 for s in scans if s.get('have_odom'))
    lon_errs: list[float] = []
    yaw_errs_deg: list[float] = []
    o_w_list: list[float] = []
    s_w_list: list[float] = []
    clean_flags: list[bool] = []

    straight_yaw_err_rad = 0.0
    straight_dist_m = 0.0
    mov_s_lon = 0.0
    mov_o_lon = 0.0
    left_s_dth = 0.0
    left_o_dth = 0.0
    right_s_dth = 0.0
    right_o_dth = 0.0
    slam_unwrapped_yaw = 0.0

    for i in range(1, n):
        s0 = scans[i - 1]
        s1 = scans[i]
        m0 = mres[i - 1]
        m1 = mres[i]
        dt = m1['stamp_s'] - m0['stamp_s']
        s_dx = m1['pose_x'] - m0['pose_x']
        s_dy = m1['pose_y'] - m0['pose_y']
        s_dth = _wrap_angle(m1['pose_theta'] - m0['pose_theta'])
        slam_unwrapped_yaw += s_dth

        have_both_odom = bool(s0.get('have_odom') and s1.get('have_odom'))
        if not have_both_odom or dt <= 1e-4:
            o_w_list.append(0.0)
            s_w_list.append(0.0)
            clean_flags.append(False)
            continue

        o_dx = s1['odom_x'] - s0['odom_x']
        o_dy = s1['odom_y'] - s0['odom_y']
        o_dth = _wrap_angle(s1['odom_theta'] - s0['odom_theta'])

        o_w_list.append(o_dth / dt)
        s_w_list.append(s_dth / dt)

        m2o_jump = math.hypot(m1['m2o_x'] - m0['m2o_x'], m1['m2o_y'] - m0['m2o_y'])
        is_clean = (
            m1['new_loop_closures'] == 0
            and m2o_jump < 0.15
            and dt < 0.15
        )
        clean_flags.append(is_clean)
        if not is_clean:
            continue

        co = math.cos(s0['odom_theta'])
        so = math.sin(s0['odom_theta'])
        o_lon = co * o_dx + so * o_dy

        cs = math.cos(m0['pose_theta'])
        ss = math.sin(m0['pose_theta'])
        s_lon = cs * s_dx + ss * s_dy

        lon_errs.append(s_lon - o_lon)
        dyaw = _wrap_angle(s_dth - o_dth)
        yaw_errs_deg.append(math.degrees(dyaw))

        if abs(s_lon) > 0.02 and abs(o_lon) > 1e-4:
            mov_s_lon += abs(s_lon)
            mov_o_lon += abs(o_lon)
        if abs(o_dth) < 0.005 and math.hypot(o_dx, o_dy) > 0.01:
            straight_yaw_err_rad += dyaw
            straight_dist_m += math.hypot(o_dx, o_dy)
        if o_dth > 0.02 and abs(s_dth) > 0.02:
            left_s_dth += s_dth
            left_o_dth += o_dth
        elif o_dth < -0.02 and abs(s_dth) > 0.02:
            right_s_dth += abs(s_dth)
            right_o_dth += abs(o_dth)

    lin_scale = round(mov_s_lon / mov_o_lon, 4) if mov_o_lon > 0.5 else None
    left_scale = round(left_s_dth / left_o_dth, 4) if left_o_dth > 0.2 else None
    right_scale = round(right_s_dth / right_o_dth, 4) if right_o_dth > 0.2 else None
    straight_drift = (
        round(math.degrees(straight_yaw_err_rad) / straight_dist_m * 100.0, 3)
        if straight_dist_m >= 5.0 else None
    )
    lon_rmse_mm = (
        round(math.sqrt(sum(e * e for e in lon_errs) / len(lon_errs)) * 1000.0, 2)
        if lon_errs else None
    )
    yaw_rmse_deg = (
        round(math.sqrt(sum(e * e for e in yaw_errs_deg) / len(yaw_errs_deg)), 4)
        if yaw_errs_deg else None
    )

    lag_corrs: dict[int, float | None] = {}
    m_len = len(o_w_list)
    for k in (-1, 0, 1):
        xs_k: list[float] = []
        ys_k: list[float] = []
        for idx in range(m_len):
            j = idx + k
            if 0 <= j < m_len and clean_flags[idx] and clean_flags[j]:
                xs_k.append(o_w_list[j])
                ys_k.append(s_w_list[idx])
        cval = _pearson_corr(xs_k, ys_k)
        lag_corrs[k] = round(cval, 5) if cval is not None else None

    best_lag: int | None = None
    valid_lags = [(k, v) for k, v in lag_corrs.items() if v is not None]
    if valid_lags:
        best_lag = max(valid_lags, key=lambda kv: kv[1])[0]

    imu_yaw_diff_deg: float | None = None
    if len(imus) >= 2:
        biases = [m['gyro_bias'] for m in mres]
        med_bias = sorted(biases)[len(biases) // 2]
        imu_yaw = 0.0
        for idx in range(1, len(imus)):
            idt = imus[idx]['stamp_s'] - imus[idx - 1]['stamp_s']
            if 0.0 < idt < 0.2:
                imu_yaw += (imus[idx - 1]['wz'] - med_bias) * idt
        imu_yaw_diff_deg = round(math.degrees(imu_yaw - slam_unwrapped_yaw), 2)

    if straight_drift is not None and abs(straight_drift) > 1.0:
        hints.append('ODOM_STRAIGHT_YAW_BIAS')
    if lin_scale is not None and abs(lin_scale - 1.0) > 0.03:
        hints.append('ODOM_SCALE_OUT_OF_SPEC')
    if (
        left_scale is not None
        and right_scale is not None
        and abs(left_scale - right_scale) > 0.015
    ):
        hints.append('ODOM_TURN_ASYMMETRY')
    if (
        best_lag is not None
        and best_lag != 0
        and lag_corrs[0] is not None
        and lag_corrs[best_lag] is not None
        and (lag_corrs[best_lag] - lag_corrs[0]) > 0.02
    ):
        hints.append('TIME_SYNC_LAG')

    return {
        'odom_embedded_frames': odom_frames,
        'odom_embedded_ratio': round(odom_frames / n, 4),
        'evaluated_non_loop_frames': len(lon_errs),
        'lin_scale_ratio': lin_scale,
        'left_turn_ang_scale': left_scale,
        'right_turn_ang_scale': right_scale,
        'straight_yaw_drift_deg_per_100m': straight_drift,
        'straight_distance_m': round(straight_dist_m, 2),
        'frame_lon_rmse_mm': lon_rmse_mm,
        'frame_yaw_rmse_deg': yaw_rmse_deg,
        'time_sync_lag_frames': best_lag,
        'corr_w_lag0': lag_corrs[0],
        'corr_w_lag_m1': lag_corrs[-1],
        'corr_w_lag_p1': lag_corrs[1],
        'imu_bias_corrected_yaw_diff_deg': imu_yaw_diff_deg,
        'attribution_hints': hints,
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


def _as_bool(v: Any) -> bool:
    if isinstance(v, bool):
        return v
    return str(v).strip().lower() in ('1', 'true', 'yes')


def compare_with_replay_csv(
    rec: dict[str, Any],
    replay_csv_path: str,
    max_dt_s: float = 0.02,
) -> dict[str, Any]:
    """Compare recorded online algorithm results against an offline replayed CSV."""
    online = rec['mapper_results'] if rec['mapper_results'] else rec['localizer_results']
    is_mapper = bool(rec['mapper_results'])
    replayed: list[dict[str, Any]] = []
    with open(replay_csv_path, 'r', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            replayed.append(row)
    if not online or not replayed:
        return {'matched_frames': 0, 'error': 'empty online or replayed results'}

    rep_stamps = [float(r['stamp_s']) for r in replayed]
    pos_diffs: list[float] = []
    yaw_diffs_deg: list[float] = []
    on_scores: list[float] = []
    rep_scores: list[float] = []
    on_rej = 0
    rep_rej = 0
    on_blk = 0
    rep_blk = 0
    recovered = 0
    regressed = 0
    divergences: list[dict[str, Any]] = []

    for o in online:
        ts = o['stamp_s']
        idx = bisect_left(rep_stamps, ts)
        cand_idx = None
        best_dt = max_dt_s + 1.0
        for ci in (idx - 1, idx):
            if 0 <= ci < len(replayed):
                dt = abs(rep_stamps[ci] - ts)
                if dt < best_dt:
                    best_dt = dt
                    cand_idx = ci
        if cand_idx is None or best_dt > max_dt_s:
            continue
        r = replayed[cand_idx]
        dx = float(r['pose_x']) - o['pose_x']
        dy = float(r['pose_y']) - o['pose_y']
        dpos = math.hypot(dx, dy)
        dyaw_deg = abs(math.degrees(_wrap_angle(float(r['pose_theta']) - o['pose_theta'])))
        pos_diffs.append(dpos)
        yaw_diffs_deg.append(dyaw_deg)

        s_key = 'match_score' if is_mapper else 'score'
        acc_key = 'match_accepted' if is_mapper else 'accepted'
        on_s = float(o[s_key])
        rep_s = float(r[s_key])
        on_scores.append(on_s)
        rep_scores.append(rep_s)
        on_ok = _as_bool(o[acc_key])
        rep_ok = _as_bool(r[acc_key])
        if not on_ok:
            on_rej += 1
        if not rep_ok:
            rep_rej += 1
        if is_mapper:
            on_w = _as_bool(o['map_write_allowed'])
            rep_w = _as_bool(r['map_write_allowed'])
            if not on_w:
                on_blk += 1
            if not rep_w:
                rep_blk += 1
            on_bad = (not on_ok) or (not on_w)
            rep_bad = (not rep_ok) or (not rep_w)
        else:
            on_bad = not on_ok
            rep_bad = not rep_ok
        if on_bad and not rep_bad:
            recovered += 1
        elif (not on_bad) and rep_bad:
            regressed += 1
        divergences.append({
            'stamp_s': round(ts, 4),
            'pos_diff_m': round(dpos, 4),
            'yaw_diff_deg': round(dyaw_deg, 3),
            'online_score': round(on_s, 4),
            'replayed_score': round(rep_s, 4),
            'online_accepted': on_ok,
            'replayed_accepted': rep_ok,
        })

    if not pos_diffs:
        return {'matched_frames': 0, 'error': 'no frames matched within max_dt_s'}

    sorted_pos = sorted(pos_diffs)
    p95_idx = min(len(sorted_pos) - 1, int(0.95 * (len(sorted_pos) - 1)))
    divergences.sort(key=lambda d: d['pos_diff_m'], reverse=True)
    return {
        'matched_frames': len(pos_diffs),
        'pos_diff_mean_m': round(sum(pos_diffs) / len(pos_diffs), 4),
        'pos_diff_p95_m': round(sorted_pos[p95_idx], 4),
        'pos_diff_max_m': round(sorted_pos[-1], 4),
        'yaw_diff_max_deg': round(max(yaw_diffs_deg), 3),
        'online_mean_score': round(sum(on_scores) / len(on_scores), 4),
        'replayed_mean_score': round(sum(rep_scores) / len(rep_scores), 4),
        'online_rejected_frames': on_rej,
        'replayed_rejected_frames': rep_rej,
        'online_write_blocked_frames': on_blk,
        'replayed_write_blocked_frames': rep_blk,
        'recovered_frames': recovered,
        'regressed_frames': regressed,
        'top_divergences': divergences[:5],
    }


def main(argv: list[str] | None = None) -> int:
    """CLI entry point."""
    parser = argparse.ArgumentParser(
        description='Inspect, CRC32-verify, export, and diff SLOCRAW1 recordings')
    parser.add_argument('recording', help='Path to SLOCRAW1 (or .gz) recording file')
    parser.add_argument('--json-out', default='', help='Optional path to write JSON summary')
    parser.add_argument(
        '--csv-out', default='',
        help='Optional path to export online algorithm results timeline CSV')
    parser.add_argument(
        '--compare-csv', default='',
        help='Optional path to replayed algorithm CSV to diff against recorded online results')
    parser.add_argument(
        '--diff-out', default='',
        help='Optional path to write online-vs-replay diff JSON')
    args = parser.parse_args(argv)

    rec = parse_slocraw(args.recording)
    summary = build_summary(rec)
    if args.compare_csv:
        diff = compare_with_replay_csv(rec, args.compare_csv)
        summary['replay_diff'] = diff
        if args.diff_out:
            with open(args.diff_out, 'w', encoding='utf-8') as f:
                json.dump(diff, f, indent=2, ensure_ascii=False)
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
