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
"""Unit tests for tools/inspect_recording.py (SLOCRAW1 CRC32, tail recovery, CSV export)."""

import gzip
import os
import struct
import sys
import tempfile
import unittest
import zlib

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'tools'))
sys.path.insert(0, TOOLS_DIR)

import inspect_recording as ir  # noqa: E402


def _pack_str(s: str) -> bytes:
    b = s.encode('utf-8')
    return struct.pack('<I', len(b)) + b


def _pack_frame(rtype: int, flags: int, payload: bytes) -> bytes:
    hdr = struct.pack('<BBHI', rtype, flags, 0, len(payload))
    body = hdr + payload
    crc = zlib.crc32(body) & 0xFFFFFFFF
    return body + struct.pack('<I', crc)


def _build_sample_slocraw() -> bytes:
    out = bytearray(struct.pack('<8sHHI', ir.MAGIC, 1, 0, 0))
    out += _pack_frame(ir.REC_META, 0, _pack_str('role') + _pack_str('mapper'))
    out += _pack_frame(ir.REC_ODOM, 0, struct.pack('<ddddfff', 10.0, 1.0, 2.0, 0.3, 0.5, 0.0, 0.1))
    out += _pack_frame(ir.REC_IMU, 0, struct.pack('<dd', 10.01, 0.12))
    # RAW_SCAN with 2 points + intensities + rel_times + origins + sensor_ids
    scan_payload = bytearray(struct.pack('<ddddI', 10.02, 1.0, 2.0, 0.3, 2))
    scan_payload += struct.pack('<ffff', 1.5, 0.5, -2.0, 1.0)
    scan_payload += struct.pack('<ff', 80.0, 120.0)
    scan_payload += struct.pack('<ff', 0.0, 0.005)
    scan_payload += struct.pack('<ffff', 0.1, 0.0, -0.1, 0.0)
    scan_payload += struct.pack('<BB', 0, 1)
    flags = (
        ir.FLAG_HAVE_ODOM | ir.FLAG_HAS_INTENSITIES |
        ir.FLAG_HAS_REL_TIMES | ir.FLAG_HAS_ORIGINS | ir.FLAG_HAS_SENSOR_IDS
    )
    out += _pack_frame(ir.REC_RAW_SCAN, flags, bytes(scan_payload))
    # MAPPER_RESULT
    mres = struct.pack(
        '<dddddddfffffiIIIIIIB',
        10.02, 1.01, 2.02, 0.31, 0.01, 0.02, 0.01,
        0.92, 0.88, 0.75, 4.2, 0.001, 5, 6, 1, 0, 0, 0, 0, 0b111,
    )
    out += _pack_frame(ir.REC_MAPPER_RESULT, 0, mres)
    # SYS_STAT
    sstat = struct.pack(
        '<dfffIQQQffBB', 10.05, 55.25, 4.1, 1.5, 3, 0, 1, 2, 86.5, 79.4, 2, 2)
    out += _pack_frame(ir.REC_SYS_STAT, 0, sstat)
    # FAULT
    fault = struct.pack('<dBBHdd', 10.05, 2, 2, 205, 0.85, 0.60) + _pack_str('rot jump')
    out += _pack_frame(ir.REC_FAULT, 0, fault)
    return bytes(out)


class TestInspectRecording(unittest.TestCase):
    """Verify SLOCRAW1 binary parsing, CRC32 check, truncated tail recovery, and CSV export."""

    def test_roundtrip_summary_and_csv(self) -> None:
        """Verify lossless round-trip summary and CSV export."""
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, 'sample.slocraw')
            csv_path = os.path.join(tmp, 'algo.csv')
            with open(path, 'wb') as f:
                f.write(_build_sample_slocraw())
            rec = ir.parse_slocraw(path)
            summary = ir.build_summary(rec)
            self.assertEqual(summary['crc_errors'], 0)
            self.assertFalse(summary['truncated_tail'])
            self.assertEqual(summary['metas']['role'], 'mapper')
            self.assertEqual(summary['counts']['scans'], 1)
            self.assertEqual(summary['counts']['mapper_results'], 1)
            self.assertEqual(summary['counts']['faults'], 1)
            self.assertEqual(summary['scan_features']['with_rel_times'], 1)
            self.assertEqual(summary['scan_features']['with_origins'], 1)
            self.assertEqual(summary['scan_features']['with_sensor_ids'], 1)

            nrows = ir.export_results_csv(rec, csv_path)
            self.assertEqual(nrows, 1)
            with open(csv_path, 'r', encoding='utf-8') as f:
                txt = f.read()
            self.assertIn('match_score', txt)
            self.assertIn('map_write_allowed', txt)

    def test_truncated_tail_and_crc_tamper(self) -> None:
        """Verify truncated-tail recovery and CRC32 tamper detection."""
        with tempfile.TemporaryDirectory() as tmp:
            raw = bytearray(_build_sample_slocraw())
            # Append half a bogus frame simulating power loss
            raw += struct.pack('<BBHI', ir.REC_IMU, 0, 0, 16) + b'\x00\x01\x02'
            path = os.path.join(tmp, 'trunc.slocraw')
            with open(path, 'wb') as f:
                f.write(raw)
            rec = ir.parse_slocraw(path)
            self.assertTrue(rec['truncated_tail'])
            self.assertEqual(rec['crc_errors'], 0)
            self.assertEqual(len(rec['scans']), 1)

            # Corrupt one byte inside the first record payload -> CRC error caught
            corrupt = bytearray(_build_sample_slocraw())
            corrupt[ir.FILE_HEADER_SIZE + ir.REC_HEADER_SIZE + 5] ^= 0xFF
            cpath = os.path.join(tmp, 'corrupt.slocraw')
            with open(cpath, 'wb') as f:
                f.write(corrupt)
            crec = ir.parse_slocraw(cpath)
            self.assertEqual(crec['crc_errors'], 1)
            self.assertEqual(len(crec['scans']), 1)

    def test_gzip_sysstat_and_replay_diff(self) -> None:
        """Verify .gz transparent read, sys_stat summary, and online-vs-replay diff."""
        with tempfile.TemporaryDirectory() as tmp:
            gz_path = os.path.join(tmp, 'sample.slocraw.gz')
            with gzip.open(gz_path, 'wb') as gz:
                gz.write(_build_sample_slocraw())
            rec = ir.parse_slocraw(gz_path)
            summary = ir.build_summary(rec)
            self.assertEqual(summary['crc_errors'], 0)
            self.assertEqual(summary['counts']['sys_stats'], 1)
            self.assertAlmostEqual(summary['sys_stats']['peak_rss_mb'], 55.25, places=2)
            self.assertAlmostEqual(
                summary['sys_stats']['peak_system_cpu_pct'], 86.5, places=1)
            self.assertAlmostEqual(summary['sys_stats']['peak_temp_c'], 79.4, places=1)
            self.assertEqual(summary['sys_stats']['max_shed_level'], 2)

            rep_csv = os.path.join(tmp, 'replay.csv')
            with open(rep_csv, 'w', encoding='utf-8') as f:
                f.write(
                    'stamp_s,pose_x,pose_y,pose_theta,match_score,match_inlier_ratio,'
                    'match_accepted,map_write_allowed\n'
                )
                f.write('10.02,1.11,2.02,0.31,0.96,0.90,True,True\n')
            diff = ir.compare_with_replay_csv(rec, rep_csv)
            self.assertEqual(diff['matched_frames'], 1)
            self.assertAlmostEqual(diff['pos_diff_max_m'], 0.10, places=2)
            self.assertGreater(diff['replayed_mean_score'], diff['online_mean_score'])

    def test_sensor_health_attribution(self) -> None:
        """Verify straight yaw drift, time-sync lag, and system hints in sensor_health."""
        scans = []
        mres = []
        odom_x = 0.0
        pose_x = 0.0
        pose_th = 0.0
        for i in range(250):
            t = 100.0 + i * 0.1
            scans.append({
                'stamp_s': t,
                'have_odom': True,
                'odom_x': odom_x,
                'odom_y': 0.0,
                'odom_theta': 0.0,
                'has_rel_times': False,
                'has_intensities': False,
                'has_origins': False,
                'has_sensor_ids': False,
            })
            mres.append({
                'stamp_s': t,
                'pose_x': pose_x,
                'pose_y': 0.0,
                'pose_theta': pose_th,
                'm2o_x': 0.0,
                'm2o_y': 0.0,
                'm2o_theta': 0.0,
                'match_score': 0.8,
                'match_inlier_ratio': 0.95,
                'known_overlap_ratio': 1.0,
                'match_cpu_ms': 3.0,
                'gyro_bias': 0.0,
                'keyframe_id': i,
                'num_keyframes': i + 1,
                'num_finished_submaps': 1,
                'num_loop_closures': 0,
                'new_loop_closures': 0,
                'consecutive_match_failures': 0,
                'fault_flags': 0,
                'keyframe_inserted': True,
                'match_accepted': True,
                'map_write_allowed': True,
            })
            odom_x += 0.05
            pose_x += 0.05
            pose_th += 0.000026

        rec = {
            'scans': scans,
            'odoms': [],
            'imus': [],
            'mapper_results': mres,
            'localizer_results': [],
            'faults': [],
            'sys_stats': [{
                'stamp_s': 110.0,
                'rss_mb': 500.0,
                'match_cpu_ms': 3.0,
                'worker_cpu_ms': 1500.0,
                'queue_depth': 120,
                'recorder_dropped': 0,
                'worker_dropped': 15,
                'total_faults': 0,
                'system_cpu_pct': 40.0,
                'max_temp_c': 50.0,
                'governor_state': 0,
                'shed_level': 0,
                'iowait_pct': 0.0,
                'cpu_freq_ratio': 1.0,
                'psi_cpu_some10': 0.0,
                'psi_mem_some10': 0.0,
                'psi_io_some10': 0.0,
                'mem_available_mb': 1500.0,
                'swap_used_mb': 0.0,
                'wakeup_jitter_ms': 0.0,
                'clock_jump_ms': 0.0,
                'd_state_count': 0,
            }],
            'sys_proc_snapshots': [],
            'metas': {},
            'crc_errors': 0,
            'truncated_tail': False,
        }
        sh = ir.build_sensor_health(rec)
        self.assertEqual(sh['odom_embedded_frames'], 250)
        self.assertIsNotNone(sh['straight_yaw_drift_deg_per_100m'])
        self.assertGreater(abs(sh['straight_yaw_drift_deg_per_100m']), 2.0)
        self.assertIn('ODOM_STRAIGHT_YAW_BIAS', sh['attribution_hints'])
        self.assertIn('LOOP_WORKER_SATURATED', sh['attribution_hints'])
        self.assertIn('RECORDER_ROTATION_SPIKE', sh['attribution_hints'])

        lag_scans = []
        lag_mres = []
        w_prof = [0.0, 0.2, 0.5, 0.8, 0.5, 0.0, -0.4, -0.8, -0.4, 0.0] * 4
        s_th = 0.0
        o_th = 0.0
        for i, w in enumerate(w_prof):
            t = 200.0 + i * 0.1
            w_lag = w_prof[i - 1] if i > 0 else 0.0
            s_th += w * 0.1
            o_th += w_lag * 0.1
            lag_scans.append({
                'stamp_s': t, 'have_odom': True,
                'odom_x': 0.0, 'odom_y': 0.0, 'odom_theta': o_th,
            })
            lag_mres.append({
                'stamp_s': t, 'pose_x': 0.0, 'pose_y': 0.0, 'pose_theta': s_th,
                'm2o_x': 0.0, 'm2o_y': 0.0, 'm2o_theta': 0.0,
                'new_loop_closures': 0, 'gyro_bias': 0.0,
            })
        sh_lag = ir.build_sensor_health({
            'scans': lag_scans, 'odoms': [], 'imus': [],
            'mapper_results': lag_mres, 'localizer_results': [],
            'faults': [], 'sys_stats': [], 'sys_proc_snapshots': [],
        })
        self.assertEqual(sh_lag['time_sync_lag_frames'], 1)
        self.assertIn('TIME_SYNC_LAG', sh_lag['attribution_hints'])


if __name__ == '__main__':
    unittest.main()
