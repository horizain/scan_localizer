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
"""Unit tests for tools/inspect_blackbox.py (SLOCBB03 CRC32, summary, CSV, .slocds export)."""

import csv
import os
import struct
import sys
import tempfile
import unittest
import zlib

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'tools'))
sys.path.insert(0, TOOLS_DIR)

import inspect_blackbox as ib  # noqa: E402
import inspect_recording as ir  # noqa: E402


def _pack_str16(text: str) -> bytes:
    raw = text.encode('utf-8')
    return struct.pack('<H', len(raw)) + raw


def _write_synthetic_slocbb03(path: str) -> None:
    """Write a valid SLOCBB03 binary bundle with odom twist, raw IMU, intensities, and faults."""
    buf = bytearray()
    # Header: magic, version=3, flags=7, trig=12.5, reason=4, role=1, seq=3,
    # 2 odoms, 2 imus, 3 scans, 1 fault
    buf += struct.pack('<8sIIdBBIIIII', b'SLOCBB03', 3, 7, 12.5, 4, 1, 3, 2, 2, 3, 1)
    buf += _pack_str16('1.0.0-test')
    buf += _pack_str16('deadbeefcafebabe')
    buf += _pack_str16('dock_1')
    buf += _pack_str16('{"min_score":0.35}')

    # 2 odom records with twist
    buf += struct.pack('<ddddfffdB', 12.0, 1.0, 2.0, 0.1, 0.5, 0.0, 0.1, 0.12, 1)
    buf += struct.pack('<ddddfffdB', 12.5, 1.5, 2.1, 0.2, 0.5, 0.0, 0.2, 0.22, 1)

    # 2 raw IMU records
    buf += struct.pack('<dd', 12.05, 0.11)
    buf += struct.pack('<dd', 12.55, 0.21)

    # 3 scan records (first has intensities + 2 points)
    scans = [
        (
            12.0, 1.0, 2.0, 0.1, 1, 1, 0.92, 0.88, 0, 0, 0.92, 0.88, 1.0, 1.0, 0.05, 0.0, 1.5,
            0, [(1.0, 0.0), (0.0, 2.0)], [120.0, 240.0],
        ),
        (
            12.5, 1.5, 2.1, 0.2, 2, 0, 0.78, 0.72, 5, (1 << 5), 0.78, 0.72, 1.0, 1.0, 0.10, 0.0,
            24.3, 1, [(1.1, 0.1), (0.2, 1.8)], [],
        ),
        (
            12.6, 1.6, 2.2, 0.25, 3, 0, 0.40, 0.35, 6, (1 << 3) | (1 << 1), 0.50, 0.35, 0.30,
            1.0, 0.20, 0.0, 40.0, 0, [], [],
        ),
    ]
    for sc in scans:
        pts = sc[18]
        intens = sc[19]
        has_int = 1 if (len(intens) == len(pts) and len(pts) > 0) else 0
        buf += struct.pack('<ddddBBddiIdddddddHHB', *sc[:18], len(pts), has_int)
        for px, py in pts:
            buf += struct.pack('<ff', px, py)
        if has_int:
            for iv in intens:
                buf += struct.pack('<f', iv)

    # 1 fault record
    buf += struct.pack('<dBBHdd', 12.5, 1, 2, 109, 0.30, 0.40)
    buf += _pack_str16('wall contradiction')

    crc = zlib.crc32(bytes(buf)) & 0xFFFFFFFF
    buf += struct.pack('<I', crc)
    with open(path, 'wb') as f:
        f.write(buf)


class InspectBlackboxTest(unittest.TestCase):
    """Verify SLOCBB03 parsing, CRC32 guards, summary, CSV, and .slocds export."""

    def test_roundtrip_summary_csv_and_slocds_export(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bb_path = os.path.join(tmp, 'fault.slocbb')
            csv_path = os.path.join(tmp, 'fault.csv')
            faults_csv = os.path.join(tmp, 'faults.csv')
            slocds_path = os.path.join(tmp, 'replay.slocds')
            _write_synthetic_slocbb03(bb_path)

            bundle = ib.load_slocbb(bb_path)
            self.assertEqual(bundle.reason_name, 'REJECT_STREAK')
            self.assertEqual(bundle.role_name, 'localizer')
            self.assertEqual(bundle.map_hash, 'deadbeefcafebabe')
            self.assertEqual(bundle.seq_id, 3)
            self.assertAlmostEqual(bundle.trigger_stamp_s, 12.5)
            self.assertEqual(len(bundle.odoms), 2)
            self.assertEqual(len(bundle.imus), 2)
            self.assertEqual(len(bundle.scans), 3)
            self.assertEqual(len(bundle.faults), 1)
            self.assertEqual(bundle.faults[0].code_name, 'LOC_GATE_WALL_PHYS')
            self.assertEqual(bundle.scans[0].intensities, [120.0, 240.0])
            self.assertEqual(ib.find_trigger_frame_index(bundle), 1)
            self.assertEqual(
                ib.decode_gate_flags(bundle.scans[2].reject_flags), 'kInlier|kWallPhys'
            )

            summary = ib.format_summary(bundle)
            self.assertIn('SLOCBB03', summary)
            self.assertIn('REJECT_STREAK', summary)
            self.assertIn('LOC_GATE_WALL_PHYS=1', summary)

            ib.export_csv(bundle, csv_path)
            with open(csv_path, 'r', encoding='utf-8') as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 3)
            self.assertEqual(rows[1]['reject_flags_str'], 'kMahal')
            self.assertEqual(rows[2]['state'], 'LOST')

            ib.export_faults_csv(bundle, faults_csv)
            with open(faults_csv, 'r', encoding='utf-8') as f:
                frows = list(csv.DictReader(f))
            self.assertEqual(len(frows), 1)
            self.assertEqual(frows[0]['code_name'], 'LOC_GATE_WALL_PHYS')

            ib.export_slocds(bundle, slocds_path)
            with open(slocds_path, 'r', encoding='utf-8') as f:
                slocds_txt = f.read()
            self.assertIn('# SLOCDS_V2 version=1.0.0-test', slocds_txt)
            self.assertIn('# META map_hash=deadbeefcafebabe', slocds_txt)
            self.assertIn('ODOM 12.000000', slocds_txt)
            self.assertIn('IMU 12.050000', slocds_txt)
            self.assertIn('SCAN 12.000000', slocds_txt)
            self.assertIn('INTENSITY 12.000000', slocds_txt)
            self.assertIn('FAULT 12.500000 LOCALIZER ERROR 109 LOC_GATE_WALL_PHYS', slocds_txt)
            slocraw_path = os.path.join(tmp, 'replay.slocraw')
            ib.export_slocraw(bundle, slocraw_path)
            raw_rec = ir.parse_slocraw(slocraw_path)
            self.assertEqual(raw_rec['crc_errors'], 0)
            self.assertEqual(len(raw_rec['scans']), sum(1 for sc in bundle.scans if sc.points))
            self.assertEqual(len(raw_rec['odoms']), len(bundle.odoms))
            self.assertEqual(len(raw_rec['faults']), len(bundle.faults))

    def test_rejects_crc_bitflip_and_truncated_file(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bb_path = os.path.join(tmp, 'valid.slocbb')
            _write_synthetic_slocbb03(bb_path)
            with open(bb_path, 'rb') as f:
                raw = bytearray(f.read())
            raw[20] ^= 0x01
            corrupt = os.path.join(tmp, 'corrupt.slocbb')
            with open(corrupt, 'wb') as f:
                f.write(raw)
            with self.assertRaises(ValueError):
                ib.load_slocbb(corrupt)

            trunc = os.path.join(tmp, 'trunc.slocbb')
            with open(trunc, 'wb') as f:
                f.write(bytes(raw[:24]))
            with self.assertRaises(ValueError):
                ib.load_slocbb(trunc)


if __name__ == '__main__':
    unittest.main()
