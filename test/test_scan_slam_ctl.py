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

"""Unit tests for tools/scan_slam_ctl.py."""

from datetime import datetime
import json
from pathlib import Path
import socket
import tempfile
import threading
import unittest

from tools import scan_slam_ctl as ctl


class ScanSlamCtlTest(unittest.TestCase):
    """Test UDS JSON-Line client, CLI shorthand, socket discovery, and TUI helpers."""

    def _start_mock_server(self, sock_path, num_requests, handler=None):
        """Start a background Unix domain socket server accepting num_requests."""
        received = []
        ready = threading.Event()

        def server_fn():
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as srv:
                srv.bind(sock_path)
                srv.listen(4)
                srv.settimeout(3.0)
                ready.set()
                for _ in range(num_requests):
                    conn, _ = srv.accept()
                    with conn:
                        line = conn.recv(4096).decode('utf-8').strip()
                        req = json.loads(line)
                        received.append(req)
                        if handler is not None:
                            resp = handler(req)
                        else:
                            resp = {'ok': True, 'echo_cmd': req.get('cmd')}
                        conn.sendall((json.dumps(resp) + '\n').encode('utf-8'))

        t = threading.Thread(target=server_fn, daemon=True)
        t.start()
        ready.wait(timeout=2.0)
        return t, received

    def test_send_uds_command_roundtrip(self):
        """Verify backward-compatible CLI subcommands send exact JSON payloads."""
        with tempfile.TemporaryDirectory() as tmpdir:
            sock_path = str(Path(tmpdir) / 'test_ctl.sock')
            t, received = self._start_mock_server(sock_path, 4)

            rc1 = ctl.main(['--sock', sock_path, 'status'])
            self.assertEqual(rc1, 0)
            rc2 = ctl.main([
                '--sock', sock_path, 'export-patch',
                '--roi', '1.0,5.0,2.0,6.0', '--res', '0.02', '--out', '/tmp/p',
            ])
            self.assertEqual(rc2, 0)

            rc3 = ctl.main(['--sock', sock_path, 'faults'])
            self.assertEqual(rc3, 0)
            rc4 = ctl.main(['--sock', sock_path, 'blackbox-trigger', '--detail', 'test_btn'])
            self.assertEqual(rc4, 0)
            t.join(timeout=2.0)

            self.assertEqual(len(received), 4)
            self.assertEqual(received[0]['cmd'], 'status')
            self.assertEqual(received[1]['cmd'], 'export_patch')
            self.assertAlmostEqual(received[1]['min_x'], 1.0)
            self.assertAlmostEqual(received[1]['res'], 0.02)
            self.assertEqual(received[2]['cmd'], 'faults')
            self.assertEqual(received[3]['cmd'], 'blackbox_trigger')
            self.assertEqual(received[3]['detail'], 'test_btn')

    def test_shorthand_set_and_default_outputs(self):
        """Verify key=value set shorthand and optional timestamped output paths."""
        with tempfile.TemporaryDirectory() as tmpdir:
            sock_path = str(Path(tmpdir) / 'scan_slam_mapper.sock')
            t, received = self._start_mock_server(sock_path, 4)

            rc1 = ctl.main([
                '--sock', sock_path, 'set',
                'fine_mode=true', 'scan_stack_frames=4', 'min_score=0.65',
            ])
            self.assertEqual(rc1, 0)
            rc2 = ctl.main(['--sock', sock_path, 'save-map', '--align'])
            self.assertEqual(rc2, 0)
            rc3 = ctl.main(['--sock', sock_path, 'save-session'])
            self.assertEqual(rc3, 0)
            rc4 = ctl.main(['--sock', sock_path, 'record-start'])
            self.assertEqual(rc4, 0)
            t.join(timeout=2.0)

            self.assertEqual(received[0]['cmd'], 'set_param')
            self.assertIs(received[0]['fine_mode'], True)
            self.assertEqual(received[0]['scan_stack_frames'], 4)
            self.assertAlmostEqual(received[0]['min_score'], 0.65)
            self.assertTrue(received[1]['out'].startswith('/tmp/scan_slam_map_'))
            self.assertIs(received[1]['auto_align'], True)
            self.assertTrue(received[2]['out'].endswith('.ssmap'))
            self.assertTrue(received[3]['out'].startswith('/tmp/scan_slam_mapper_'))
            self.assertTrue(received[3]['out'].endswith('.slocraw'))

    def test_socket_discovery_and_resolution(self):
        """Verify socket auto-discovery and role-based target selection."""
        with tempfile.TemporaryDirectory() as tmpdir:
            map_sock = str(Path(tmpdir) / 'scan_slam_mapper.sock')
            loc_sock = str(Path(tmpdir) / 'scan_slam_localizer.sock')
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s1, \
                    socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s2:
                s1.bind(map_sock)
                s2.bind(loc_sock)
                found = ctl.discover_sockets(extra_dirs=[tmpdir])
                paths = {p for _, p in found}
                self.assertIn(map_sock, paths)
                self.assertIn(loc_sock, paths)

                resolved_map = ctl.resolve_socket(None, target='mapper', discovered=found)
                resolved_loc = ctl.resolve_socket(None, target='localizer', discovered=found)
                self.assertEqual(resolved_map, map_sock)
                self.assertEqual(resolved_loc, loc_sock)

        fixed_now = datetime(2026, 12, 4, 9, 30, 15)
        self.assertEqual(
            ctl.default_output_path('map', now=fixed_now),
            '/tmp/scan_slam_map_20261204_093015',
        )

    def test_tui_formatters_and_plain_menu(self):
        """Verify TUI format helpers and plain-text interactive menu fallback."""
        status_mapper = {
            'ok': True,
            'pose': [1.2, -3.4, 1.5708],
            'num_keyframes': 42,
            'num_finished_submaps': 5,
            'num_loop_closures': 7,
            'num_global_loop_closures': 1,
            'match_cpu_ms': 4.5,
            'loop_cpu_ms': 12.0,
            'worker_dropped': 0,
            'recording': True,
            'recorded_scans': 120,
            'recorded_results': 120,
            'recorder_dropped': 0,
            'total_faults': 1,
            'blackbox_dumps': 0,
            'governor_enabled': True,
            'governor_state': 'NORMAL',
            'system_cpu_pct': 32.5,
            'max_temp_c': 54.0,
            'shed_level': 0,
            'mem_avail_mb': 1500.0,
            'disk_free_mb': 8192.0,
            'loadavg_1m': 1.1,
            'iowait_pct': 0.5,
            'psi_cpu10': 0.2,
            'psi_mem10': 0.0,
            'psi_io10': 0.1,
            'jitter_ms': 0.3,
        }
        role = ctl.infer_role_from_status(status_mapper)
        self.assertEqual(role, 'mapper')
        lines = ctl.format_overview_lines(status_mapper, role)
        self.assertTrue(any('keyframes=42' in line for line in lines))
        self.assertTrue(any('REC' in line for line in lines))

        fault_rows = ctl.format_fault_lines({
            'ok': True,
            'total_faults': 1,
            'faults': [{
                'stamp_s': 12.34,
                'severity': 'WARN',
                'code': 'MAP_IMU_SCALE_ANOMALY',
                'v1': 4.0,
                'v2': 1.0,
                'detail': 'gyro scale 4x',
            }],
        })
        self.assertEqual(fault_rows[1][0], 'WARN')
        self.assertIn('MAP_IMU_SCALE_ANOMALY', fault_rows[1][1])

        with tempfile.TemporaryDirectory() as tmpdir:
            sock_path = str(Path(tmpdir) / 'scan_slam_mapper.sock')

            def _handler(req):
                if req.get('cmd') == 'status':
                    return status_mapper
                return {'ok': True, 'cmd': req.get('cmd')}

            t, received = self._start_mock_server(sock_path, 3, handler=_handler)
            answers = iter(['5', 'smoke_bb', 'q'])
            outputs = []
            rc = ctl.run_plain_menu(
                sock_path,
                input_fn=lambda _prompt: next(answers),
                output_fn=outputs.append,
            )
            t.join(timeout=2.0)
            self.assertEqual(rc, 0)
            self.assertEqual(received[0]['cmd'], 'status')
            self.assertEqual(received[1]['cmd'], 'blackbox_trigger')
            self.assertEqual(received[1]['detail'], 'smoke_bb')
            self.assertTrue(any('keyframes=42' in line for line in outputs))


if __name__ == '__main__':
    unittest.main()
