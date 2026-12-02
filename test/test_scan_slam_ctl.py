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

import json
from pathlib import Path
import socket
import tempfile
import threading
import unittest

from tools import scan_slam_ctl as ctl


class ScanSlamCtlTest(unittest.TestCase):
    """Test UDS JSON-Line client and CLI subcommand payload building."""

    def test_send_uds_command_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            sock_path = str(Path(tmpdir) / 'test_ctl.sock')
            received = []

            def server_fn():
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as srv:
                    srv.bind(sock_path)
                    srv.listen(2)
                    srv.settimeout(3.0)
                    for _ in range(4):
                        conn, _ = srv.accept()
                        with conn:
                            line = conn.recv(4096).decode('utf-8').strip()
                            req = json.loads(line)
                            received.append(req)
                            resp = {'ok': True, 'echo_cmd': req.get('cmd')}
                            conn.sendall((json.dumps(resp) + '\n').encode('utf-8'))

            t = threading.Thread(target=server_fn, daemon=True)
            t.start()
            # Wait briefly for socket file creation
            for _ in range(50):
                if Path(sock_path).exists():
                    break
                t.join(0.01)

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


if __name__ == '__main__':
    unittest.main()
