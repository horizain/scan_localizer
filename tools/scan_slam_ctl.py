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

"""scan_slam 旁路 UDS 控制面统一 CLI（零第三方依赖，绕开旧系统独立调试与压测）."""

import argparse
import json
import socket
import sys


def send_uds_command(sock_path, payload, timeout_s=5.0):
    """通过本机 Unix Domain Socket 发送单行 JSON 指令并解析 JSON 响应."""
    raw = (json.dumps(payload, separators=(',', ':')) + '\n').encode('utf-8')
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(timeout_s)
        s.connect(sock_path)
        s.sendall(raw)
        chunks = []
        while True:
            data = s.recv(4096)
            if not data:
                break
            chunks.append(data)
            if b'\n' in data:
                break
    text = b''.join(chunks).decode('utf-8', errors='replace').strip()
    if not text:
        return {'ok': False, 'error': 'empty response'}
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return {'ok': False, 'error': 'invalid json response', 'raw': text}


def _parse_roi(roi_str):
    parts = [float(v.strip()) for v in roi_str.split(',')]
    if len(parts) != 4:
        raise ValueError('ROI must be "min_x,max_x,min_y,max_y"')
    return parts[0], parts[1], parts[2], parts[3]


def build_parser():
    """构建 scan_slam_ctl CLI 参数解析器."""
    p = argparse.ArgumentParser(
        description='Sidecar UDS JSON-Line control CLI for scan_slam (middleware-independent)')
    p.add_argument(
        '--sock', default='/tmp/scan_slam_localizer.sock',
        help='Unix domain socket path (default: /tmp/scan_slam_localizer.sock)')
    p.add_argument('--timeout', type=float, default=5.0, help='Socket timeout in seconds')
    sub = p.add_subparsers(dest='action', required=True)

    sub.add_parser('status', help='Query live diagnostics JSON')

    sp_set = sub.add_parser('set-param', help='Hot-update runtime parameters from JSON object')
    sp_set.add_argument('params_json', help='JSON object, e.g. \'{"scan_stack_frames":5}\'')

    sp_ep = sub.add_parser('export-patch', help='Export ROI high-res patch map from mapper')
    sp_ep.add_argument('--roi', required=True, help='min_x,max_x,min_y,max_y')
    sp_ep.add_argument('--res', type=float, default=0.02, help='Patch resolution in meters')
    sp_ep.add_argument('--margin', type=float, default=1.0, help='ROI margin in meters')
    sp_ep.add_argument('--out', required=True, help='Output base path (writes .pgm and .yaml)')

    sp_rp = sub.add_parser('register-patch', help='Hot-register local fine patch for a zone')
    sp_rp.add_argument('--zone', required=True, help='SemanticZone id or name')
    sp_rp.add_argument('--yaml', required=True, help='Patch map .yaml path')
    sp_rp.add_argument('--sigma', type=float, default=0.08, help='Likelihood field sigma (m)')

    sub.add_parser('clear-patches', help='Clear all registered local zone patches')
    sub.add_parser('relocalize', help='Trigger global relocalization')

    sp_sm = sub.add_parser('save-map', help='Finalize and save global map (.pgm + .yaml)')
    sp_sm.add_argument('--out', required=True, help='Output base path')

    sp_ss = sub.add_parser('save-session', help='Save binary .ssmap session')
    sp_ss.add_argument('--out', required=True, help='Output .ssmap file path')

    sp_rs = sub.add_parser('record-start', help='Start async zero-ROS SLOCRAW1 raw+algo recording')
    sp_rs.add_argument('--out', required=True, help='Output SLOCRAW1 recording file path')
    sp_rs.add_argument(
        '--max-mb', type=float, default=0.0, help='Max file size in MB before rotate')
    sp_rs.add_argument(
        '--max-files', type=int, default=5, help='Max rotated recording files to keep')

    sub.add_parser('record-stop', help='Stop active SLOCRAW1 recording')
    sub.add_parser('faults', help='Query recent localization/mapping fault events JSON')
    sp_sp = sub.add_parser(
        'sys-procs', help='Query system health & Top-N external CPU/memory processes JSON')
    sp_sp.add_argument(
        '--refresh', action='store_true',
        help='Trigger an immediate on-demand /proc scan before returning')

    sp_bb = sub.add_parser('blackbox-trigger', help='Manually trigger a blackbox snapshot')
    sp_bb.add_argument('--detail', default='', help='Optional reason detail text')

    sp_raw = sub.add_parser('raw', help='Send raw JSON object directly to UDS')
    sp_raw.add_argument('raw_json', help='Raw JSON request object')
    return p


def main(argv=None):
    """CLI 入口：发送指令并格式化打印 JSON 结果."""
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.action == 'status':
        payload = {'cmd': 'status'}
    elif args.action == 'set-param':
        payload = json.loads(args.params_json)
        payload['cmd'] = 'set_param'
    elif args.action == 'export-patch':
        x0, x1, y0, y1 = _parse_roi(args.roi)
        payload = {
            'cmd': 'export_patch',
            'min_x': x0,
            'max_x': x1,
            'min_y': y0,
            'max_y': y1,
            'res': args.res,
            'margin': args.margin,
            'out': args.out,
        }
    elif args.action == 'register-patch':
        payload = {
            'cmd': 'register_patch',
            'zone': args.zone,
            'yaml': args.yaml,
            'sigma': args.sigma,
        }
    elif args.action == 'clear-patches':
        payload = {'cmd': 'clear_patches'}
    elif args.action == 'relocalize':
        payload = {'cmd': 'relocalize'}
    elif args.action == 'save-map':
        payload = {'cmd': 'save_map', 'out': args.out}
    elif args.action == 'save-session':
        payload = {'cmd': 'save_session', 'out': args.out}
    elif args.action == 'record-start':
        payload = {
            'cmd': 'record_start',
            'out': args.out,
            'max_mb': args.max_mb,
            'max_files': args.max_files,
        }
    elif args.action == 'record-stop':
        payload = {'cmd': 'record_stop'}
    elif args.action == 'faults':
        payload = {'cmd': 'faults'}
    elif args.action == 'sys-procs':
        payload = {'cmd': 'sys_procs', 'refresh': bool(args.refresh)}
    elif args.action == 'blackbox-trigger':
        payload = {'cmd': 'blackbox_trigger', 'detail': args.detail}
    else:
        payload = json.loads(args.raw_json)

    resp = send_uds_command(args.sock, payload, timeout_s=args.timeout)
    print(json.dumps(resp, indent=2, ensure_ascii=False))
    return 0 if resp.get('ok', False) else 1


if __name__ == '__main__':
    sys.exit(main())
