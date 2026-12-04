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

"""scan_slam sidecar UDS control CLI and zero-dependency curses TUI."""

import argparse
from datetime import datetime
import glob
import json
import math
import os
import socket
import stat
import sys
import time

try:
    import curses
except ImportError:  # pragma: no cover - platform dependent
    curses = None


DEFAULT_LOCALIZER_SOCK = '/tmp/scan_slam_localizer.sock'
DEFAULT_MAPPER_SOCK = '/tmp/scan_slam_mapper.sock'

LOCALIZER_CANDIDATE_SOCKS = (
    '/tmp/scan_slam_localizer.sock',
    '/opt/scan-slam/control/localizer.sock',
    '/run/scan_slam/localizer.sock',
)

MAPPER_CANDIDATE_SOCKS = (
    '/tmp/scan_slam_mapper.sock',
    '/opt/scan-slam/control/mapper.sock',
    '/run/scan_slam/mapper.sock',
)

LOCALIZER_STATE_NAMES = {
    0: 'UNINIT',
    1: 'TRACKING',
    2: 'DEGRADED',
    3: 'LOST',
    4: 'RELOCALIZING',
}


def is_unix_socket(path):
    """Return True if path exists and is a Unix domain socket."""
    if not path:
        return False
    try:
        st = os.stat(path)
        return stat.S_ISSOCK(st.st_mode)
    except OSError:
        return False


def infer_role_from_path(sock_path):
    """Infer node role ('mapper', 'localizer', or 'unknown') from socket path."""
    name = os.path.basename(sock_path or '').lower()
    if 'mapper' in name:
        return 'mapper'
    if 'localizer' in name:
        return 'localizer'
    return 'unknown'


def infer_role_from_status(status_resp, sock_path=''):
    """Infer node role from a status JSON response with socket-path fallback."""
    if isinstance(status_resp, dict) and status_resp.get('ok'):
        if 'num_keyframes' in status_resp or 'num_finished_submaps' in status_resp:
            return 'mapper'
        if 'fine_on' in status_resp or 'active_zones' in status_resp:
            return 'localizer'
    return infer_role_from_path(sock_path)


def discover_sockets(extra_dirs=None):
    """Discover existing scan_slam UDS control sockets as (role, path) tuples."""
    seen = set()
    found = []

    def _add(role, path):
        """Register a socket candidate if it exists."""
        if not path or path in seen:
            return
        if is_unix_socket(path):
            seen.add(path)
            found.append((role, path))

    _add('localizer', os.environ.get('SLOC_LOCALIZER_CONTROL_SOCKET', ''))
    _add('mapper', os.environ.get('SLOC_MAPPER_CONTROL_SOCKET', ''))
    env_generic = os.environ.get('SLOC_CONTROL_SOCKET', '')
    if env_generic:
        _add(infer_role_from_path(env_generic), env_generic)

    for path in LOCALIZER_CANDIDATE_SOCKS:
        _add('localizer', path)
    for path in MAPPER_CANDIDATE_SOCKS:
        _add('mapper', path)

    scan_patterns = [
        '/tmp/scan_slam_*.sock',
        '/opt/scan-slam/control/*.sock',
        '/run/scan_slam/*.sock',
    ]
    if extra_dirs:
        for directory in extra_dirs:
            scan_patterns.append(os.path.join(directory, '*.sock'))

    for pattern in scan_patterns:
        for path in sorted(glob.glob(pattern)):
            _add(infer_role_from_path(path), path)

    return found


def resolve_socket(sock_arg=None, target='auto', discovered=None):
    """Resolve target UDS socket path using explicit flag, target role, or auto-discovery."""
    if sock_arg:
        return sock_arg

    items = discover_sockets() if discovered is None else list(discovered)
    if target == 'mapper':
        for role, path in items:
            if role == 'mapper':
                return path
        return os.environ.get('SLOC_MAPPER_CONTROL_SOCKET') or DEFAULT_MAPPER_SOCK

    if target == 'localizer':
        for role, path in items:
            if role == 'localizer':
                return path
        return os.environ.get('SLOC_LOCALIZER_CONTROL_SOCKET') or DEFAULT_LOCALIZER_SOCK

    if items:
        return items[0][1]
    return os.environ.get('SLOC_CONTROL_SOCKET') or DEFAULT_LOCALIZER_SOCK


def default_output_path(kind, role='node', now=None):
    """Generate a timestamped default output path for save/record commands."""
    ts = (now or datetime.now()).strftime('%Y%m%d_%H%M%S')
    if kind == 'map':
        return f'/tmp/scan_slam_map_{ts}'
    if kind == 'session':
        return f'/tmp/scan_slam_session_{ts}.ssmap'
    if kind == 'record':
        tag = role if role in ('mapper', 'localizer') else 'node'
        return f'/tmp/scan_slam_{tag}_{ts}.slocraw'
    if kind == 'patch':
        return f'/tmp/scan_slam_patch_{ts}'
    return f'/tmp/scan_slam_{kind}_{ts}'


def parse_scalar_value(raw):
    """Parse a CLI shorthand value into bool, int, float, or str."""
    text = raw.strip()
    low = text.lower()
    if low == 'true':
        return True
    if low == 'false':
        return False
    try:
        return int(text)
    except ValueError:
        pass
    try:
        val = float(text)
        if math.isfinite(val):
            return val
    except ValueError:
        pass
    return text


def parse_kv_params(items):
    """Parse key=value pairs (or a single JSON object string) into a dict."""
    if not items:
        raise ValueError('expected at least one key=value pair or JSON object')
    if len(items) == 1 and items[0].strip().startswith('{'):
        parsed = json.loads(items[0])
        if not isinstance(parsed, dict):
            raise ValueError('JSON parameter payload must be an object')
        return parsed

    params = {}
    for item in items:
        if '=' not in item:
            raise ValueError(f'invalid parameter "{item}", expected key=value')
        key, val = item.split('=', 1)
        key = key.strip()
        if not key:
            raise ValueError(f'empty parameter key in "{item}"')
        params[key] = parse_scalar_value(val)
    return params


def send_uds_command(sock_path, payload, timeout_s=5.0):
    """Send a single-line JSON command over Unix Domain Socket and parse JSON response."""
    raw = (json.dumps(payload, separators=(',', ':')) + '\n').encode('utf-8')
    try:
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
    except OSError as exc:
        return {'ok': False, 'error': f'socket error ({sock_path}): {exc}'}

    text = b''.join(chunks).decode('utf-8', errors='replace').strip()
    if not text:
        return {'ok': False, 'error': 'empty response'}
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return {'ok': False, 'error': 'invalid json response', 'raw': text}


def _parse_roi(roi_str):
    """Parse ROI string min_x,max_x,min_y,max_y into four floats."""
    parts = [float(v.strip()) for v in roi_str.split(',')]
    if len(parts) != 4:
        raise ValueError('ROI must be "min_x,max_x,min_y,max_y"')
    return parts[0], parts[1], parts[2], parts[3]


def build_command_payload(args, role='node'):
    """Build UDS JSON request payload from parsed CLI arguments."""
    action = args.action
    if action == 'status':
        return {'cmd': 'status'}
    if action == 'set-param':
        payload = json.loads(args.params_json)
        payload['cmd'] = 'set_param'
        return payload
    if action == 'set':
        payload = parse_kv_params(args.pairs)
        payload['cmd'] = 'set_param'
        return payload
    if action == 'export-patch':
        x0, x1, y0, y1 = _parse_roi(args.roi)
        out_path = args.out or default_output_path('patch', role=role)
        return {
            'cmd': 'export_patch',
            'min_x': x0,
            'max_x': x1,
            'min_y': y0,
            'max_y': y1,
            'res': args.res,
            'margin': args.margin,
            'out': out_path,
        }
    if action == 'register-patch':
        return {
            'cmd': 'register_patch',
            'zone': args.zone,
            'yaml': args.yaml,
            'sigma': args.sigma,
        }
    if action == 'clear-patches':
        return {'cmd': 'clear_patches'}
    if action == 'relocalize':
        return {'cmd': 'relocalize'}
    if action == 'save-map':
        out_path = args.out or default_output_path('map', role=role)
        payload = {'cmd': 'save_map', 'out': out_path}
        if getattr(args, 'align', False):
            payload['auto_align'] = True
        return payload
    if action == 'save-session':
        out_path = args.out or default_output_path('session', role=role)
        return {'cmd': 'save_session', 'out': out_path}
    if action == 'record-start':
        out_path = args.out or default_output_path('record', role=role)
        return {
            'cmd': 'record_start',
            'out': out_path,
            'max_mb': args.max_mb,
            'max_files': args.max_files,
        }
    if action == 'record-stop':
        return {'cmd': 'record_stop'}
    if action == 'faults':
        return {'cmd': 'faults'}
    if action == 'sys-procs':
        return {'cmd': 'sys_procs', 'refresh': bool(args.refresh)}
    if action == 'blackbox-trigger':
        return {'cmd': 'blackbox_trigger', 'detail': args.detail}
    return json.loads(args.raw_json)


def format_overview_lines(status_resp, role):
    """Format status JSON into concise display lines for TUI and plain menu."""
    if not isinstance(status_resp, dict) or not status_resp.get('ok'):
        err = (status_resp or {}).get('error', 'no response')
        return [f'Status: OFFLINE ({err})']

    lines = []
    pose = status_resp.get('pose')
    if isinstance(pose, list) and len(pose) >= 3:
        deg = math.degrees(float(pose[2]))
        lines.append(
            f'Pose       : x={pose[0]:.3f} m  y={pose[1]:.3f} m  '
            f'yaw={pose[2]:.3f} rad ({deg:.1f} deg)')

    if role == 'mapper':
        kf = status_resp.get('num_keyframes', 0)
        sm = status_resp.get('num_finished_submaps', 0)
        lc = status_resp.get('num_loop_closures', 0)
        glc = status_resp.get('num_global_loop_closures', 0)
        lines.append(
            f'Mapping    : keyframes={kf}  submaps={sm}  loops={lc} (global={glc})')
        lines.append(
            f'Timing     : match={status_resp.get("match_cpu_ms", 0.0):.2f} ms  '
            f'loop={status_resp.get("loop_cpu_ms", 0.0):.2f} ms  '
            f'dropped={status_resp.get("worker_dropped", 0)}')
    else:
        st_code = status_resp.get('state', -1)
        st_name = LOCALIZER_STATE_NAMES.get(st_code, str(st_code))
        fine_on = 'ON' if status_resp.get('fine_on') else 'OFF'
        zones = status_resp.get('active_zones') or '-'
        patch_z = status_resp.get('active_patch_zone') or '-'
        lines.append(
            f'Localizer  : state={st_name}  fine={fine_on}  '
            f'zones={zones}  patch={patch_z}')
        lines.append(
            f'Timing     : match={status_resp.get("match_cpu_ms", 0.0):.2f} ms  '
            f'global={status_resp.get("global_cpu_ms", 0.0):.2f} ms  '
            f'dropped={status_resp.get("worker_dropped", 0)}  '
            f'gyro_bias={status_resp.get("gyro_bias", 0.0):.4f}')

    rec_on = 'REC' if status_resp.get('recording') else 'IDLE'
    lines.append(
        f'Recording  : {rec_on}  scans={status_resp.get("recorded_scans", 0)}  '
        f'results={status_resp.get("recorded_results", 0)}  '
        f'dropped={status_resp.get("recorder_dropped", 0)}')
    lines.append(
        f'Diagnostics: total_faults={status_resp.get("total_faults", 0)}  '
        f'blackbox_dumps={status_resp.get("blackbox_dumps", 0)}')

    if status_resp.get('governor_enabled'):
        lines.append(
            f'Governor   : state={status_resp.get("governor_state", "?")}  '
            f'cpu={status_resp.get("system_cpu_pct", 0.0):.1f}%  '
            f'temp={status_resp.get("max_temp_c", 0.0):.1f}C  '
            f'shed={status_resp.get("shed_level", 0)}')
        lines.append(
            f'Resources  : mem_avail={status_resp.get("mem_avail_mb", 0.0):.0f} MB  '
            f'disk_free={status_resp.get("disk_free_mb", 0.0):.0f} MB  '
            f'load1m={status_resp.get("loadavg_1m", 0.0):.2f}  '
            f'iowait={status_resp.get("iowait_pct", 0.0):.1f}%')
        lines.append(
            f'Pressure   : psi_cpu={status_resp.get("psi_cpu10", 0.0):.1f}  '
            f'psi_mem={status_resp.get("psi_mem10", 0.0):.1f}  '
            f'psi_io={status_resp.get("psi_io10", 0.0):.1f}  '
            f'jitter={status_resp.get("jitter_ms", 0.0):.2f} ms')
    else:
        lines.append('Governor   : disabled')
    return lines


def format_fault_lines(faults_resp, limit=15):
    """Format faults JSON into display rows as (severity, text) tuples."""
    if not isinstance(faults_resp, dict) or not faults_resp.get('ok'):
        err = (faults_resp or {}).get('error', 'no response')
        return [('ERROR', f'Faults unavailable: {err}')]

    total = faults_resp.get('total_faults', 0)
    items = faults_resp.get('faults', [])
    rows = [('HEADER', f'Total faults: {total}  (showing latest {min(len(items), limit)})')]
    if not items:
        rows.append(('INFO', 'No recent fault events.'))
        return rows

    for item in reversed(items[-limit:]):
        sev = str(item.get('severity', 'INFO')).upper()
        stamp = float(item.get('stamp_s', 0.0))
        code = item.get('code', '?')
        v1 = item.get('v1', 0.0)
        v2 = item.get('v2', 0.0)
        detail = item.get('detail', '')
        line = f'[{sev:<5}] t={stamp:9.2f}s  {code}  v1={v1:.2f} v2={v2:.2f}'
        if detail:
            line += f'  {detail}'
        rows.append((sev, line))
    return rows


def format_sys_procs_lines(procs_resp, limit=6):
    """Format sys_procs JSON into concise display lines."""
    if not isinstance(procs_resp, dict) or not procs_resp.get('ok'):
        err = (procs_resp or {}).get('error', 'no response')
        return [f'Sys-Procs unavailable: {err}']
    if not procs_resp.get('governor_enabled'):
        return ['Resource Governor is disabled on this node.']

    lines = []
    h = procs_resp.get('health', {})
    reason = procs_resp.get('trigger_reason', '-')
    lines.append(
        f'Snapshot: reason={reason}  cpu={h.get("system_cpu_pct", 0.0):.1f}%  '
        f'temp={h.get("max_temp_c", 0.0):.1f}C  '
        f'mem_avail={h.get("mem_avail_mb", 0.0):.0f} MB  '
        f'swap={h.get("swap_used_mb", 0.0):.0f} MB')

    top_cpu = procs_resp.get('top_cpu', [])[:limit]
    lines.append('Top CPU processes:')
    if not top_cpu:
        lines.append('  (none)')
    else:
        for p in top_cpu:
            lines.append(
                f'  PID {p.get("pid", 0):<6} cpu={p.get("cpu_pct", 0.0):5.1f}%  '
                f'rss={p.get("rss_mb", 0.0):6.1f} MB  [{p.get("state", "?")}]  '
                f'{p.get("comm", "")}')

    top_mem = procs_resp.get('top_mem', [])[:limit]
    lines.append('Top Memory processes:')
    if not top_mem:
        lines.append('  (none)')
    else:
        for p in top_mem:
            lines.append(
                f'  PID {p.get("pid", 0):<6} rss={p.get("rss_mb", 0.0):6.1f} MB  '
                f'cpu={p.get("cpu_pct", 0.0):5.1f}%  [{p.get("state", "?")}]  '
                f'{p.get("comm", "")}')
    return lines


def _safe_addstr(win, y, x, text, attr=0):
    """Write text clipped to window boundaries without raising curses.error."""
    max_y, max_x = win.getmaxyx()
    if y < 0 or y >= max_y or x >= max_x:
        return
    avail = max_x - x - 1
    if avail <= 0:
        return
    clipped = text[:avail]
    try:
        win.addstr(y, x, clipped, attr)
    except curses.error:
        pass


def _prompt_curses_input(stdscr, prompt, default_val=''):
    """Prompt for a single line of text at the bottom of the curses screen."""
    max_y, max_x = stdscr.getmaxyx()
    hint = f'{prompt} [{default_val}]: ' if default_val else f'{prompt}: '
    _safe_addstr(stdscr, max_y - 1, 0, ' ' * max(0, max_x - 1), curses.A_REVERSE)
    _safe_addstr(stdscr, max_y - 1, 0, hint, curses.A_REVERSE)
    stdscr.refresh()

    curses.echo()
    stdscr.nodelay(False)
    try:
        start_x = min(len(hint), max(0, max_x - 2))
        raw = stdscr.getstr(max_y - 1, start_x, max(1, max_x - start_x - 1))
        text = raw.decode('utf-8', errors='replace').strip()
    except (curses.error, KeyboardInterrupt):
        text = ''
    finally:
        curses.noecho()
        stdscr.nodelay(True)
    return text if text else default_val


class _TuiState:
    """Mutable state container for the curses TUI loop."""

    def __init__(self, sockets, active_idx, timeout_s, refresh_s):
        """Initialize TUI polling and navigation state."""
        self.sockets = sockets
        self.active_idx = active_idx
        self.timeout_s = timeout_s
        self.refresh_s = refresh_s
        self.tab = 1
        self.last_poll = 0.0
        self.status_resp = {}
        self.faults_resp = {}
        self.procs_resp = {}
        self.role = infer_role_from_path(self.current_sock)
        self.message = 'Ready. Press 1/2/3 for tabs, Tab to switch node, q to quit.'

    @property
    def current_sock(self):
        """Return currently selected socket path."""
        return self.sockets[self.active_idx][1]

    def poll(self, force_procs_refresh=False):
        """Poll active tab endpoints from current UDS socket."""
        sock = self.current_sock
        self.status_resp = send_uds_command(sock, {'cmd': 'status'}, timeout_s=self.timeout_s)
        self.role = infer_role_from_status(self.status_resp, sock)
        if self.tab == 2:
            self.faults_resp = send_uds_command(sock, {'cmd': 'faults'}, timeout_s=self.timeout_s)
        elif self.tab == 3:
            self.procs_resp = send_uds_command(
                sock, {'cmd': 'sys_procs', 'refresh': force_procs_refresh},
                timeout_s=self.timeout_s)
        self.last_poll = time.monotonic()

    def switch_socket(self):
        """Refresh discovered sockets and cycle to the next socket."""
        latest = discover_sockets()
        if latest:
            cur = self.current_sock
            self.sockets = latest
            paths = [p for _, p in latest]
            if cur in paths:
                self.active_idx = (paths.index(cur) + 1) % len(latest)
            else:
                self.active_idx = 0
        else:
            self.active_idx = (self.active_idx + 1) % len(self.sockets)
        self.role = infer_role_from_path(self.current_sock)
        self.message = f'Switched target -> {self.current_sock}'
        self.poll()


def _curses_main(stdscr, state):
    """Run the main curses rendering and keyboard event loop."""
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)

    has_colors = curses.has_colors()
    if has_colors:
        curses.start_color()
        curses.use_default_colors()
        curses.init_pair(1, curses.COLOR_GREEN, -1)
        curses.init_pair(2, curses.COLOR_YELLOW, -1)
        curses.init_pair(3, curses.COLOR_RED, -1)
        curses.init_pair(4, curses.COLOR_CYAN, -1)

    def _color(pair_id, extra=0):
        """Return curses color attribute when supported."""
        if has_colors:
            return curses.color_pair(pair_id) | extra
        return extra

    state.poll()

    while True:
        now = time.monotonic()
        if now - state.last_poll >= state.refresh_s:
            state.poll()

        stdscr.erase()
        max_y, max_x = stdscr.getmaxyx()

        online = bool(state.status_resp.get('ok'))
        badge = 'ONLINE' if online else 'OFFLINE'
        header = (
            f' scan_slam TUI | [{state.role.upper()}] {state.current_sock} '
            f'| {badge} | {state.refresh_s:.1f}s '
        )
        _safe_addstr(stdscr, 0, 0, header.ljust(max(0, max_x - 1)), curses.A_REVERSE)

        tab_bar = (
            f' {"[1] Overview" if state.tab == 1 else " 1  Overview "} | '
            f'{"[2] Faults" if state.tab == 2 else " 2  Faults "} | '
            f'{"[3] Sys-Procs" if state.tab == 3 else " 3  Sys-Procs "} | '
            f'Nodes: {len(state.sockets)} (Tab switch)'
        )
        _safe_addstr(stdscr, 1, 0, tab_bar, _color(4, curses.A_BOLD))
        _safe_addstr(stdscr, 2, 0, '-' * max(0, max_x - 1))

        body_top = 3
        body_bottom = max(body_top + 1, max_y - 3)
        avail_rows = body_bottom - body_top

        if state.tab == 1:
            lines = format_overview_lines(state.status_resp, state.role)
            for idx, line in enumerate(lines[:avail_rows]):
                attr = 0
                if 'OFFLINE' in line:
                    attr = _color(3, curses.A_BOLD)
                elif 'REC' in line and line.startswith('Recording'):
                    attr = _color(1, curses.A_BOLD)
                _safe_addstr(stdscr, body_top + idx, 1, line, attr)
        elif state.tab == 2:
            rows = format_fault_lines(state.faults_resp, limit=max(1, avail_rows - 1))
            for idx, (sev, text) in enumerate(rows[:avail_rows]):
                attr = 0
                if sev in ('ERROR', 'CRITICAL', 'FATAL'):
                    attr = _color(3, curses.A_BOLD)
                elif sev == 'WARN' or sev == 'WARNING':
                    attr = _color(2)
                elif sev == 'HEADER':
                    attr = curses.A_BOLD
                _safe_addstr(stdscr, body_top + idx, 1, text, attr)
        else:
            proc_limit = max(2, (avail_rows - 4) // 2)
            lines = format_sys_procs_lines(state.procs_resp, limit=proc_limit)
            for idx, line in enumerate(lines[:avail_rows]):
                attr = curses.A_BOLD if line.startswith('Top ') else 0
                _safe_addstr(stdscr, body_top + idx, 1, line, attr)

        if state.role == 'mapper':
            keys_line = (
                ' [r]Rec [b]BB [m]SaveMap [a]AlignMap [s]Session '
                '[f]Refr [Tab]Node [1-3]Tab [q]Quit'
            )
        else:
            keys_line = (
                ' [r]Rec [b]Blackbox [g]Relocalize [p]SetParam '
                '[f]Refresh [Tab]Node [1-3]Tab [q]Quit'
            )
        _safe_addstr(stdscr, max_y - 2, 0, keys_line.ljust(max(0, max_x - 1)), curses.A_REVERSE)
        _safe_addstr(stdscr, max_y - 1, 0, f' {state.message}')
        stdscr.refresh()

        ch = stdscr.getch()
        if ch == -1:
            time.sleep(0.05)
            continue

        if ch in (ord('q'), ord('Q')):
            break
        if ch == ord('1'):
            state.tab = 1
            state.poll()
        elif ch == ord('2'):
            state.tab = 2
            state.poll()
        elif ch == ord('3'):
            state.tab = 3
            state.poll()
        elif ch == 9:  # Tab
            state.switch_socket()
        elif ch in (ord('f'), ord('F')):
            state.poll(force_procs_refresh=(state.tab == 3))
            state.message = 'Refreshed.'
        elif ch in (ord('r'), ord('R')):
            if state.status_resp.get('recording'):
                resp = send_uds_command(
                    state.current_sock, {'cmd': 'record_stop'}, timeout_s=state.timeout_s)
                state.message = (
                    'Recording stopped.' if resp.get('ok')
                    else f'record_stop failed: {resp.get("error")}'
                )
            else:
                def_out = default_output_path('record', role=state.role)
                out_path = _prompt_curses_input(stdscr, 'Record path', def_out)
                resp = send_uds_command(
                    state.current_sock,
                    {'cmd': 'record_start', 'out': out_path, 'max_mb': 0.0, 'max_files': 5},
                    timeout_s=state.timeout_s)
                state.message = (
                    f'Recording -> {out_path}' if resp.get('ok')
                    else f'record_start failed: {resp.get("error")}'
                )
            state.poll()
        elif ch in (ord('b'), ord('B')):
            detail = _prompt_curses_input(stdscr, 'Blackbox detail', 'tui_manual')
            resp = send_uds_command(
                state.current_sock, {'cmd': 'blackbox_trigger', 'detail': detail},
                timeout_s=state.timeout_s)
            state.message = (
                f'Blackbox triggered ({detail}).' if resp.get('ok')
                else f'blackbox_trigger failed: {resp.get("error")}'
            )
            state.poll()
        elif ch in (ord('m'), ord('M'), ord('a'), ord('A')):
            do_align = ch in (ord('a'), ord('A'))
            def_out = default_output_path('map', role=state.role)
            prompt = 'Save aligned map base' if do_align else 'Save map base'
            out_path = _prompt_curses_input(stdscr, prompt, def_out)
            req = {'cmd': 'save_map', 'out': out_path}
            if do_align:
                req['auto_align'] = True
            resp = send_uds_command(
                state.current_sock, req, timeout_s=max(state.timeout_s, 30.0))
            tag = 'aligned map' if do_align else 'map'
            state.message = (
                f'Saved {tag} -> {out_path}.pgm/.yaml' if resp.get('ok')
                else f'save_map failed: {resp.get("error")}'
            )
            state.poll()
        elif ch in (ord('s'), ord('S')):
            def_out = default_output_path('session', role=state.role)
            out_path = _prompt_curses_input(stdscr, 'Save session', def_out)
            resp = send_uds_command(
                state.current_sock, {'cmd': 'save_session', 'out': out_path},
                timeout_s=max(state.timeout_s, 30.0))
            state.message = (
                f'Saved session -> {out_path}' if resp.get('ok')
                else f'save_session failed: {resp.get("error")}'
            )
            state.poll()
        elif ch in (ord('g'), ord('G')):
            resp = send_uds_command(
                state.current_sock, {'cmd': 'relocalize'}, timeout_s=state.timeout_s)
            state.message = (
                'Relocalization requested.' if resp.get('ok')
                else f'relocalize failed: {resp.get("error")}'
            )
            state.poll()
        elif ch in (ord('p'), ord('P')):
            raw = _prompt_curses_input(stdscr, 'Set params (key=val ...)', '')
            if raw:
                try:
                    payload = parse_kv_params(raw.split())
                    payload['cmd'] = 'set_param'
                    resp = send_uds_command(
                        state.current_sock, payload, timeout_s=state.timeout_s)
                    state.message = (
                        f'Updated params: {raw}' if resp.get('ok')
                        else f'set_param failed: {resp.get("error")}'
                    )
                except ValueError as exc:
                    state.message = f'Invalid params: {exc}'
                state.poll()


def run_plain_menu(sock_path, timeout_s=5.0, input_fn=input, output_fn=print):
    """Run an interactive numbered text menu fallback when curses or TTY is unavailable."""
    discovered = discover_sockets()
    sockets = discovered if discovered else [(infer_role_from_path(sock_path), sock_path)]
    paths = [p for _, p in sockets]
    if sock_path not in paths:
        sockets.insert(0, (infer_role_from_path(sock_path), sock_path))
    idx = [p for _, p in sockets].index(sock_path)

    while True:
        cur_sock = sockets[idx][1]
        status_resp = send_uds_command(cur_sock, {'cmd': 'status'}, timeout_s=timeout_s)
        role = infer_role_from_status(status_resp, cur_sock)

        output_fn(f'\n=== scan_slam Control [{role.upper()}] ({cur_sock}) ===')
        for line in format_overview_lines(status_resp, role):
            output_fn('  ' + line)
        output_fn(
            'Actions: [1]Status  [2]Faults  [3]Sys-Procs  [4]Rec Start/Stop  '
            '[5]Blackbox  [6]Save Map  [7]Save Session  [8]Relocalize  '
            '[9]Set Param  [0]Switch Node  [q]Quit'
        )
        try:
            choice = input_fn('Select> ').strip().lower()
        except EOFError:
            return 0

        if choice in ('q', 'quit', 'exit'):
            return 0
        if choice == '1':
            continue
        if choice == '2':
            resp = send_uds_command(cur_sock, {'cmd': 'faults'}, timeout_s=timeout_s)
            for _, text in format_fault_lines(resp):
                output_fn('  ' + text)
        elif choice == '3':
            resp = send_uds_command(
                cur_sock, {'cmd': 'sys_procs', 'refresh': True}, timeout_s=timeout_s)
            for line in format_sys_procs_lines(resp):
                output_fn('  ' + line)
        elif choice == '4':
            if status_resp.get('recording'):
                resp = send_uds_command(cur_sock, {'cmd': 'record_stop'}, timeout_s=timeout_s)
                output_fn(json.dumps(resp, ensure_ascii=False))
            else:
                def_out = default_output_path('record', role=role)
                out_path = input_fn(f'Record path [{def_out}]: ').strip() or def_out
                resp = send_uds_command(
                    cur_sock,
                    {'cmd': 'record_start', 'out': out_path, 'max_mb': 0.0, 'max_files': 5},
                    timeout_s=timeout_s)
                output_fn(json.dumps(resp, ensure_ascii=False))
        elif choice == '5':
            detail = input_fn('Detail [menu_manual]: ').strip() or 'menu_manual'
            resp = send_uds_command(
                cur_sock, {'cmd': 'blackbox_trigger', 'detail': detail}, timeout_s=timeout_s)
            output_fn(json.dumps(resp, ensure_ascii=False))
        elif choice == '6':
            def_out = default_output_path('map', role=role)
            out_path = input_fn(f'Save map base [{def_out}]: ').strip() or def_out
            align_ans = input_fn('Auto-align walls? [y/N]: ').strip().lower()
            req = {'cmd': 'save_map', 'out': out_path}
            if align_ans in ('y', 'yes'):
                req['auto_align'] = True
            resp = send_uds_command(cur_sock, req, timeout_s=max(timeout_s, 30.0))
            output_fn(json.dumps(resp, ensure_ascii=False))
        elif choice == '7':
            def_out = default_output_path('session', role=role)
            out_path = input_fn(f'Save session [{def_out}]: ').strip() or def_out
            resp = send_uds_command(
                cur_sock, {'cmd': 'save_session', 'out': out_path}, timeout_s=max(timeout_s, 30.0))
            output_fn(json.dumps(resp, ensure_ascii=False))
        elif choice == '8':
            resp = send_uds_command(cur_sock, {'cmd': 'relocalize'}, timeout_s=timeout_s)
            output_fn(json.dumps(resp, ensure_ascii=False))
        elif choice == '9':
            raw = input_fn('Params (key=val ...): ').strip()
            if raw:
                try:
                    payload = parse_kv_params(raw.split())
                    payload['cmd'] = 'set_param'
                    resp = send_uds_command(cur_sock, payload, timeout_s=timeout_s)
                    output_fn(json.dumps(resp, ensure_ascii=False))
                except ValueError as exc:
                    output_fn(f'Error: {exc}')
        elif choice == '0':
            idx = (idx + 1) % len(sockets)
        else:
            output_fn(f'Unknown selection: {choice}')


def run_tui(sock_path, timeout_s=5.0, refresh_s=1.0, force_plain=False):
    """Launch curses TUI or fall back to plain numbered menu if unavailable."""
    is_tty = sys.stdin.isatty() and sys.stdout.isatty()
    if force_plain or curses is None or not is_tty:
        return run_plain_menu(sock_path, timeout_s=timeout_s)

    discovered = discover_sockets()
    sockets = discovered if discovered else [(infer_role_from_path(sock_path), sock_path)]
    paths = [p for _, p in sockets]
    if sock_path not in paths:
        sockets.insert(0, (infer_role_from_path(sock_path), sock_path))
    active_idx = [p for _, p in sockets].index(sock_path)

    state = _TuiState(sockets, active_idx, timeout_s=timeout_s, refresh_s=max(0.2, refresh_s))
    try:
        curses.wrapper(_curses_main, state)
        return 0
    except curses.error:
        return run_plain_menu(sock_path, timeout_s=timeout_s)


def build_parser():
    """Build scan_slam_ctl CLI argument parser."""
    p = argparse.ArgumentParser(
        description=(
            'Sidecar UDS JSON-Line control CLI & TUI for scan_slam '
            '(run with no subcommand to open interactive TUI)'
        ))
    p.add_argument(
        '--sock', default=None,
        help='Unix domain socket path (auto-detected if omitted)')
    p.add_argument(
        '-t', '--target', choices=('auto', 'mapper', 'localizer'), default='auto',
        help='Target node role for socket auto-detection (default: auto)')
    p.add_argument(
        '-m', '--mapper', action='store_const', const='mapper', dest='target',
        help='Shortcut for --target mapper')
    p.add_argument(
        '-l', '--localizer', action='store_const', const='localizer', dest='target',
        help='Shortcut for --target localizer')
    p.add_argument('--timeout', type=float, default=5.0, help='Socket timeout in seconds')
    p.add_argument(
        '--refresh', type=float, default=1.0,
        help='TUI refresh interval in seconds (default: 1.0)')
    p.add_argument(
        '--plain', action='store_true',
        help='Use plain numbered text menu instead of curses TUI')

    sub = p.add_subparsers(dest='action')

    sub.add_parser('tui', help='Launch interactive TUI dashboard (default when no action given)')
    sub.add_parser('status', help='Query live diagnostics JSON')

    sp_set = sub.add_parser('set-param', help='Hot-update runtime parameters from JSON object')
    sp_set.add_argument('params_json', help='JSON object, e.g. \'{"scan_stack_frames":5}\'')

    sp_set_kv = sub.add_parser(
        'set', help='Hot-update runtime parameters using key=value shorthand')
    sp_set_kv.add_argument(
        'pairs', nargs='+', help='One or more key=value pairs, e.g. fine_mode=true min_score=0.6')

    sp_ep = sub.add_parser('export-patch', help='Export ROI high-res patch map from mapper')
    sp_ep.add_argument('--roi', required=True, help='min_x,max_x,min_y,max_y')
    sp_ep.add_argument('--res', type=float, default=0.02, help='Patch resolution in meters')
    sp_ep.add_argument('--margin', type=float, default=1.0, help='ROI margin in meters')
    sp_ep.add_argument(
        '--out', default=None,
        help='Output base path (default: /tmp/scan_slam_patch_<timestamp>)')

    sp_rp = sub.add_parser('register-patch', help='Hot-register local fine patch for a zone')
    sp_rp.add_argument('--zone', required=True, help='SemanticZone id or name')
    sp_rp.add_argument('--yaml', required=True, help='Patch map .yaml path')
    sp_rp.add_argument('--sigma', type=float, default=0.08, help='Likelihood field sigma (m)')

    sub.add_parser('clear-patches', help='Clear all registered local zone patches')
    sub.add_parser('relocalize', help='Trigger global relocalization')

    sp_sm = sub.add_parser('save-map', help='Finalize and save global map (.pgm + .yaml)')
    sp_sm.add_argument(
        '--out', default=None,
        help='Output base path (default: /tmp/scan_slam_map_<timestamp>)')
    sp_sm.add_argument(
        '--align', action='store_true',
        help='Auto-align dominant wall axes (Manhattan) before exporting map')

    sp_ss = sub.add_parser('save-session', help='Save binary .ssmap session')
    sp_ss.add_argument(
        '--out', default=None,
        help='Output .ssmap file path (default: /tmp/scan_slam_session_<timestamp>.ssmap)')

    sp_rs = sub.add_parser('record-start', help='Start async zero-ROS SLOCRAW1 raw+algo recording')
    sp_rs.add_argument(
        '--out', default=None,
        help='Output SLOCRAW1 file path (default: /tmp/scan_slam_<role>_<timestamp>.slocraw)')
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
    """CLI entry point: launch TUI when no subcommand is given, else execute one-shot command."""
    parser = build_parser()
    args = parser.parse_args(argv)
    sock_path = resolve_socket(args.sock, target=args.target)

    if args.action is None or args.action == 'tui':
        return run_tui(
            sock_path,
            timeout_s=args.timeout,
            refresh_s=args.refresh,
            force_plain=args.plain,
        )

    role = infer_role_from_path(sock_path)
    try:
        payload = build_command_payload(args, role=role)
    except (ValueError, json.JSONDecodeError) as exc:
        print(json.dumps({'ok': False, 'error': str(exc)}, indent=2, ensure_ascii=False))
        return 2

    resp = send_uds_command(sock_path, payload, timeout_s=args.timeout)
    if 'out' in payload and isinstance(resp, dict) and 'out' not in resp and resp.get('ok'):
        resp['out'] = payload['out']
    print(json.dumps(resp, indent=2, ensure_ascii=False))
    return 0 if resp.get('ok', False) else 1


if __name__ == '__main__':
    sys.exit(main())
