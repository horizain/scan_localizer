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
"""Offline inspector, CRC32 verifier, visualizer, and .slocds exporter for SLOCBB03 bundles."""

import argparse
from bisect import bisect_left
from collections import Counter
import csv
from dataclasses import dataclass, field
import math
import os
import struct
import sys
from typing import List, Optional, Tuple
import zlib

MAGIC = b'SLOCBB03'
FORMAT_VERSION = 3
MAX_BUNDLE_ODOMS = 200000
MAX_BUNDLE_IMUS = 400000
MAX_BUNDLE_SCANS = 50000
MAX_BUNDLE_FAULTS = 10000
MAX_BUNDLE_SYS_SNAPSHOTS = 512
MAX_TOP_PROCS = 32
FLAG_HAS_SYS_SNAPSHOTS = 1 << 3
MAX_SCAN_POINTS = 2048
MAX_META_STR_LEN = 8192

TRIGGER_NAMES = {
    0: 'NONE',
    1: 'ENTER_GLOBAL',
    2: 'ENTER_LOST',
    3: 'WALL_PHYS_REJECT',
    4: 'REJECT_STREAK',
    5: 'EXTERNAL_REQUEST',
    6: 'GLOBAL_CHECKPOINT',
    7: 'ENTER_DEGRADED',
    8: 'SENSOR_ANOMALY',
    9: 'CALIB_ALARM',
    10: 'GLOBAL_FAILURE',
    11: 'MAP_MATCH_FAILURE',
    12: 'MAP_WRITE_GUARD',
    13: 'MAP_LOOP_ANOMALY',
    14: 'IO_OR_SYSTEM_ERROR',
}

ROLE_NAMES = {
    0: 'unknown',
    1: 'localizer',
    2: 'mapper',
}

STATE_NAMES = {
    0: 'UNINIT',
    1: 'TRACKING',
    2: 'DEGRADED',
    3: 'LOST',
    4: 'GLOBAL',
}

GATE_FLAGS = [
    (1 << 0, 'kInvalid'),
    (1 << 1, 'kInlier'),
    (1 << 2, 'kScore'),
    (1 << 3, 'kWallPhys'),
    (1 << 4, 'kCov'),
    (1 << 5, 'kMahal'),
]

DIAG_EXTRA_FLAGS = [
    (1 << 0, 'odom_jump'),
    (1 << 1, 'odom_jump_fallback'),
    (1 << 2, 'kidnap_triggered'),
    (1 << 3, 'ekf_solve_failed'),
    (1 << 4, 'ekf_update_clamped'),
    (1 << 5, 'gyro_bias_saturated'),
    (1 << 6, 'global_timeout_lost'),
]

FAULT_SOURCE_NAMES = {
    0: 'SYSTEM',
    1: 'LOCALIZER',
    2: 'MAPPER',
}

FAULT_SEVERITY_NAMES = {
    0: 'INFO',
    1: 'WARN',
    2: 'ERROR',
    3: 'CRITICAL',
}

FAULT_CODE_NAMES = {
    0: 'NONE',
    1: 'EMPTY_OR_INVALID_SCAN',
    2: 'TIMESTAMP_ROLLBACK',
    3: 'ODOM_UNAVAILABLE',
    4: 'ODOM_STALE',
    5: 'ODOM_JUMP',
    6: 'IMU_NON_FINITE',
    7: 'IMU_DT_REJECTED',
    8: 'GYRO_BIAS_SATURATED',
    9: 'CALIB_ODOM_SCALE_DRIFT',
    10: 'CALIB_EXTRINSIC_LOOSENED',
    11: 'RECORDER_DROPPED',
    12: 'RECORDER_WRITE_FAILED',
    13: 'BLACKBOX_SNAPSHOT_DROPPED',
    14: 'BLACKBOX_WRITE_FAILED',
    15: 'MANUAL_BLACKBOX_TRIGGER',
    16: 'ROS_TF_EXTRINSIC_FAILED',
    17: 'GOV_THERMAL_THROTTLE',
    18: 'GOV_OVERLOAD_SHEDDING',
    19: 'GOV_RUNAWAY_THREAD',
    20: 'GOV_RSS_LIMIT_EXCEEDED',
    21: 'SYS_CPU_FREQ_THROTTLED',
    22: 'SYS_IO_STALL',
    23: 'SYS_MEMORY_PRESSURE',
    24: 'SYS_CLOCK_JUMP',
    25: 'SYS_DISK_LOW',
    100: 'LOC_NO_MAP',
    101: 'LOC_MAP_LOAD_FAILED',
    102: 'LOC_SEMANTIC_ZONE_LOAD_FAILED',
    103: 'LOC_ZONE_PATCH_FAILED',
    104: 'LOC_POSE_PERSIST_SAVE_FAILED',
    105: 'LOC_POSE_PERSIST_LOAD_FAILED',
    106: 'LOC_GATE_INVALID',
    107: 'LOC_GATE_INLIER',
    108: 'LOC_GATE_SCORE',
    109: 'LOC_GATE_WALL_PHYS',
    110: 'LOC_GATE_COV',
    111: 'LOC_GATE_MAHAL',
    112: 'LOC_REJECT_STREAK',
    113: 'LOC_ENTER_DEGRADED',
    114: 'LOC_ENTER_LOST',
    115: 'LOC_ENTER_GLOBAL',
    116: 'LOC_KIDNAP_ANOMALY_TRIGGER',
    117: 'LOC_GLOBAL_SEARCH_FAILED',
    118: 'LOC_GLOBAL_SEARCH_TIMEOUT',
    119: 'LOC_GLOBAL_WORKER_DROPPED',
    120: 'LOC_GLOBAL_TIMEOUT_ESCALATED_LOST',
    121: 'LOC_EKF_UPDATE_CLAMPED',
    122: 'LOC_EKF_SOLVE_FAILED',
    123: 'LOC_ODOM_JUMP_FALLBACK',
    200: 'MAP_MATCH_FAILED',
    201: 'MAP_MATCH_LOW_SCORE',
    202: 'MAP_MATCH_LOW_INLIER',
    203: 'MAP_MATCH_LOW_OVERLAP',
    204: 'MAP_MATCH_FAILURE_STREAK',
    205: 'MAP_ANOMALOUS_ROT_JUMP',
    206: 'MAP_RAPID_TURN_WRITE_GUARD',
    207: 'MAP_WRITE_BLOCKED',
    208: 'MAP_PRIOR_FUSION_SOLVE_FAILED',
    209: 'MAP_INTENSITY_MULTIPEAK_ABSTAIN',
    210: 'MAP_INTENSITY_LOOP_BLOCKED_BY_OBS',
    211: 'MAP_LOCAL_LOOP_PCM_REJECTED',
    212: 'MAP_GLOBAL_LOOP_CONSISTENCY_REJECTED',
    213: 'MAP_LOOP_WORKER_DROPPED',
    214: 'MAP_POSE_GRAPH_NOT_CONVERGED',
    215: 'MAP_SAVE_MAP_FAILED',
    216: 'MAP_SAVE_ROI_PATCH_FAILED',
    217: 'MAP_SAVE_SESSION_FAILED',
    218: 'MAP_LOAD_SESSION_FAILED',
    219: 'MAP_ASYNC_FINALIZE_TIMEOUT',
    220: 'MAP_CONTINUOUS_TIME_FAILED',
}


@dataclass
class OdomRecord:
    """Single odom/twist/IMU sample stored in a SLOCBB03 bundle."""

    stamp_s: float
    x: float
    y: float
    theta: float
    vx: float
    vy: float
    wz: float
    imu_yaw: float
    has_imu: bool


@dataclass
class ImuRecord:
    """Single raw IMU gyro sample stored in a SLOCBB03 bundle."""

    stamp_s: float
    wz: float


@dataclass
class ScanRecord:
    """Single scan + diagnostic snapshot stored in a SLOCBB03 bundle."""

    stamp_s: float
    x: float
    y: float
    theta: float
    state: int
    accepted: bool
    score: float
    inlier_ratio: float
    reject_streak: int
    reject_flags: int
    raw_score: float
    raw_inlier: float
    wall_visibility: float
    frontier_visibility: float
    short_ratio: float
    frontier_ratio: float
    mahal_dist: float
    diag_extra_flags: int
    points: List[Tuple[float, float]]
    intensities: List[float] = field(default_factory=list)


@dataclass
class FaultRecord:
    """Single structured fault event stored in a SLOCBB03 bundle."""

    stamp_s: float
    source: int
    severity: int
    code: int
    value1: float
    value2: float
    detail: str

    @property
    def source_name(self) -> str:
        """Return human-readable fault source name."""
        return FAULT_SOURCE_NAMES.get(self.source, f'SRC({self.source})')

    @property
    def severity_name(self) -> str:
        """Return human-readable fault severity name."""
        return FAULT_SEVERITY_NAMES.get(self.severity, f'SEV({self.severity})')

    @property
    def code_name(self) -> str:
        """Return human-readable fault code name."""
        return FAULT_CODE_NAMES.get(self.code, f'CODE({self.code})')


@dataclass
class ExternalProcRecord:
    """Single external process/thread resource entry in a SLOCBB03 system snapshot."""

    pid: int
    tid: int
    comm: str
    cmdline: str
    cpu_pct: float
    rss_mb: float
    state: str


@dataclass
class SysSnapshotRecord:
    """System health + Top-N external process snapshot stored in SLOCBB03."""

    stamp_s: float
    trigger_reason: str
    system_cpu_pct: float
    iowait_pct: float
    max_temp_c: float
    cpu_freq_ratio: float
    psi_cpu_some10: float
    psi_mem_some10: float
    psi_io_some10: float
    mem_total_mb: float
    mem_available_mb: float
    swap_used_mb: float
    loadavg_1m: float
    disk_free_mb: float
    wakeup_jitter_ms: float
    clock_jump_ms: float
    scan_dt_max_ms: float
    d_state_count: int
    pgmajfault_delta: int
    valid_flags: int
    top_cpu: List[ExternalProcRecord] = field(default_factory=list)
    top_mem: List[ExternalProcRecord] = field(default_factory=list)


@dataclass
class BlackboxBundle:
    """Parsed SLOCBB03 self-describing blackbox accident bundle."""

    trigger_stamp_s: float
    reason: int
    role: int = 1
    seq_id: int = 0
    sw_version: str = ''
    map_hash: str = ''
    active_zones: str = ''
    config_json: str = ''
    odoms: List[OdomRecord] = field(default_factory=list)
    imus: List[ImuRecord] = field(default_factory=list)
    scans: List[ScanRecord] = field(default_factory=list)
    faults: List[FaultRecord] = field(default_factory=list)
    sys_snapshots: List[SysSnapshotRecord] = field(default_factory=list)

    @property
    def reason_name(self) -> str:
        """Return human-readable trigger reason."""
        return TRIGGER_NAMES.get(self.reason, f'UNKNOWN({self.reason})')

    @property
    def role_name(self) -> str:
        """Return human-readable recorder role."""
        return ROLE_NAMES.get(self.role, f'UNKNOWN({self.role})')


def decode_gate_flags(flags: int) -> str:
    """Return human-readable GateFlag bitmask string."""
    if flags == 0:
        return 'kNone'
    names = [name for bit, name in GATE_FLAGS if (flags & bit) != 0]
    return '|'.join(names) if names else f'0x{flags:x}'


def _read_str16(data: bytes, offset: int, limit: int, max_len: int) -> Tuple[str, int]:
    if offset + 2 > limit:
        raise ValueError('Truncated SLOCBB03 string length')
    (slen,) = struct.unpack_from('<H', data, offset)
    offset += 2
    if slen > max_len or offset + slen > limit:
        raise ValueError(f'Invalid SLOCBB03 string length {slen}')
    text = data[offset:offset + slen].decode('utf-8', errors='replace')
    return text, offset + slen


def load_slocbb(path: str) -> BlackboxBundle:
    """Parse and CRC32-verify a SLOCBB03 binary bundle produced by BlackboxRecorder."""
    with open(path, 'rb') as f:
        data = f.read()

    if len(data) < 16:
        raise ValueError(f'File too small to be a valid SLOCBB03 bundle: {path}')

    payload_len = len(data) - 4
    (stored_crc,) = struct.unpack_from('<I', data, payload_len)
    actual_crc = zlib.crc32(data[:payload_len]) & 0xFFFFFFFF
    if stored_crc != actual_crc:
        raise ValueError(
            f'CRC32 mismatch in {path}: stored=0x{stored_crc:08x}, actual=0x{actual_crc:08x}'
        )

    header_fmt = '<8sIIdBBIIIII'
    header_size = struct.calcsize(header_fmt)
    if payload_len < header_size:
        raise ValueError(f'Truncated SLOCBB03 header: {path}')

    (
        magic, version, flags, trig_s, reason, role, seq_id,
        n_odoms, n_imus, n_scans, n_faults,
    ) = struct.unpack_from(header_fmt, data, 0)
    if magic != MAGIC:
        raise ValueError(f'Invalid magic {magic!r}, expected {MAGIC!r}')
    if version != FORMAT_VERSION:
        raise ValueError(f'Unsupported .slocbb format version {version}')
    if (
        n_odoms > MAX_BUNDLE_ODOMS
        or n_imus > MAX_BUNDLE_IMUS
        or n_scans > MAX_BUNDLE_SCANS
        or n_faults > MAX_BUNDLE_FAULTS
    ):
        raise ValueError('SLOCBB03 record counts out of bounds')

    offset = header_size
    sw_version, offset = _read_str16(data, offset, payload_len, MAX_META_STR_LEN)
    map_hash, offset = _read_str16(data, offset, payload_len, MAX_META_STR_LEN)
    active_zones, offset = _read_str16(data, offset, payload_len, MAX_META_STR_LEN)
    config_json, offset = _read_str16(data, offset, payload_len, MAX_META_STR_LEN)

    odom_fmt = '<ddddfffdB'
    odom_size = struct.calcsize(odom_fmt)
    odoms: List[OdomRecord] = []
    for _ in range(n_odoms):
        if offset + odom_size > payload_len:
            raise ValueError('Truncated SLOCBB03 while reading odom records')
        vals = struct.unpack_from(odom_fmt, data, offset)
        offset += odom_size
        odoms.append(OdomRecord(
            stamp_s=vals[0], x=vals[1], y=vals[2], theta=vals[3],
            vx=vals[4], vy=vals[5], wz=vals[6], imu_yaw=vals[7], has_imu=bool(vals[8]),
        ))

    imu_fmt = '<dd'
    imu_size = struct.calcsize(imu_fmt)
    imus: List[ImuRecord] = []
    for _ in range(n_imus):
        if offset + imu_size > payload_len:
            raise ValueError('Truncated SLOCBB03 while reading IMU records')
        st, wz = struct.unpack_from(imu_fmt, data, offset)
        offset += imu_size
        imus.append(ImuRecord(stamp_s=st, wz=wz))

    scan_fmt = '<ddddBBddiIdddddddHHB'
    scan_size = struct.calcsize(scan_fmt)
    scans: List[ScanRecord] = []
    for _ in range(n_scans):
        if offset + scan_size > payload_len:
            raise ValueError('Truncated SLOCBB03 while reading scan header')
        vals = struct.unpack_from(scan_fmt, data, offset)
        offset += scan_size
        extra_flags = vals[17]
        npts = vals[18]
        has_int = bool(vals[19])
        if npts > MAX_SCAN_POINTS:
            raise ValueError(f'Scan point count {npts} exceeds limit {MAX_SCAN_POINTS}')
        pts_bytes = npts * 2 * 4
        if offset + pts_bytes > payload_len:
            raise ValueError('Truncated SLOCBB03 while reading scan points')
        pts: List[Tuple[float, float]] = []
        if npts > 0:
            floats = struct.unpack_from(f'<{npts * 2}f', data, offset)
            offset += pts_bytes
            pts = [(floats[2 * i], floats[2 * i + 1]) for i in range(npts)]
        intens: List[float] = []
        if has_int and npts > 0:
            int_bytes = npts * 4
            if offset + int_bytes > payload_len:
                raise ValueError('Truncated SLOCBB03 while reading scan intensities')
            intens = list(struct.unpack_from(f'<{npts}f', data, offset))
            offset += int_bytes
        scans.append(ScanRecord(
            stamp_s=vals[0], x=vals[1], y=vals[2], theta=vals[3],
            state=vals[4], accepted=bool(vals[5]), score=vals[6], inlier_ratio=vals[7],
            reject_streak=vals[8], reject_flags=vals[9], raw_score=vals[10],
            raw_inlier=vals[11], wall_visibility=vals[12], frontier_visibility=vals[13],
            short_ratio=vals[14], frontier_ratio=vals[15], mahal_dist=vals[16],
            diag_extra_flags=extra_flags, points=pts, intensities=intens,
        ))

    fault_fmt = '<dBBHdd'
    fault_size = struct.calcsize(fault_fmt)
    faults: List[FaultRecord] = []
    for _ in range(n_faults):
        if offset + fault_size > payload_len:
            raise ValueError('Truncated SLOCBB03 while reading fault header')
        fvals = struct.unpack_from(fault_fmt, data, offset)
        offset += fault_size
        detail, offset = _read_str16(data, offset, payload_len, 256)
        faults.append(FaultRecord(
            stamp_s=fvals[0], source=fvals[1], severity=fvals[2], code=fvals[3],
            value1=fvals[4], value2=fvals[5], detail=detail,
        ))

    sys_snapshots: List[SysSnapshotRecord] = []
    if (flags & FLAG_HAS_SYS_SNAPSHOTS) != 0:
        if offset + 4 > payload_len:
            raise ValueError('Truncated SLOCBB03 while reading sys_snapshot count')
        (n_sys,) = struct.unpack_from('<I', data, offset)
        offset += 4
        if n_sys > MAX_BUNDLE_SYS_SNAPSHOTS:
            raise ValueError('SLOCBB03 sys_snapshot count out of bounds')
        health_fmt = '<15fIIB'
        health_size = struct.calcsize(health_fmt)
        proc_fmt = '<iiffB'
        proc_size = struct.calcsize(proc_fmt)

        def _read_proc_list() -> List[ExternalProcRecord]:
            nonlocal offset
            if offset + 2 > payload_len:
                raise ValueError('Truncated SLOCBB03 while reading proc count')
            (cnt,) = struct.unpack_from('<H', data, offset)
            offset += 2
            if cnt > MAX_TOP_PROCS:
                raise ValueError('SLOCBB03 proc entry count out of bounds')
            entries: List[ExternalProcRecord] = []
            for _ in range(cnt):
                if offset + proc_size > payload_len:
                    raise ValueError('Truncated SLOCBB03 while reading proc entry')
                pid, tid, cpu_p, rss_m, st_b = struct.unpack_from(proc_fmt, data, offset)
                offset += proc_size
                comm, offset = _read_str16(data, offset, payload_len, 64)
                cmd, offset = _read_str16(data, offset, payload_len, 128)
                entries.append(ExternalProcRecord(
                    pid=pid, tid=tid, comm=comm, cmdline=cmd,
                    cpu_pct=cpu_p, rss_mb=rss_m, state=chr(st_b),
                ))
            return entries

        for _ in range(n_sys):
            if offset + 8 > payload_len:
                raise ValueError('Truncated SLOCBB03 while reading sys_snapshot stamp')
            (s_stamp,) = struct.unpack_from('<d', data, offset)
            offset += 8
            trig_reason, offset = _read_str16(data, offset, payload_len, 64)
            if offset + health_size > payload_len:
                raise ValueError('Truncated SLOCBB03 while reading sys_snapshot health')
            hv = struct.unpack_from(health_fmt, data, offset)
            offset += health_size
            top_cpu = _read_proc_list()
            top_mem = _read_proc_list()
            sys_snapshots.append(SysSnapshotRecord(
                stamp_s=s_stamp, trigger_reason=trig_reason,
                system_cpu_pct=hv[0], iowait_pct=hv[1], max_temp_c=hv[2],
                cpu_freq_ratio=hv[3], psi_cpu_some10=hv[4], psi_mem_some10=hv[5],
                psi_io_some10=hv[6], mem_total_mb=hv[7], mem_available_mb=hv[8],
                swap_used_mb=hv[9], loadavg_1m=hv[10], disk_free_mb=hv[11],
                wakeup_jitter_ms=hv[12], clock_jump_ms=hv[13], scan_dt_max_ms=hv[14],
                d_state_count=hv[15], pgmajfault_delta=hv[16], valid_flags=hv[17],
                top_cpu=top_cpu, top_mem=top_mem,
            ))

    if offset != payload_len:
        raise ValueError(f'Unexpected trailing bytes in SLOCBB03 ({payload_len - offset} bytes)')

    return BlackboxBundle(
        trigger_stamp_s=trig_s, reason=reason, role=role, seq_id=seq_id,
        sw_version=sw_version, map_hash=map_hash, active_zones=active_zones,
        config_json=config_json, odoms=odoms, imus=imus, scans=scans, faults=faults,
        sys_snapshots=sys_snapshots,
    )


def find_trigger_frame_index(bundle: BlackboxBundle) -> int:
    """Return index of scan closest to trigger_stamp_s."""
    if not bundle.scans:
        return -1
    return min(
        range(len(bundle.scans)),
        key=lambda i: abs(bundle.scans[i].stamp_s - bundle.trigger_stamp_s),
    )


def format_summary(bundle: BlackboxBundle, window_frames: int = 8) -> str:
    """Format a human-readable diagnostic report for terminal inspection."""
    lines: List[str] = []
    n_sc = len(bundle.scans)
    n_od = len(bundle.odoms)
    n_im = len(bundle.imus)
    n_acc = sum(1 for s in bundle.scans if s.accepted)
    n_rej = n_sc - n_acc
    dur = (bundle.scans[-1].stamp_s - bundle.scans[0].stamp_s) if n_sc >= 2 else 0.0
    acc_pct = (100.0 * n_acc / n_sc) if n_sc > 0 else 0.0

    lines.append('=== scan_slam Blackbox Diagnostic Summary (SLOCBB03) ===')
    lines.append(
        f'Role / Seq     : {bundle.role_name} (seq={bundle.seq_id}, version={bundle.sw_version})'
    )
    if bundle.map_hash:
        lines.append(f'Map Hash       : {bundle.map_hash}')
    if bundle.active_zones:
        lines.append(f'Active Zones   : {bundle.active_zones}')
    lines.append(f'Trigger Reason : {bundle.reason_name}')
    lines.append(f'Trigger Stamp  : {bundle.trigger_stamp_s:.3f} s')
    lines.append(f'Window Span    : {dur:.2f} s ({n_sc} scans, {n_od} odoms, {n_im} imus)')
    lines.append(f'Acceptance     : {n_acc}/{n_sc} ({acc_pct:.1f}%), rejected={n_rej}')

    flag_counts: Counter = Counter()
    state_counts: Counter = Counter()
    for s in bundle.scans:
        state_counts[STATE_NAMES.get(s.state, str(s.state))] += 1
        if not s.accepted:
            for bit, name in GATE_FLAGS:
                if (s.reject_flags & bit) != 0:
                    flag_counts[name] += 1

    st_str = ', '.join(f'{k}={v}' for k, v in state_counts.items())
    lines.append(f'State Counts   : {st_str}')
    if flag_counts:
        fl_str = ', '.join(f'{k}={v}' for k, v in flag_counts.most_common())
        lines.append(f'Reject Causes  : {fl_str}')
    else:
        lines.append('Reject Causes  : none')

    if bundle.faults:
        fc: Counter = Counter(f.code_name for f in bundle.faults)
        fc_str = ', '.join(f'{k}={v}' for k, v in fc.most_common())
        lines.append(f'Fault Events   : {len(bundle.faults)} ({fc_str})')
    else:
        lines.append('Fault Events   : 0')

    if bundle.sys_snapshots:
        peak_cpu = max(sn.system_cpu_pct for sn in bundle.sys_snapshots)
        peak_iow = max(sn.iowait_pct for sn in bundle.sys_snapshots)
        peak_tmp = max(sn.max_temp_c for sn in bundle.sys_snapshots)
        min_freq = min(sn.cpu_freq_ratio for sn in bundle.sys_snapshots)
        min_mem = min(sn.mem_available_mb for sn in bundle.sys_snapshots)
        max_jit = max(sn.wakeup_jitter_ms for sn in bundle.sys_snapshots)
        lines.append(
            f'Sys Snapshots  : {len(bundle.sys_snapshots)} '
            f'(peak_cpu={peak_cpu:.1f}%, iowait={peak_iow:.1f}%, '
            f'temp={peak_tmp:.1f}C, min_freq={min_freq:.2f}, '
            f'min_mem={min_mem:.0f}MB, max_jitter={max_jit:.1f}ms)'
        )
        latest = bundle.sys_snapshots[-1]
        if latest.top_cpu:
            top_str = ', '.join(
                f'{e.comm}({e.pid}/{e.tid}:{e.cpu_pct:.1f}%[{e.state}])'
                for e in latest.top_cpu[:4]
            )
            lines.append(f'Top CPU Procs  : {top_str}')
        if latest.top_mem:
            mem_str = ', '.join(
                f'{e.comm}({e.pid}:{e.rss_mb:.1f}MB)'
                for e in latest.top_mem[:3]
            )
            lines.append(f'Top Mem Procs  : {mem_str}')

    trig_idx = find_trigger_frame_index(bundle)
    if trig_idx >= 0:
        lo = max(0, trig_idx - window_frames // 2)
        hi = min(n_sc, trig_idx + window_frames // 2 + 1)
        lines.append(f'\n--- Frames around trigger (idx {lo}..{hi - 1}, trigger={trig_idx}) ---')
        lines.append(
            f'{"idx":>4} {"dt(s)":>7} {"state":>8} {"acc":>3} {"stk":>3} '
            f'{"score":>6} {"inlr":>6} {"wall":>5} {"shrt":>5} {"mahal":>7}  flags'
        )
        for i in range(lo, hi):
            s = bundle.scans[i]
            mark = '*' if i == trig_idx else ' '
            dt = s.stamp_s - bundle.trigger_stamp_s
            st_name = STATE_NAMES.get(s.state, str(s.state))
            lines.append(
                f'{mark}{i:3d} {dt:+7.2f} {st_name:>8} {int(s.accepted):>3} {s.reject_streak:>3} '
                f'{s.score:6.3f} {s.inlier_ratio:6.3f} {s.wall_visibility:5.2f} '
                f'{s.short_ratio:5.2f} {s.mahal_dist:7.1f}  {decode_gate_flags(s.reject_flags)}'
            )
    return '\n'.join(lines)


def export_csv(bundle: BlackboxBundle, csv_path: str) -> None:
    """Export all scan records and diagnostic fields to a CSV file."""
    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow([
            'idx', 'stamp_s', 'dt_trigger_s', 'x', 'y', 'theta', 'state', 'accepted',
            'reject_streak', 'reject_flags', 'reject_flags_str', 'score', 'inlier_ratio',
            'raw_score', 'raw_inlier', 'wall_visibility', 'frontier_visibility',
            'short_ratio', 'frontier_ratio', 'mahal_dist', 'diag_extra_flags', 'num_points',
        ])
        for i, s in enumerate(bundle.scans):
            writer.writerow([
                i, f'{s.stamp_s:.6f}', f'{s.stamp_s - bundle.trigger_stamp_s:.6f}',
                f'{s.x:.5f}', f'{s.y:.5f}', f'{s.theta:.5f}',
                STATE_NAMES.get(s.state, str(s.state)), int(s.accepted),
                s.reject_streak, s.reject_flags, decode_gate_flags(s.reject_flags),
                f'{s.score:.5f}', f'{s.inlier_ratio:.5f}',
                f'{s.raw_score:.5f}', f'{s.raw_inlier:.5f}',
                f'{s.wall_visibility:.5f}', f'{s.frontier_visibility:.5f}',
                f'{s.short_ratio:.5f}', f'{s.frontier_ratio:.5f}',
                f'{s.mahal_dist:.4f}', s.diag_extra_flags, len(s.points),
            ])


def export_faults_csv(bundle: BlackboxBundle, csv_path: str) -> None:
    """Export all structured fault events in a SLOCBB03 bundle to CSV."""
    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow([
            'idx', 'stamp_s', 'dt_trigger_s', 'source', 'severity',
            'code_id', 'code_name', 'v1', 'v2', 'detail',
        ])
        for i, ev in enumerate(bundle.faults):
            writer.writerow([
                i, f'{ev.stamp_s:.6f}', f'{ev.stamp_s - bundle.trigger_stamp_s:.6f}',
                ev.source_name, ev.severity_name, ev.code, ev.code_name,
                f'{ev.value1:.4f}', f'{ev.value2:.4f}', ev.detail,
            ])


def _nearest_odom(
    odoms: List[OdomRecord], stamps: List[float], t: float
) -> Tuple[float, float, float]:
    if not odoms:
        return 0.0, 0.0, 0.0
    pos = bisect_left(stamps, t)
    if pos <= 0:
        od = odoms[0]
        return od.x, od.y, od.theta
    if pos >= len(odoms):
        od = odoms[-1]
        return od.x, od.y, od.theta
    before = odoms[pos - 1]
    after = odoms[pos]
    od = before if abs(t - before.stamp_s) <= abs(after.stamp_s - t) else after
    return od.x, od.y, od.theta


def _slocraw_pack_str(text: str) -> bytes:
    raw = text.encode('utf-8')[:65535]
    return struct.pack('<I', len(raw)) + raw


def _slocraw_pack_frame(rtype: int, flags: int, payload: bytes) -> bytes:
    hdr = struct.pack('<BBHI', rtype, flags, 0, len(payload))
    body = hdr + payload
    crc = zlib.crc32(body) & 0xFFFFFFFF
    return body + struct.pack('<I', crc)


def export_slocraw(bundle: BlackboxBundle, slocraw_path: str) -> None:
    """Convert a SLOCBB03 incident bundle losslessly into a SLOCRAW1 recording."""
    odom_stamps = [od.stamp_s for od in bundle.odoms]
    with open(slocraw_path, 'wb') as f:
        f.write(struct.pack('<8sHHI', b'SLOCRAW1', 1, 0, 0))
        metas = [
            ('software_version', bundle.sw_version),
            ('role', bundle.role_name),
            ('source_format', 'SLOCBB03'),
            ('trigger', bundle.reason_name),
        ]
        if bundle.map_hash:
            metas.append(('map_hash', bundle.map_hash))
        if bundle.config_json:
            metas.append(('config_json', bundle.config_json))
        for k, v in metas:
            f.write(_slocraw_pack_frame(1, 0, _slocraw_pack_str(k) + _slocraw_pack_str(v)))

        events: List[Tuple[float, int, bytes]] = []
        for od in bundle.odoms:
            pl = struct.pack('<ddddfff', od.stamp_s, od.x, od.y, od.theta, od.vx, od.vy, od.wz)
            events.append((od.stamp_s, 0, _slocraw_pack_frame(2, 0, pl)))
        for im in bundle.imus:
            pl = struct.pack('<dd', im.stamp_s, im.wz)
            events.append((im.stamp_s, 1, _slocraw_pack_frame(3, 0, pl)))
        for sc in bundle.scans:
            if not sc.points:
                continue
            ox, oy, oth = 0.0, 0.0, 0.0
            have_odom = False
            if bundle.odoms:
                pos = bisect_left(odom_stamps, sc.stamp_s)
                if pos == 0:
                    od = bundle.odoms[0]
                elif pos >= len(bundle.odoms):
                    od = bundle.odoms[-1]
                else:
                    prev_od = bundle.odoms[pos - 1]
                    next_od = bundle.odoms[pos]
                    od = prev_od if abs(sc.stamp_s - prev_od.stamp_s) <= abs(
                        next_od.stamp_s - sc.stamp_s) else next_od
                ox, oy, oth = od.x, od.y, od.theta
                have_odom = True
            has_int = len(sc.intensities) == len(sc.points)
            flags = (1 if have_odom else 0) | (2 if has_int else 0)
            pl = bytearray(struct.pack('<ddddI', sc.stamp_s, ox, oy, oth, len(sc.points)))
            for px, py in sc.points:
                pl += struct.pack('<ff', float(px), float(py))
            if has_int:
                for iv in sc.intensities:
                    pl += struct.pack('<f', float(iv))
            events.append((sc.stamp_s, 2, _slocraw_pack_frame(4, flags, bytes(pl))))
        for fe in bundle.faults:
            pl = struct.pack(
                '<dBBHdd', fe.stamp_s, fe.source, fe.severity, fe.code, fe.value1, fe.value2,
            ) + _slocraw_pack_str(fe.detail)
            events.append((fe.stamp_s, 3, _slocraw_pack_frame(7, 0, pl)))
        for sn in bundle.sys_snapshots:
            parts = [
                struct.pack('<d', sn.stamp_s),
                _slocraw_pack_str(sn.trigger_reason[:64]),
                struct.pack(
                    '<15fIIB',
                    sn.system_cpu_pct, sn.iowait_pct, sn.max_temp_c, sn.cpu_freq_ratio,
                    sn.psi_cpu_some10, sn.psi_mem_some10, sn.psi_io_some10,
                    sn.mem_total_mb, sn.mem_available_mb, sn.swap_used_mb,
                    sn.loadavg_1m, sn.disk_free_mb, sn.wakeup_jitter_ms,
                    sn.clock_jump_ms, sn.scan_dt_max_ms,
                    sn.d_state_count, sn.pgmajfault_delta, sn.valid_flags,
                ),
            ]
            for plist in (sn.top_cpu, sn.top_mem):
                parts.append(struct.pack('<H', len(plist)))
                for e in plist:
                    parts.append(struct.pack(
                        '<iiffB', e.pid, e.tid, e.cpu_pct, e.rss_mb,
                        ord(e.state[0]) if e.state else ord('?'),
                    ))
                    parts.append(_slocraw_pack_str(e.comm[:64]))
                    parts.append(_slocraw_pack_str(e.cmdline[:128]))
            events.append((sn.stamp_s, 4, _slocraw_pack_frame(9, 0, b''.join(parts))))

        events.sort(key=lambda item: (item[0], item[1]))
        for _, _, frame in events:
            f.write(frame)


def export_slocds(bundle: BlackboxBundle, slocds_path: str) -> None:
    """Convert a SLOCBB03 bundle into a replayable .slocds file for offline debugging."""
    odom_stamps = [od.stamp_s for od in bundle.odoms]
    with open(slocds_path, 'w', encoding='utf-8') as f:
        f.write(f'# SLOCDS_V2 version={bundle.sw_version}\n')
        f.write(f'# META role={bundle.role_name}\n')
        f.write(f'# META trigger={bundle.reason_name}\n')
        if bundle.map_hash:
            f.write(f'# META map_hash={bundle.map_hash}\n')
        if bundle.config_json:
            f.write(f'# META config_json={bundle.config_json}\n')

        events: List[Tuple[float, int, str]] = []
        for od in bundle.odoms:
            events.append((
                od.stamp_s, 0,
                f'ODOM {od.stamp_s:.6f} {od.x:.6f} {od.y:.6f} {od.theta:.6f} '
                f'{od.vx:.4f} {od.vy:.4f} {od.wz:.4f}\n',
            ))
        for im in bundle.imus:
            events.append((im.stamp_s, 1, f'IMU {im.stamp_s:.6f} {im.wz:.6f}\n'))
        for sc in bundle.scans:
            has_int = len(sc.intensities) == len(sc.points) and len(sc.points) > 0
            beams = []
            rmax = 1.0
            for idx, (px, py) in enumerate(sc.points):
                if not (math.isfinite(px) and math.isfinite(py)):
                    continue
                r = math.hypot(px, py)
                if r < 0.02:
                    continue
                rmax = max(rmax, r + 0.5)
                iv = sc.intensities[idx] if has_int else 0.0
                beams.append((math.atan2(py, px), r, iv if math.isfinite(iv) else 0.0))
            if len(beams) < 2:
                continue
            beams.sort(key=lambda b: b[0])
            amin, amax = beams[0][0], beams[-1][0]
            span = amax - amin
            if span < 1e-4:
                continue
            d_angs = sorted(
                beams[i][0] - beams[i - 1][0]
                for i in range(1, len(beams))
                if (beams[i][0] - beams[i - 1][0]) > 1e-4
            )
            ainc = 0.0043633
            if d_angs:
                ainc = max(0.001, min(0.25, d_angs[len(d_angs) // 4]))
            num_bins = max(2, min(4096, int(round(span / ainc)) + 1))
            ainc = span / float(num_bins - 1)
            grid_r = [0.0] * num_bins
            grid_i = [0.0] * num_bins
            for ang, r, iv in beams:
                bi = max(0, min(num_bins - 1, int(round((ang - amin) / ainc))))
                if grid_r[bi] <= 0.0 or r < grid_r[bi]:
                    grid_r[bi] = r
                    grid_i[bi] = iv
            ox, oy, oth = _nearest_odom(bundle.odoms, odom_stamps, sc.stamp_s)
            r_str = ' '.join(f'{rv:.4f}' for rv in grid_r)
            line = (
                f'SCAN {sc.stamp_s:.6f} {ox:.6f} {oy:.6f} {oth:.6f} '
                f'{amin:.7f} {ainc:.7f} {rmax:.3f} {num_bins} {r_str}\n'
            )
            if has_int:
                i_str = ' '.join(f'{iv:.3f}' for iv in grid_i)
                line += f'INTENSITY {sc.stamp_s:.6f} {num_bins} {i_str}\n'
            events.append((sc.stamp_s, 2, line))
        for ev in bundle.faults:
            det = f' {ev.detail}' if ev.detail else ''
            events.append((
                ev.stamp_s, 3,
                f'FAULT {ev.stamp_s:.6f} {ev.source_name} {ev.severity_name} '
                f'{ev.code} {ev.code_name} {ev.value1:.4f} {ev.value2:.4f}{det}\n',
            ))
        events.sort(key=lambda item: (item[0], item[1]))
        for _, _, line in events:
            f.write(line)


def _load_map_yaml_simple(yaml_path: str) -> Tuple[str, float, float, float]:
    """Minimal ROS map.yaml parser without requiring PyYAML."""
    image_rel = ''
    res = 0.05
    ox, oy = 0.0, 0.0
    with open(yaml_path, 'r', encoding='utf-8') as f:
        for raw_line in f:
            line = raw_line.split('#', 1)[0].strip()
            if not line:
                continue
            if line.startswith('image:'):
                image_rel = line.split(':', 1)[1].strip().strip('"').strip("'")
            elif line.startswith('resolution:'):
                res = float(line.split(':', 1)[1].strip())
            elif line.startswith('origin:'):
                inside = line.split('[', 1)[1].split(']', 1)[0]
                parts = [float(p.strip()) for p in inside.split(',')]
                ox, oy = parts[0], parts[1]
    img_path = image_rel if os.path.isabs(image_rel) else os.path.join(
        os.path.dirname(os.path.abspath(yaml_path)), image_rel
    )
    return img_path, res, ox, oy


def render_diagnostic_plot(
    bundle: BlackboxBundle,
    out_png: str,
    map_yaml: Optional[str] = None,
    frame_idx: Optional[int] = None,
) -> None:
    """Render a 2x2 diagnostic figure (timelines + trigger scan overlay)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np

    if not bundle.scans:
        raise ValueError('Cannot plot empty blackbox bundle (0 scans)')

    t = np.array([s.stamp_s - bundle.trigger_stamp_s for s in bundle.scans])
    scores = np.array([s.score for s in bundle.scans])
    inliers = np.array([s.inlier_ratio for s in bundle.scans])
    raw_inliers = np.array([s.raw_inlier for s in bundle.scans])
    wall_vis = np.array([s.wall_visibility for s in bundle.scans])
    short_r = np.array([s.short_ratio for s in bundle.scans])
    mahal = np.array([min(s.mahal_dist, 100.0) for s in bundle.scans])
    states = np.array([s.state for s in bundle.scans])

    idx = frame_idx if frame_idx is not None else find_trigger_frame_index(bundle)
    idx = max(0, min(len(bundle.scans) - 1, idx))
    focus = bundle.scans[idx]

    fig, axes = plt.subplots(2, 2, figsize=(15, 10), dpi=160)
    fig.patch.set_facecolor('#ffffff')
    fig.suptitle(
        f'scan_slam Blackbox ({bundle.role_name}) | Trigger: {bundle.reason_name} '
        f'@ t={bundle.trigger_stamp_s:.2f}s ({len(bundle.scans)} scans, '
        f'{len(bundle.faults)} faults)',
        fontsize=13.5, fontweight='bold', y=0.98, color='#0f172a',
    )

    ax = axes[0, 0]
    ax.plot(t, scores, color='#0284c7', lw=1.6, label='track_score')
    ax.plot(t, inliers, color='#16a34a', lw=1.5, label='static_inlier')
    ax.plot(t, raw_inliers, color='#94a3b8', lw=1.1, ls='--', label='raw_inlier')
    ax.axvline(0.0, color='#dc2626', ls='--', lw=1.2, label='trigger (t=0)')
    ax.set_title('A. Match Score & Inlier Ratio Timeline', fontsize=11, fontweight='bold')
    ax.set_xlabel('Time Relative to Trigger (s)')
    ax.set_ylabel('Ratio / Score')
    ax.set_ylim(-0.02, 1.05)
    ax.legend(loc='lower left', fontsize=8.5, framealpha=0.9)
    ax.grid(True, alpha=0.5)

    ax = axes[0, 1]
    ax.plot(t, wall_vis, color='#0f766e', lw=1.6, label='wall_visibility')
    ax.plot(t, short_r, color='#ea580c', lw=1.4, label='short_ratio (dynamic)')
    ax.axvline(0.0, color='#dc2626', ls='--', lw=1.2)
    ax.set_title('B. Beam Physics & Mahalanobis Distance', fontsize=11, fontweight='bold')
    ax.set_xlabel('Time Relative to Trigger (s)')
    ax.set_ylabel('Visibility / Occlusion Ratio')
    ax.set_ylim(-0.02, 1.05)
    ax2 = ax.twinx()
    ax2.plot(t, mahal, color='#7c3aed', lw=1.2, alpha=0.8, label='mahal_dist (capped 100)')
    ax2.set_ylabel('Mahalanobis Distance', color='#7c3aed')
    lines1, labels1 = ax.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax.legend(lines1 + lines2, labels1 + labels2, loc='upper left', fontsize=8.2, framealpha=0.9)
    ax.grid(True, alpha=0.5)

    ax = axes[1, 0]
    ax.step(t, states, where='post', color='#1e293b', lw=1.8, label='LocState')
    flag_colors = {
        'kInvalid': '#64748b',
        'kInlier': '#f59e0b',
        'kScore': '#eab308',
        'kWallPhys': '#dc2626',
        'kCov': '#ec4899',
        'kMahal': '#7c3aed',
    }
    for bit_idx, (bit, name) in enumerate(GATE_FLAGS):
        hit_t = [t[i] for i, s in enumerate(bundle.scans) if (s.reject_flags & bit) != 0]
        if hit_t:
            ax.scatter(
                hit_t, [4.35 + 0.18 * bit_idx] * len(hit_t),
                s=18, color=flag_colors[name], label=name, zorder=5,
            )
    ax.axvline(0.0, color='#dc2626', ls='--', lw=1.2)
    ax.set_yticks([0, 1, 2, 3, 4])
    ax.set_yticklabels(['UNINIT', 'TRACKING', 'DEGRADED', 'LOST', 'GLOBAL'], fontsize=8.5)
    ax.set_ylim(-0.3, 5.5)
    ax.set_title('C. State Machine & GateFlag Rejection Timeline', fontsize=11, fontweight='bold')
    ax.set_xlabel('Time Relative to Trigger (s)')
    ax.legend(loc='lower right', fontsize=8.0, ncol=2, framealpha=0.9)
    ax.grid(True, alpha=0.5)

    ax = axes[1, 1]
    if map_yaml is not None:
        from PIL import Image
        img_path, res, ox, oy = _load_map_yaml_simple(map_yaml)
        img = np.array(Image.open(img_path))
        h_img, w_img = img.shape[:2]
        extent = [ox, ox + w_img * res, oy, oy + h_img * res]
        ax.imshow(img, cmap='gray', origin='upper', extent=extent, alpha=0.88)

    xs = [s.x for s in bundle.scans]
    ys = [s.y for s in bundle.scans]
    ax.plot(xs, ys, color='#0284c7', lw=1.5, alpha=0.85, label='Estimated Trajectory')
    if focus.points:
        c = math.cos(focus.theta)
        s_th = math.sin(focus.theta)
        wx = [focus.x + c * px - s_th * py for px, py in focus.points]
        wy = [focus.y + s_th * px + c * py for px, py in focus.points]
        ax.scatter(wx, wy, s=8, c='#dc2626', alpha=0.85, label=f'Scan idx={idx} ({len(wx)} pts)')
    ax.scatter([focus.x], [focus.y], s=60, c='#16a34a', zorder=6, label='Pose at Focus Frame')
    ax.arrow(
        focus.x, focus.y, 0.8 * math.cos(focus.theta), 0.8 * math.sin(focus.theta),
        head_width=0.25, head_length=0.25, fc='#16a34a', ec='#16a34a', zorder=6,
    )
    ax.set_title(
        f'D. Focus Frame #{idx} (dt={focus.stamp_s - bundle.trigger_stamp_s:+.2f}s, '
        f'{decode_gate_flags(focus.reject_flags)})',
        fontsize=11, fontweight='bold',
    )
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_aspect('equal')
    ax.legend(loc='lower right', fontsize=8.2, framealpha=0.92)
    ax.grid(True, alpha=0.4)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def main(argv: Optional[List[str]] = None) -> int:
    """CLI entry point for inspecting, verifying, and exporting SLOCBB03 bundles."""
    parser = argparse.ArgumentParser(
        description='Inspect, CRC32-verify, visualize, and export SLOCBB03 blackbox bundles.'
    )
    parser.add_argument('bundle', help='Path to .slocbb binary blackbox file')
    parser.add_argument('--map', dest='map_yaml', default=None, help='Optional ROS map.yaml path')
    parser.add_argument('--csv', dest='csv_out', default=None, help='Export per-frame CSV path')
    parser.add_argument(
        '--export-faults', dest='faults_csv_out', default=None,
        help='Export structured fault events CSV path',
    )
    parser.add_argument(
        '--export-slocds', dest='slocds_out', default=None,
        help='Export replayable .slocds dataset file for offline debugging/verification',
    )
    parser.add_argument(
        '--export-slocraw', dest='slocraw_out', default=None,
        help='Export lossless SLOCRAW1 recording file directly from SLOCBB03 bundle',
    )
    parser.add_argument('--plot', dest='plot_out', default=None, help='Render 2x2 diagnostic PNG')
    parser.add_argument(
        '--verify-only', action='store_true',
        help='Verify CRC32 integrity and structure only',
    )
    parser.add_argument(
        '--frame-idx', type=int, default=None,
        help='Focus scan frame index for Panel D (default: frame closest to trigger)',
    )
    parser.add_argument(
        '--window', type=int, default=10,
        help='Number of frames around trigger to print in terminal table',
    )
    args = parser.parse_args(argv)

    bundle = load_slocbb(args.bundle)
    if args.verify_only:
        print(
            f'OK: {args.bundle} (SLOCBB03 CRC32 valid, role={bundle.role_name}, '
            f'scans={len(bundle.scans)}, odoms={len(bundle.odoms)}, '
            f'imus={len(bundle.imus)}, faults={len(bundle.faults)})'
        )
        return 0

    print(format_summary(bundle, window_frames=args.window))
    if args.csv_out:
        export_csv(bundle, args.csv_out)
        print(f'\nExported CSV -> {args.csv_out}')
    if args.faults_csv_out:
        export_faults_csv(bundle, args.faults_csv_out)
        print(f'Exported Faults CSV -> {args.faults_csv_out}')
    if args.slocds_out:
        export_slocds(bundle, args.slocds_out)
        print(f'Exported Replayable .slocds -> {args.slocds_out}')
    if args.slocraw_out:
        export_slocraw(bundle, args.slocraw_out)
        print(f'Exported Lossless SLOCRAW1 -> {args.slocraw_out}')
    if args.plot_out:
        render_diagnostic_plot(
            bundle, args.plot_out, map_yaml=args.map_yaml, frame_idx=args.frame_idx
        )
        print(f'Rendered plot -> {args.plot_out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
