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

"""高速通用 ROS 1 (.bag) / ROS 2 (.db3 / .mcap) 转 scan_slam .slocds 离线数据流工具（零第三方数值库依赖）."""

import argparse
from array import array
import bisect
from collections import deque
import math
from pathlib import Path
import struct
import sys


def _mat4_eye():
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _mat4_mul(a, b):
    out = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        ai = a[i]
        oi = out[i]
        for k in range(4):
            aik = ai[k]
            if aik == 0.0:
                continue
            bk = b[k]
            oi[0] += aik * bk[0]
            oi[1] += aik * bk[1]
            oi[2] += aik * bk[2]
            oi[3] += aik * bk[3]
    return out


def _mat4_inv(m):
    inv = _mat4_eye()
    for i in range(3):
        for j in range(3):
            inv[i][j] = m[j][i]
    tx, ty, tz = m[0][3], m[1][3], m[2][3]
    for i in range(3):
        inv[i][3] = -(inv[i][0] * tx + inv[i][1] * ty + inv[i][2] * tz)
    return inv


def _quat_to_rot(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    x, y, z, w = x / n, y / n, z / n, w / n
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]


def _rot_to_yaw(rot):
    return math.atan2(rot[1][0], rot[0][0])


def _make_tf(tx, ty, tz, qx, qy, qz, qw):
    rot = _quat_to_rot(qx, qy, qz, qw)
    return [
        [rot[0][0], rot[0][1], rot[0][2], float(tx)],
        [rot[1][0], rot[1][1], rot[1][2], float(ty)],
        [rot[2][0], rot[2][1], rot[2][2], float(tz)],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _lookup_tf(edges, src, dst):
    if not src or not dst or src == dst:
        return _mat4_eye()
    queue = deque([(src, _mat4_eye())])
    visited = {src}
    while queue:
        cur, tf_cur = queue.popleft()
        if cur == dst:
            return tf_cur
        for (a, b), t_ab in edges.items():
            if a == cur and b not in visited:
                visited.add(b)
                queue.append((b, _mat4_mul(tf_cur, t_ab)))
            elif b == cur and a not in visited:
                visited.add(a)
                queue.append((a, _mat4_mul(tf_cur, _mat4_inv(t_ab))))
    return None


def _pick_topic(available_topics, preferred, candidates):
    if preferred:
        return preferred
    for cand in candidates:
        if cand in available_topics:
            return cand
    return None


def _fast_unpack_ros1_scan_header_and_ranges(raw):
    """快速解包 ROS 1 sensor_msgs/LaserScan（跳过逐元素反射，array('f') 零拷贝读取 ranges）."""
    _seq, sec, nsec, fid_len = struct.unpack_from('<IIII', raw, 0)
    off = 16 + fid_len
    amin, _amax, ainc, _ti, _st, _rmin, rmax = struct.unpack_from('<7f', raw, off)
    off += 28
    n_ranges = struct.unpack_from('<I', raw, off)[0]
    off += 4
    arr = array('f')
    arr.frombytes(memoryview(raw)[off:off + 4 * n_ranges])
    if sys.byteorder != 'little':
        arr.byteswap()
    stamp = float(sec) + float(nsec) * 1e-9
    return stamp, float(amin), float(ainc), float(rmax), arr


def _fast_unpack_ros1_scan_with_intensities(raw):
    """快速解包 ROS 1 sensor_msgs/LaserScan 的 ranges 与可选 intensities."""
    _seq, sec, nsec, fid_len = struct.unpack_from('<IIII', raw, 0)
    off = 16 + fid_len
    amin, _amax, ainc, _ti, _st, _rmin, rmax = struct.unpack_from('<7f', raw, off)
    off += 28
    n_ranges = struct.unpack_from('<I', raw, off)[0]
    off += 4
    arr = array('f')
    arr.frombytes(memoryview(raw)[off:off + 4 * n_ranges])
    off += 4 * n_ranges
    intens = array('f')
    if off + 4 <= len(raw):
        n_intens = struct.unpack_from('<I', raw, off)[0]
        off += 4
        if n_intens > 0 and off + 4 * n_intens <= len(raw):
            intens.frombytes(memoryview(raw)[off:off + 4 * n_intens])
    if sys.byteorder != 'little':
        arr.byteswap()
        intens.byteswap()
    stamp = float(sec) + float(nsec) * 1e-9
    return stamp, float(amin), float(ainc), float(rmax), arr, intens


def _format_ranges_fast(ranges):
    return ' '.join(
        f'{v:.4f}' if (math.isfinite(v) and v > 0.0) else '0.0'
        for v in ranges
    )


def _format_intensities_fast(intensities):
    return ' '.join(
        f'{v:.3f}' if math.isfinite(v) else '0.0'
        for v in intensities
    )


def convert_bag(
    bag_path,
    out_slocds,
    out_gt=None,
    scan_topic='',
    odom_topic='',
    imu_topic='',
    gt_topic='',
    base_frame='base_link',
    with_intensity=False,
):
    """Convert ROS 1 (.bag) or ROS 2 (.db3 / .mcap) recording into .slocds and optional TUM GT."""
    try:
        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_types_from_msg, get_typestore
    except ImportError as exc:
        raise RuntimeError(
            'rosbags package is required (pip install rosbags)') from exc

    bag = Path(bag_path)
    if not bag.exists():
        raise FileNotFoundError(f'Bag path does not exist: {bag}')

    with AnyReader([bag]) as reader:
        is_ros1 = not reader.is2
        if is_ros1:
            typestore = get_typestore(Stores.ROS1_NOETIC)
            add_types = {}
            for conn in reader.connections:
                if conn.msgtype == 'tf2_msgs/msg/TFMessage':
                    msgdef = getattr(conn.msgdef, 'data', conn.msgdef)
                    add_types.update(get_types_from_msg(msgdef, conn.msgtype))
            if add_types:
                typestore.register(add_types)

        def deserialize(raw, msgtype):
            return reader.deserialize(raw, msgtype)

        topics_avail = {c.topic for c in reader.connections}
        scan_tp = _pick_topic(topics_avail, scan_topic, ['/scan', 'scan'])
        if not scan_tp:
            raise RuntimeError(f'No LaserScan topic found in {bag}')
        odom_tp = _pick_topic(topics_avail, odom_topic, ['/odom', 'odom'])
        imu_tp = _pick_topic(
            topics_avail, imu_topic, ['/imu', 'imu', '/t265/gyro/sample', '/imu/data'])
        gt_tp = _pick_topic(topics_avail, gt_topic, ['/gt', '/ground_truth']) if (
            out_gt or gt_topic) else None

        tf_edges = {}
        tf_static_conns = [c for c in reader.connections if c.topic == '/tf_static']
        for conn, _ts, raw in reader.messages(connections=tf_static_conns):
            msg = deserialize(raw, conn.msgtype)
            for t in msg.transforms:
                tr = t.transform.translation
                ro = t.transform.rotation
                tf_edges[(t.header.frame_id, t.child_frame_id)] = _make_tf(
                    tr.x, tr.y, tr.z, ro.x, ro.y, ro.z, ro.w)
            break

        laser_frame = ''
        for conn, _ts, raw in reader.messages(
            connections=[c for c in reader.connections if c.topic == scan_tp]
        ):
            msg = deserialize(raw, conn.msgtype)
            laser_frame = msg.header.frame_id
            break

        imu_frame = ''
        if imu_tp:
            for conn, _ts, raw in reader.messages(
                connections=[c for c in reader.connections if c.topic == imu_tp]
            ):
                msg = deserialize(raw, conn.msgtype)
                imu_frame = msg.header.frame_id
                break

        t_base_laser = _lookup_tf(tf_edges, base_frame, laser_frame)
        if t_base_laser is None:
            t_base_laser = _mat4_eye()
        t_base_imu = _lookup_tf(tf_edges, base_frame, imu_frame)
        if t_base_imu is None:
            t_base_imu = _mat4_eye()

        target_topics = {scan_tp}
        if odom_tp:
            target_topics.add(odom_tp)
        if imu_tp:
            target_topics.add(imu_tp)
        if gt_tp:
            target_topics.add(gt_tp)
        sel_conns = [c for c in reader.connections if c.topic in target_topics]

        odom_stamps = []
        odom_poses = []
        scans = []
        imus = []
        gts = []

        for conn, _ts, raw in reader.messages(connections=sel_conns):
            if conn.topic == scan_tp:
                intens = ()
                if is_ros1:
                    if with_intensity:
                        st, amin, ainc, rmax, ranges, intens = (
                            _fast_unpack_ros1_scan_with_intensities(raw)
                        )
                    else:
                        st, amin, ainc, rmax, ranges = (
                            _fast_unpack_ros1_scan_header_and_ranges(raw)
                        )
                else:
                    msg = deserialize(raw, conn.msgtype)
                    st = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
                    amin = float(msg.angle_min)
                    ainc = float(msg.angle_increment)
                    rmax = float(msg.range_max)
                    ranges = msg.ranges
                    if with_intensity and hasattr(msg, 'intensities'):
                        intens = msg.intensities
                i_str = (
                    _format_intensities_fast(intens)
                    if (with_intensity and len(intens) == len(ranges) and len(intens) > 0)
                    else ''
                )
                scans.append(
                    (st, amin, ainc, rmax, _format_ranges_fast(ranges), len(ranges), i_str)
                )
            elif conn.topic == odom_tp:
                msg = deserialize(raw, conn.msgtype)
                st = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
                pos = msg.pose.pose.position
                q = msg.pose.pose.orientation
                yaw = _rot_to_yaw(_quat_to_rot(q.x, q.y, q.z, q.w))
                odom_stamps.append(st)
                odom_poses.append((float(pos.x), float(pos.y), yaw))
            elif conn.topic == imu_tp:
                msg = deserialize(raw, conn.msgtype)
                st = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
                av = msg.angular_velocity
                wz = (
                    t_base_imu[2][0] * float(av.x) +
                    t_base_imu[2][1] * float(av.y) +
                    t_base_imu[2][2] * float(av.z)
                )
                imus.append((st, wz))
            elif conn.topic == gt_tp:
                msg = deserialize(raw, conn.msgtype)
                if hasattr(msg, 'transforms'):
                    for t in msg.transforms:
                        if t.child_frame_id == base_frame or len(msg.transforms) == 1:
                            st = (float(t.header.stamp.sec) +
                                  float(t.header.stamp.nanosec) * 1e-9)
                            tr = t.transform.translation
                            ro = t.transform.rotation
                            t_gt_base = _make_tf(tr.x, tr.y, tr.z, ro.x, ro.y, ro.z, ro.w)
                            t_gt_laser = _mat4_mul(t_gt_base, t_base_laser)
                            gts.append((
                                st, t_gt_laser[0][3], t_gt_laser[1][3],
                                _rot_to_yaw(t_gt_laser)))
                elif hasattr(msg, 'pose'):
                    st = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
                    p_obj = msg.pose.pose if hasattr(msg.pose, 'pose') else msg.pose
                    pos = p_obj.position
                    q = p_obj.orientation
                    t_gt_base = _make_tf(pos.x, pos.y, pos.z, q.x, q.y, q.z, q.w)
                    t_gt_laser = _mat4_mul(t_gt_base, t_base_laser)
                    gts.append((
                        st, t_gt_laser[0][3], t_gt_laser[1][3],
                        _rot_to_yaw(t_gt_laser)))

    laser_yaw_offset = _rot_to_yaw(t_base_laser)
    laser_tx = t_base_laser[0][3]
    laser_ty = t_base_laser[1][3]

    def interp_odom_laser(st):
        if not odom_stamps:
            return 0.0, 0.0, 0.0
        idx = bisect.bisect_left(odom_stamps, st)
        if idx <= 0:
            bx, by, byaw = odom_poses[0]
        elif idx >= len(odom_poses):
            bx, by, byaw = odom_poses[-1]
        else:
            t0, t1 = odom_stamps[idx - 1], odom_stamps[idx]
            alpha = (st - t0) / max(1e-9, t1 - t0)
            x0, y0, th0 = odom_poses[idx - 1]
            x1, y1, th1 = odom_poses[idx]
            dth = math.atan2(math.sin(th1 - th0), math.cos(th1 - th0))
            bx = x0 + alpha * (x1 - x0)
            by = y0 + alpha * (y1 - y0)
            byaw = math.atan2(math.sin(th0 + alpha * dth), math.cos(th0 + alpha * dth))
        cb, sb = math.cos(byaw), math.sin(byaw)
        lx = bx + cb * laser_tx - sb * laser_ty
        ly = by + sb * laser_tx + cb * laser_ty
        lyaw = math.atan2(
            math.sin(byaw + laser_yaw_offset), math.cos(byaw + laser_yaw_offset))
        return lx, ly, lyaw

    events = [(sc[0], 0, sc) for sc in scans] + [(im[0], 1, im) for im in imus]
    events.sort(key=lambda e: (e[0], e[1]))

    out_path = Path(out_slocds)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open('w', encoding='utf-8') as f:
        for st, kind, payload in events:
            if kind == 1:
                f.write(f'IMU {st:.6f} {payload[1]:.6f}\n')
            else:
                _, amin, ainc, rmax, r_str, n_ranges, i_str = payload
                ox, oy, oth = interp_odom_laser(st)
                f.write(
                    f'SCAN {st:.6f} {ox:.6f} {oy:.6f} {oth:.6f} '
                    f'{amin:.7f} {ainc:.7f} {rmax:.3f} {n_ranges} {r_str}\n'
                )
                if i_str:
                    f.write(f'INTENSITY {st:.6f} {n_ranges} {i_str}\n')

    if out_gt and gts:
        gts.sort(key=lambda g: g[0])
        gt_path = Path(out_gt)
        gt_path.parent.mkdir(parents=True, exist_ok=True)
        with gt_path.open('w', encoding='utf-8') as f:
            for st, x, y, yaw in gts:
                half = 0.5 * yaw
                f.write(
                    f'{st:.6f} {x:.6f} {y:.6f} 0.0 0.0 0.0 '
                    f'{math.sin(half):.6f} {math.cos(half):.6f}\n'
                )

    return {
        'scans': len(scans),
        'imus': len(imus),
        'odoms': len(odom_poses),
        'gt': len(gts),
        'intensity_scans': sum(1 for sc in scans if sc[6]),
    }


def main():
    """CLI entry point for converting ROS 1 / ROS 2 bags to .slocds."""
    parser = argparse.ArgumentParser(
        description='Convert ROS 1 (.bag) or ROS 2 (.db3 / .mcap) to scan_slam .slocds'
    )
    parser.add_argument('bag', help='Input ROS 1 .bag file or ROS 2 bag directory')
    parser.add_argument('out_slocds', help='Output .slocds text stream file')
    parser.add_argument('--out-gt', default='', help='Optional output TUM ground truth file')
    parser.add_argument('--scan-topic', default='', help='Override LaserScan topic')
    parser.add_argument('--odom-topic', default='', help='Override Odometry topic')
    parser.add_argument('--imu-topic', default='', help='Override Imu topic')
    parser.add_argument('--gt-topic', default='', help='Override Ground Truth topic')
    parser.add_argument('--base-frame', default='base_link', help='Robot base frame id')
    parser.add_argument(
        '--with-intensity', action='store_true',
        help='Emit optional INTENSITY lines aligned with SCAN lines')
    args = parser.parse_args()

    stats = convert_bag(
        args.bag,
        args.out_slocds,
        out_gt=args.out_gt or None,
        scan_topic=args.scan_topic,
        odom_topic=args.odom_topic,
        imu_topic=args.imu_topic,
        gt_topic=args.gt_topic,
        base_frame=args.base_frame,
        with_intensity=args.with_intensity,
    )
    print(
        f"Converted {args.bag}: scans={stats['scans']} imus={stats['imus']} "
        f"odoms={stats['odoms']} gt={stats['gt']}"
    )


if __name__ == '__main__':
    sys.exit(main())
