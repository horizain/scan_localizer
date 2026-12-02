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

"""2D 雷达反射强度离线盲测评测工具（零第三方数值库依赖）.

用于在不修改 SLAM 主干匹配器前，对量产 2D 雷达执行三项离线判定：
1. 台架与驱动强度质量检查（逐束对齐、空数组/常量/饱和/跳档统计）；
2. 沿墙位移盲测（对比 raw / local_zscore / gradient 与纯几何、打乱强度对照）；
3. 困难负样本地点检索（对比仅几何 / 仅强度 / 几何+强度），输出雷达能力分级结论：
   GEOM_ONLY / FRONTEND_ONLY / FRONTEND_AND_LOOP。
"""

import argparse
import json
import math
from pathlib import Path
import random
import sys


def load_slocds_with_intensity(path):
    """读取包含可选 INTENSITY 伴随行的 .slocds 离线数据流."""
    frames = []
    with Path(path).open('r', encoding='utf-8') as f:
        for raw_line in f:
            line = raw_line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            tag = parts[0]
            if tag == 'SCAN' and len(parts) >= 9:
                stamp = float(parts[1])
                ox, oy, oth = float(parts[2]), float(parts[3]), float(parts[4])
                amin, ainc, rmax = float(parts[5]), float(parts[6]), float(parts[7])
                n = int(parts[8])
                if len(parts) < 9 + n:
                    continue
                ranges = [float(v) for v in parts[9:9 + n]]
                frames.append({
                    'stamp': stamp,
                    'odom': (ox, oy, oth),
                    'angle_min': amin,
                    'angle_inc': ainc,
                    'range_max': rmax,
                    'ranges': ranges,
                    'intensities': [],
                })
            elif tag == 'INTENSITY' and len(parts) >= 3 and frames:
                stamp = float(parts[1])
                n = int(parts[2])
                if len(parts) >= 3 + n and abs(frames[-1]['stamp'] - stamp) <= 1e-4:
                    frames[-1]['intensities'] = [float(v) for v in parts[3:3 + n]]
    return frames


def evaluate_bench_quality(frames, sat_value=None, jump_ratio_thresh=0.35):
    """实验 1：统计逐束对齐、空数组、常量帧、饱和比例与跳档比例."""
    total_frames = len(frames)
    if total_frames == 0:
        return {
            'frames': 0,
            'aligned_ratio': 0.0,
            'empty_ratio': 1.0,
            'constant_ratio': 0.0,
            'saturation_ratio': 0.0,
            'jump_ratio': 0.0,
            'p5': 0.0,
            'p50': 0.0,
            'p95': 0.0,
            'bench_verdict': 'unusable',
        }

    aligned = 0
    empty = 0
    constant = 0
    all_vals = []
    jumps = 0
    adj_pairs = 0

    for fr in frames:
        r = fr['ranges']
        inten = fr.get('intensities', [])
        if not inten:
            empty += 1
            continue
        if len(inten) == len(r):
            aligned += 1
        valid_i = [
            v for rv, v in zip(r, inten)
            if math.isfinite(rv) and rv > 0.05 and math.isfinite(v)
        ]
        if len(valid_i) < 4:
            empty += 1
            continue
        vmin = min(valid_i)
        vmax = max(valid_i)
        if vmax - vmin < 1e-6:
            constant += 1
        all_vals.extend(valid_i)
        span = max(1e-6, vmax - vmin)
        for a, b in zip(valid_i[:-1], valid_i[1:]):
            adj_pairs += 1
            if abs(b - a) > jump_ratio_thresh * span:
                jumps += 1

    if not all_vals:
        return {
            'frames': total_frames,
            'aligned_ratio': aligned / total_frames,
            'empty_ratio': empty / total_frames,
            'constant_ratio': constant / total_frames,
            'saturation_ratio': 0.0,
            'jump_ratio': 0.0,
            'p5': 0.0,
            'p50': 0.0,
            'p95': 0.0,
            'bench_verdict': 'unusable',
        }

    all_vals.sort()
    n_v = len(all_vals)
    p5 = all_vals[int(0.05 * (n_v - 1))]
    p50 = all_vals[int(0.50 * (n_v - 1))]
    p95 = all_vals[int(0.95 * (n_v - 1))]
    sat_ref = float(sat_value) if sat_value is not None else all_vals[-1]
    sat_cnt = sum(1 for v in all_vals if sat_ref > 0.0 and v >= 0.995 * sat_ref)
    sat_ratio = sat_cnt / n_v
    aligned_ratio = aligned / total_frames
    empty_ratio = empty / total_frames
    const_ratio = constant / total_frames
    jump_ratio = (jumps / adj_pairs) if adj_pairs > 0 else 0.0

    if aligned_ratio < 0.95 or empty_ratio > 0.20 or const_ratio > 0.50 or (p95 - p5) < 1e-3:
        verdict = 'unusable'
    elif sat_ratio > 0.35:
        verdict = 'saturated_only'
    else:
        verdict = 'usable_raw'

    return {
        'frames': total_frames,
        'aligned_ratio': round(aligned_ratio, 4),
        'empty_ratio': round(empty_ratio, 4),
        'constant_ratio': round(const_ratio, 4),
        'saturation_ratio': round(sat_ratio, 4),
        'jump_ratio': round(jump_ratio, 4),
        'p5': round(p5, 4),
        'p50': round(p50, 4),
        'p95': round(p95, 4),
        'bench_verdict': verdict,
    }


def _transform_signal(profile, mode):
    """对一维沿墙强度序列做归一化（raw / local_zscore / gradient）."""
    n = len(profile)
    if n < 3:
        return [0.0] * n
    if mode == 'raw':
        return list(profile)
    if mode == 'gradient':
        out = [0.0] * n
        for i in range(1, n - 1):
            out[i] = 0.5 * (profile[i + 1] - profile[i - 1])
        out[0] = profile[1] - profile[0]
        out[-1] = profile[-1] - profile[-2]
        return out
    # local_zscore: 去均值归一化，对雷达增益漂移和直流偏置不敏感
    mean = sum(profile) / n
    var = sum((v - mean) ** 2 for v in profile) / n
    std = math.sqrt(var)
    if std < 1e-6:
        return [0.0] * n
    return [(v - mean) / std for v in profile]


def _ncc_score(a, b):
    """计算等长向量的零均值归一化互相关（NCC）."""
    n = len(a)
    if n < 4:
        return 0.0
    ma = sum(a) / n
    mb = sum(b) / n
    num = 0.0
    da = 0.0
    db = 0.0
    for x, y in zip(a, b):
        xa = x - ma
        yb = y - mb
        num += xa * yb
        da += xa * xa
        db += yb * yb
    denom = math.sqrt(da * db)
    if denom < 1e-9:
        return 0.0
    return num / denom


def _energy_std(seq):
    if len(seq) < 2:
        return 0.0
    m = sum(seq) / len(seq)
    return math.sqrt(sum((v - m) ** 2 for v in seq) / len(seq))


def _match_1d_shift(
    ref_map,
    query_sig,
    prior_idx,
    search_radius_bins,
    mode,
    min_energy=0.05,
    min_score=0.45,
    peak_exclusion_bins=3,
    min_peak_margin=0.08,
):
    """在参考沿墙纹理上围绕 prior_idx 做有界 1D 位移搜索，含多峰弃权门控."""
    q_len = len(query_sig)
    if q_len < 6 or len(ref_map) < q_len:
        return False, 0.0, 'too_short'
    if _energy_std(query_sig) < min_energy:
        return False, 0.0, 'uniform_wall'

    q_feat = _transform_signal(query_sig, mode)
    r_feat = _transform_signal(ref_map, mode)

    scores = []
    for delta in range(-search_radius_bins, search_radius_bins + 1):
        start = prior_idx + delta
        if start < 0 or start + q_len > len(r_feat):
            continue
        seg = r_feat[start:start + q_len]
        if mode == 'raw':
            # raw 模式使用负均方误差映射到 [0, 1] 以反映绝对强度漂移影响
            mse = sum((a - b) ** 2 for a, b in zip(q_feat, seg)) / q_len
            sc = math.exp(-mse / max(1e-6, _energy_std(ref_map) ** 2))
        else:
            sc = _ncc_score(q_feat, seg)
        scores.append((delta, sc))

    if not scores:
        return False, 0.0, 'out_of_bounds'

    best_idx = max(range(len(scores)), key=lambda i: scores[i][1])
    best_delta, best_sc = scores[best_idx]
    if best_sc < min_score:
        return False, 0.0, 'low_score'

    second_sc = -1e9
    for delta, sc in scores:
        if abs(delta - best_delta) > peak_exclusion_bins:
            if sc > second_sc:
                second_sc = sc
    if second_sc > -1e8 and (best_sc - second_sc) < min_peak_margin:
        return False, 0.0, 'multipeak_ambiguous'

    # 三点抛物线亚像素精修
    refined = float(best_delta)
    if 0 < best_idx < len(scores) - 1:
        y_l = scores[best_idx - 1][1]
        y_c = scores[best_idx][1]
        y_r = scores[best_idx + 1][1]
        denom = (y_l - 2.0 * y_c + y_r)
        if abs(denom) > 1e-9:
            off = 0.5 * (y_l - y_r) / denom
            refined += max(-0.5, min(0.5, off))
    return True, refined, 'accepted'


def _percentile(vals, p):
    if not vals:
        return 0.0
    s = sorted(vals)
    idx = int(round((len(s) - 1) * p))
    return s[max(0, min(len(s) - 1, idx))]


def evaluate_corridor_tracking(
    ref_map,
    queries,
    bin_size_m=0.05,
    search_radius_m=0.45,
    large_err_thresh_m=0.15,
    seed=42,
):
    """实验 2：沿墙位移盲测（含纯几何与打乱强度顺序对照）."""
    radius_bins = max(2, int(round(search_radius_m / bin_size_m)))
    results = {}

    # 纯几何基线：直接沿用先验位移（不修正）
    geom_errs = [abs(q['prior_err_m']) for q in queries]
    results['geom_only'] = {
        'usable_frame_ratio': 0.0,
        'multipeak_abstain_ratio': 0.0,
        'along_wall_p50_m': round(_percentile(geom_errs, 0.50), 4),
        'along_wall_p95_m': round(_percentile(geom_errs, 0.95), 4),
        'along_wall_max_m': round(max(geom_errs) if geom_errs else 0.0, 4),
        'high_conf_large_err_ratio': 0.0,
    }

    rng = random.Random(seed)
    modes = ['raw', 'local_zscore', 'gradient', 'shuffled_zscore']
    for mode in modes:
        is_shuffled = (mode == 'shuffled_zscore')
        core_mode = 'local_zscore' if is_shuffled else mode
        errs = []
        accepted = 0
        multipeak = 0
        high_conf_large = 0

        for q in queries:
            sig = list(q['profile'])
            if is_shuffled:
                rng.shuffle(sig)
            prior_idx = int(round((q['true_s_m'] + q['prior_err_m']) / bin_size_m))
            ok, delta_bins, reason = _match_1d_shift(
                ref_map, sig, prior_idx, radius_bins, core_mode)
            if ok:
                accepted += 1
                est_s = (prior_idx + delta_bins) * bin_size_m
                err = abs(est_s - q['true_s_m'])
                if err > large_err_thresh_m:
                    high_conf_large += 1
                errs.append(err)
            else:
                if reason == 'multipeak_ambiguous':
                    multipeak += 1
                errs.append(abs(q['prior_err_m']))

        n_q = max(1, len(queries))
        results[mode] = {
            'usable_frame_ratio': round(accepted / n_q, 4),
            'multipeak_abstain_ratio': round(multipeak / n_q, 4),
            'along_wall_p50_m': round(_percentile(errs, 0.50), 4),
            'along_wall_p95_m': round(_percentile(errs, 0.95), 4),
            'along_wall_max_m': round(max(errs) if errs else 0.0, 4),
            'high_conf_large_err_ratio': round(high_conf_large / max(1, accepted), 4),
        }
    return results


def _cosine_sim(a, b):
    na = math.sqrt(sum(x * x for x in a))
    nb = math.sqrt(sum(y * y for y in b))
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    return sum(x * y for x, y in zip(a, b)) / (na * nb)


def evaluate_place_retrieval(
    db_places,
    pos_queries,
    hard_neg_queries,
    mode='local_zscore',
    target_recall=0.80,
):
    """实验 3：困难负样本地点检索对比（geom_only vs intensity_only vs geom_plus_intensity）."""
    variants = ['geom_only', 'intensity_only', 'geom_plus_intensity']
    out = {}

    for var in variants:
        pos_scores = []
        neg_scores = []
        top1_hits = 0

        for q in pos_queries:
            best_id = None
            best_sc = -1e9
            for db in db_places:
                g_sc = _cosine_sim(q['geom_desc'], db['geom_desc'])
                q_int = _transform_signal(q['intensity_desc'], mode)
                d_int = _transform_signal(db['intensity_desc'], mode)
                i_sc = max(
                    _ncc_score(q_int, d_int),
                    _ncc_score(list(reversed(q_int)), d_int),
                )
                if var == 'geom_only':
                    sc = g_sc
                elif var == 'intensity_only':
                    sc = i_sc
                else:
                    sc = 0.5 * g_sc + 0.5 * i_sc
                if sc > best_sc:
                    best_sc = sc
                    best_id = db['id']
            pos_scores.append(best_sc)
            if best_id == q['true_id']:
                top1_hits += 1

        for q in hard_neg_queries:
            best_sc = -1e9
            for db in db_places:
                g_sc = _cosine_sim(q['geom_desc'], db['geom_desc'])
                q_int = _transform_signal(q['intensity_desc'], mode)
                d_int = _transform_signal(db['intensity_desc'], mode)
                i_sc = max(
                    _ncc_score(q_int, d_int),
                    _ncc_score(list(reversed(q_int)), d_int),
                )
                if var == 'geom_only':
                    sc = g_sc
                elif var == 'intensity_only':
                    sc = i_sc
                else:
                    sc = 0.5 * g_sc + 0.5 * i_sc
                if sc > best_sc:
                    best_sc = sc
            neg_scores.append(best_sc)

        pos_sorted = sorted(pos_scores, reverse=True)
        raw_idx = int(math.ceil(target_recall * len(pos_sorted))) - 1
        idx_t = min(len(pos_sorted) - 1, max(0, raw_idx))
        thresh = pos_sorted[idx_t] if pos_sorted else 1.0
        fp_rate = (
            sum(1 for s in neg_scores if s >= thresh) / max(1, len(neg_scores))
        )
        out[var] = {
            'recall_at_1': round(top1_hits / max(1, len(pos_queries)), 4),
            'fp_rate_at_target_recall': round(fp_rate, 4),
            'threshold': round(thresh, 4),
        }
    return out


def decide_radar_capability(bench_res, track_res, retrieval_res):
    """汇总三项实验，输出每款雷达的能力分级结论."""
    if bench_res.get('bench_verdict') == 'unusable':
        return 'GEOM_ONLY'

    geom_p95 = track_res['geom_only']['along_wall_p95_m']
    best_track_mode = min(
        ['raw', 'local_zscore', 'gradient'],
        key=lambda m: track_res[m]['along_wall_p95_m'],
    )
    bt = track_res[best_track_mode]
    shuf = track_res['shuffled_zscore']

    frontend_ok = (
        bt['usable_frame_ratio'] >= 0.40 and
        bt['along_wall_p95_m'] <= 0.70 * geom_p95 and
        bt['along_wall_p95_m'] < shuf['along_wall_p95_m'] and
        bt['high_conf_large_err_ratio'] <= 0.05
    )
    if not frontend_ok:
        return 'GEOM_ONLY'

    g_ret = retrieval_res['geom_only']
    gi_ret = retrieval_res['geom_plus_intensity']
    loop_ok = (
        gi_ret['recall_at_1'] >= g_ret['recall_at_1'] + 0.10 and
        gi_ret['fp_rate_at_target_recall'] <= max(0.15, g_ret['fp_rate_at_target_recall'])
    )
    return 'FRONTEND_AND_LOOP' if loop_ok else 'FRONTEND_ONLY'


def run_synthetic_demo(seed=2026):
    """构建带增益漂移、重复门框与困难负样本的合成盲测基准."""
    rng = random.Random(seed)
    bin_size_m = 0.05
    n_bins = 400  # 20 m 走廊

    # 1) 构造 20m 走廊真实反射率曲线：前 14m 为多样材质墙面，后 6m 为每 2m 重复的门框
    ref_map = []
    for i in range(n_bins):
        s = i * bin_size_m
        if s < 14.0:
            val = (
                40.0 + 18.0 * math.sin(0.9 * s) + 12.0 * math.cos(2.3 * s + 0.4) +
                (35.0 if (3.2 <= s <= 3.6 or 7.5 <= s <= 7.8 or 11.0 <= s <= 11.4) else 0.0)
            )
        else:
            # 14..20m: 每 2.0m 严格重复的门框纹理（测试多峰弃权）
            phase = (s - 14.0) % 2.0
            val = 80.0 if (0.4 <= phase <= 0.7) else 35.0
        ref_map.append(val)

    # 模拟台架扫描帧（180 束）
    bench_frames = []
    for k in range(20):
        ranges = [2.5 + 0.1 * math.sin(i * 0.1) for i in range(180)]
        intens = [
            max(0.0, ref_map[(k * 5 + i) % n_bins] * 1.05 + rng.gauss(0.0, 1.5))
            for i in range(180)
        ]
        bench_frames.append({'ranges': ranges, 'intensities': intens})
    bench_res = evaluate_bench_quality(bench_frames)

    # 2) 沿墙盲测查询（跨天 +15% 增益漂移 + 直流偏移 +10 + 高斯噪声）
    queries = []
    win_bins = 48  # 2.4 m 视窗
    for idx in range(50):
        true_s = 1.0 + (idx % 24) * 0.45
        if idx >= 40:
            # 后 10 帧落在重复门框区，验证多峰弃权
            true_s = 14.5 + (idx - 40) * 0.25
        start_b = int(round(true_s / bin_size_m))
        if start_b + win_bins >= n_bins:
            continue
        prior_err = rng.uniform(-0.30, 0.30)
        gain = 1.18
        bias = 12.0
        profile = [
            gain * ref_map[start_b + j] + bias + rng.gauss(0.0, 2.0)
            for j in range(win_bins)
        ]
        queries.append({
            'true_s_m': start_b * bin_size_m,
            'prior_err_m': prior_err,
            'profile': profile,
        })
    track_res = evaluate_corridor_tracking(ref_map, queries, bin_size_m=bin_size_m, seed=seed)

    # 3) 地点检索实验：10 条几何高度相似走廊，各自有不同材料反射序列
    db_places = []
    for pid in range(10):
        geom = [1.0 + rng.gauss(0.0, 0.03) for _ in range(16)]
        inten = [
            30.0 + 25.0 * math.sin((pid + 1) * 0.7 * j + pid) +
            15.0 * math.cos((pid + 2) * 0.4 * j)
            for j in range(32)
        ]
        db_places.append({'id': pid, 'geom_desc': geom, 'intensity_desc': inten})

    pos_q = []
    for db in db_places:
        # 反向回访（翻转强度序列）+ 增益漂移 + 噪声
        pos_q.append({
            'true_id': db['id'],
            'geom_desc': [v + rng.gauss(0.0, 0.04) for v in db['geom_desc']],
            'intensity_desc': [
                1.15 * v + 8.0 + rng.gauss(0.0, 2.5)
                for v in reversed(db['intensity_desc'])
            ],
        })
    hard_neg_q = []
    for k in range(10):
        hard_neg_q.append({
            'geom_desc': [1.0 + rng.gauss(0.0, 0.03) for _ in range(16)],
            'intensity_desc': [
                30.0 + 25.0 * math.sin((k + 17) * 0.55 * j) + rng.gauss(0.0, 2.5)
                for j in range(32)
            ],
        })
    retrieval_res = evaluate_place_retrieval(
        db_places, pos_q, hard_neg_q, mode='local_zscore')

    verdict = decide_radar_capability(bench_res, track_res, retrieval_res)
    return {
        'bench': bench_res,
        'corridor_tracking': track_res,
        'place_retrieval': retrieval_res,
        'radar_verdict': verdict,
    }


def main():
    """CLI entry point for offline 2D LiDAR intensity evaluation."""
    parser = argparse.ArgumentParser(
        description='Offline 2D LiDAR reflectivity/intensity blind evaluation tool'
    )
    parser.add_argument(
        '--slocds', default='', help='Input .slocds file with optional INTENSITY lines')
    parser.add_argument(
        '--demo-synthetic', action='store_true',
        help='Run built-in synthetic blind evaluation benchmark')
    parser.add_argument(
        '--sat-value', type=float, default=None, help='Optional saturation ceiling')
    parser.add_argument('--json-out', default='', help='Optional output JSON report path')
    args = parser.parse_args()

    if args.demo_synthetic:
        report = run_synthetic_demo()
    elif args.slocds:
        frames = load_slocds_with_intensity(args.slocds)
        report = {'bench': evaluate_bench_quality(frames, sat_value=args.sat_value)}
    else:
        parser.error('Either --slocds or --demo-synthetic must be provided')

    text = json.dumps(report, indent=2, ensure_ascii=False)
    if args.json_out:
        Path(args.json_out).write_text(text + '\n', encoding='utf-8')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
