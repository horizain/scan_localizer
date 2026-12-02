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

"""Unit tests for tools/eval_lidar_intensity.py."""

from pathlib import Path
import tempfile
import unittest

from tools import eval_lidar_intensity as eli


class EvalLidarIntensityTest(unittest.TestCase):
    """Test offline bench quality check, corridor tracking blind eval, and place retrieval."""

    def test_load_slocds_with_intensity_backward_compatible(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            p = Path(tmpdir) / 'sample.slocds'
            p.write_text(
                'SCAN 1.000000 0 0 0 -1.0 0.5 12.0 3 1.0 2.0 3.0\n'
                'INTENSITY 1.000000 3 10.0 50.0 90.0\n'
                'SCAN 2.000000 0.1 0 0 -1.0 0.5 12.0 3 1.1 2.1 3.1\n',
                encoding='utf-8',
            )
            frames = eli.load_slocds_with_intensity(p)
            self.assertEqual(len(frames), 2)
            self.assertEqual(frames[0]['intensities'], [10.0, 50.0, 90.0])
            self.assertEqual(frames[1]['intensities'], [])

    def test_bench_quality_detects_unusable_and_usable(self):
        empty_frames = [{'ranges': [1.0, 2.0, 3.0, 4.0], 'intensities': []}]
        r_empty = eli.evaluate_bench_quality(empty_frames)
        self.assertEqual(r_empty['bench_verdict'], 'unusable')

        const_frames = [
            {'ranges': [1.0, 2.0, 3.0, 4.0, 5.0], 'intensities': [42.0] * 5}
            for _ in range(5)
        ]
        r_const = eli.evaluate_bench_quality(const_frames)
        self.assertEqual(r_const['bench_verdict'], 'unusable')

        good_frames = [
            {'ranges': [1.0, 2.0, 3.0, 4.0, 5.0], 'intensities': [10.0, 25.0, 40.0, 60.0, 85.0]}
            for _ in range(5)
        ]
        r_good = eli.evaluate_bench_quality(good_frames)
        self.assertEqual(r_good['bench_verdict'], 'usable_raw')
        self.assertAlmostEqual(r_good['aligned_ratio'], 1.0, places=4)

    def test_synthetic_blind_eval_pipeline_and_controls(self):
        rep = eli.run_synthetic_demo(seed=2026)
        self.assertEqual(rep['bench']['bench_verdict'], 'usable_raw')
        track = rep['corridor_tracking']
        # 局部 Z-score 应显著优于纯几何与打乱强度对照，且高置信大误差率低
        self.assertLess(
            track['local_zscore']['along_wall_p95_m'],
            0.5 * track['geom_only']['along_wall_p95_m'],
        )
        self.assertLess(
            track['local_zscore']['along_wall_p95_m'],
            track['shuffled_zscore']['along_wall_p95_m'],
        )
        self.assertLessEqual(track['local_zscore']['high_conf_large_err_ratio'], 0.05)
        # 重复门框区应触发多峰弃权
        self.assertGreater(track['local_zscore']['multipeak_abstain_ratio'], 0.0)
        # 几何+强度检索应优于纯几何
        ret = rep['place_retrieval']
        self.assertGreater(
            ret['geom_plus_intensity']['recall_at_1'],
            ret['geom_only']['recall_at_1'],
        )
        self.assertEqual(rep['radar_verdict'], 'FRONTEND_AND_LOOP')


if __name__ == '__main__':
    unittest.main()
