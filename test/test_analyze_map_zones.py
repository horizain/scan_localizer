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
"""Unit tests for tools/analyze_map_zones.py (map_hash, corridor detector, PNG export)."""

import json
import os
import sys
import tempfile
import unittest

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'tools'))
sys.path.insert(0, TOOLS_DIR)

import analyze_map_zones as amz  # noqa: E402


def _write_pgm_and_yaml(
    dirpath: str, name: str, width: int, height: int, res: float, occ_fn
) -> str:
    """Write a P5 PGM + ROS map YAML for testing."""
    pgm_name = f'{name}.pgm'
    pgm_path = os.path.join(dirpath, pgm_name)
    yaml_path = os.path.join(dirpath, f'{name}.yaml')

    pixels = bytearray(width * height)
    for py in range(height):
        ry = height - 1 - py
        for px in range(width):
            pixels[py * width + px] = 0 if occ_fn(px, ry) else 254

    with open(pgm_path, 'wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        f.write(pixels)

    with open(yaml_path, 'w', encoding='utf-8') as f:
        f.write(
            f'image: {pgm_name}\n'
            f'resolution: {res}\n'
            f'origin: [0.0, 0.0, 0.0]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.196\n'
        )
    return yaml_path


class AnalyzeMapZonesTest(unittest.TestCase):
    """Verify map loading, FNV-1a map_hash, Fisher corridor detection, and PNG preview."""

    def test_detects_long_corridor_and_exports_json_and_png(self) -> None:
        """Detect a 32m corridor and verify JSON + PNG export."""
        with tempfile.TemporaryDirectory() as tmp:
            # 32m x 3m corridor at 0.10m resolution (320 x 30 cells)
            def corridor_wall(x: int, y: int) -> bool:
                return x <= 1 or x >= 318 or y <= 1 or y >= 28

            yaml_path = _write_pgm_and_yaml(tmp, 'corridor', 320, 30, 0.10, corridor_wall)
            omap = amz.load_ros_map(yaml_path)
            h1 = amz.compute_map_hash(omap)
            self.assertEqual(len(h1), 16)
            self.assertEqual(h1, amz.compute_map_hash(omap))

            zones, scores = amz.analyze_corridors(
                omap, step_m=0.50, range_max_m=8.0, ratio_thresh=0.15, min_length_m=4.0
            )
            self.assertGreaterEqual(len(zones), 1)
            self.assertEqual(zones[0]['profile'], 'corridor')
            self.assertGreaterEqual(len(zones[0]['polygon']), 3)

            doc = amz.build_zones_document(omap, zones)
            self.assertEqual(doc['schema_version'], 1)
            self.assertEqual(doc['map_hash'], h1)
            self.assertEqual(doc['map_meta']['width'], 320)

            json_path = os.path.join(tmp, 'corridor.zones.json')
            with open(json_path, 'w', encoding='utf-8') as f:
                json.dump(doc, f)
            with open(json_path, 'r', encoding='utf-8') as f:
                loaded = json.load(f)
            self.assertEqual(loaded['map_hash'], h1)

            png_path = os.path.join(tmp, 'preview.png')
            amz.render_preview_png(omap, scores, zones, png_path)
            with open(png_path, 'rb') as f:
                sig = f.read(8)
            self.assertEqual(sig, b'\x89PNG\r\n\x1a\n')

    def test_feature_rich_room_has_no_false_corridor(self) -> None:
        """Ensure a feature-rich room with central pillar emits zero corridors."""
        with tempfile.TemporaryDirectory() as tmp:
            # 8m x 8m square room with central pillar (80 x 80 @ 0.10m)
            def room_wall(x: int, y: int) -> bool:
                border = x <= 1 or x >= 78 or y <= 1 or y >= 78
                pillar = 35 <= x <= 44 and 35 <= y <= 44
                return border or pillar

            yaml_path = _write_pgm_and_yaml(tmp, 'room', 80, 80, 0.10, room_wall)
            omap = amz.load_ros_map(yaml_path)
            zones, _ = amz.analyze_corridors(
                omap, step_m=0.50, range_max_m=10.0, ratio_thresh=0.15, min_length_m=4.0
            )
            self.assertEqual(len(zones), 0)


if __name__ == '__main__':
    unittest.main()
