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
"""Offline map health analyzer and semantic corridor zone generator.

Reads a ROS 2 occupancy map (.yaml + .pgm), computes the exact C++-compatible
64-bit FNV-1a ``map_hash``, evaluates 2D LiDAR-visibility Fisher information
matrices (``H = sum n_i n_i^T``) across free space, clusters degenerate
corridor segments into polygons, and exports a starter ``zones.json`` (plus an
optional pure-Python PNG heatmap overlay).
"""

import argparse
from collections import deque
import json
import math
import os
import struct
import zlib
from typing import Dict, List, Optional, Tuple


class OccupancyMap:
    """In-memory ROS 2 occupancy grid (bottom-up row-major, matching map_io.cpp)."""

    def __init__(
        self,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        cells: bytearray,
    ) -> None:
        """Initialize occupancy grid with ROS metadata and signed-byte cells."""
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.cells = cells  # unsigned view of int8 (-1 -> 255, 0 -> 0, 100 -> 100)

    def cell(self, gx: int, gy: int) -> int:
        """Return signed occupancy value in [-1, 100] at grid cell (gx, gy)."""
        v = self.cells[gy * self.width + gx]
        return v - 256 if v >= 128 else v

    def grid_to_world(self, gx: float, gy: float) -> Tuple[float, float]:
        """Convert continuous cell center (gx, gy) to map-frame meters."""
        return (
            self.origin_x + (gx + 0.5) * self.resolution,
            self.origin_y + (gy + 0.5) * self.resolution,
        )


def _parse_simple_yaml(yaml_path: str) -> Dict[str, str]:
    """Parse flat ROS map_server YAML without requiring PyYAML."""
    cfg: Dict[str, str] = {}
    with open(yaml_path, 'r', encoding='utf-8') as f:
        for raw in f:
            line = raw.split('#', 1)[0].strip()
            if not line or ':' not in line:
                continue
            k, v = line.split(':', 1)
            cfg[k.strip()] = v.strip().strip('"').strip("'")
    return cfg


def _read_pgm(pgm_path: str) -> Tuple[int, int, int, bytes]:
    """Read binary P5 or ASCII P2 PGM image and return (width, height, maxval, pixels)."""
    with open(pgm_path, 'rb') as f:
        data = f.read()

    n = len(data)
    pos = 0

    def next_token() -> bytes:
        nonlocal pos
        while pos < n:
            if data[pos:pos + 1] == b'#':
                nl = data.find(b'\n', pos)
                pos = n if nl < 0 else nl + 1
            elif data[pos:pos + 1] in b' \t\r\n':
                pos += 1
            else:
                break
        start = pos
        while pos < n and data[pos:pos + 1] not in b' \t\r\n#':
            pos += 1
        return data[start:pos]

    magic = next_token()
    if magic not in (b'P5', b'P2'):
        raise ValueError(f'Unsupported PGM magic: {magic!r}')
    width = int(next_token())
    height = int(next_token())
    maxval = int(next_token())
    if width <= 0 or height <= 0 or maxval <= 0 or maxval > 255:
        raise ValueError(f'Invalid PGM header: {width}x{height} maxval={maxval}')

    if magic == b'P5':
        if pos < n and data[pos:pos + 1] in b' \t\r\n':
            pos += 1
        pixels = data[pos:pos + width * height]
        if len(pixels) != width * height:
            raise ValueError('Truncated P5 PGM payload')
        return width, height, maxval, pixels

    vals = [int(next_token()) for _ in range(width * height)]
    return width, height, maxval, bytes(vals)


def load_ros_map(yaml_path: str) -> OccupancyMap:
    """Load a ROS 2 map (.yaml + .pgm) matching src/map_io.cpp conventions."""
    cfg = _parse_simple_yaml(yaml_path)
    img_rel = cfg.get('image', '')
    if not img_rel:
        raise ValueError('Missing image field in map YAML')
    img_path = img_rel if os.path.isabs(img_rel) else os.path.join(
        os.path.dirname(os.path.abspath(yaml_path)), img_rel
    )
    resolution = float(cfg.get('resolution', '0.05'))
    origin_str = cfg.get('origin', '[0.0, 0.0, 0.0]').strip('[]')
    origin_parts = [float(x.strip()) for x in origin_str.split(',')]
    origin_x = origin_parts[0] if len(origin_parts) > 0 else 0.0
    origin_y = origin_parts[1] if len(origin_parts) > 1 else 0.0
    negate = int(float(cfg.get('negate', '0'))) != 0
    occ_th = float(cfg.get('occupied_thresh', '0.65'))
    free_th = float(cfg.get('free_thresh', '0.196'))

    width, height, maxval, pixels = _read_pgm(img_path)
    cells = bytearray(width * height)
    inv_max = 1.0 / float(maxval)

    # Flip vertically (PGM row 0 is top; ROS map row 0 is bottom)
    for py in range(height):
        ry = height - 1 - py
        row_src = py * width
        row_dst = ry * width
        for px in range(width):
            raw = pixels[row_src + px] * inv_max
            occ = raw if negate else (1.0 - raw)
            if occ > occ_th:
                cells[row_dst + px] = 100
            elif occ < free_th:
                cells[row_dst + px] = 0
            else:
                cells[row_dst + px] = 255  # int8(-1) unknown

    return OccupancyMap(width, height, resolution, origin_x, origin_y, cells)


def compute_map_hash(omap: OccupancyMap) -> str:
    """Compute the exact 16-hex 64-bit FNV-1a hash matching MapField::map_hash()."""
    mask64 = 0xFFFFFFFFFFFFFFFF
    prime = 1099511628211
    h = 14695981039346656037

    header = struct.pack(
        '<iiddd', omap.width, omap.height, omap.resolution, omap.origin_x, omap.origin_y
    )
    for b in header:
        h = ((h ^ b) * prime) & mask64
    for b in omap.cells:
        h = ((h ^ b) * prime) & mask64
    return f'{h:016x}'


def _raycast_hit(
    omap: OccupancyMap,
    x0: float,
    y0: float,
    dx: float,
    dy: float,
    max_steps: int,
    occ_thresh: int = 65,
) -> Optional[Tuple[int, int]]:
    """Step along a ray in grid coordinates until hitting an occupied cell."""
    w, h = omap.width, omap.height
    cells = omap.cells
    x = x0
    y = y0
    for _ in range(max_steps):
        x += dx
        y += dy
        ix = int(x)
        iy = int(y)
        if ix < 1 or ix >= w - 1 or iy < 1 or iy >= h - 1:
            return None
        v = cells[iy * w + ix]
        if v < 128 and v >= occ_thresh:
            return (ix, iy)
    return None


def _wall_normal(
    omap: OccupancyMap, ix: int, iy: int, occ_thresh: int = 65
) -> Tuple[float, float]:
    """Estimate unit wall normal at occupied cell (ix, iy) via 3x3 finite difference."""
    w = omap.width
    cells = omap.cells

    def is_occ(x: int, y: int) -> float:
        v = cells[y * w + x]
        return 1.0 if (v < 128 and v >= occ_thresh) else 0.0

    gx = (
        (is_occ(ix + 1, iy - 1) + 2.0 * is_occ(ix + 1, iy) + is_occ(ix + 1, iy + 1)) -
        (is_occ(ix - 1, iy - 1) + 2.0 * is_occ(ix - 1, iy) + is_occ(ix - 1, iy + 1))
    )
    gy = (
        (is_occ(ix - 1, iy + 1) + 2.0 * is_occ(ix, iy + 1) + is_occ(ix + 1, iy + 1)) -
        (is_occ(ix - 1, iy - 1) + 2.0 * is_occ(ix, iy - 1) + is_occ(ix + 1, iy - 1))
    )
    norm = math.hypot(gx, gy)
    if norm < 1e-6:
        return (0.0, 0.0)
    return (gx / norm, gy / norm)


def _convex_hull(points: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
    """Compute 2D convex hull using Andrew's monotone chain."""
    pts = sorted(set(points))
    if len(pts) <= 2:
        return pts

    def cross(
        o: Tuple[float, float], a: Tuple[float, float], b: Tuple[float, float]
    ) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: List[Tuple[float, float]] = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0.0:
            lower.pop()
        lower.append(p)
    upper: List[Tuple[float, float]] = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0.0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _pad_polygon(
    poly: List[Tuple[float, float]], pad_m: float
) -> List[Tuple[float, float]]:
    """Expand a convex polygon outward from its centroid by pad_m meters."""
    if not poly or pad_m <= 0.0:
        return poly
    cx = sum(p[0] for p in poly) / len(poly)
    cy = sum(p[1] for p in poly) / len(poly)
    out: List[Tuple[float, float]] = []
    for x, y in poly:
        dx = x - cx
        dy = y - cy
        d = math.hypot(dx, dy)
        if d > 1e-6:
            out.append((round(x + pad_m * dx / d, 3), round(y + pad_m * dy / d, 3)))
        else:
            out.append((round(x, 3), round(y, 3)))
    return out


def analyze_corridors(
    omap: OccupancyMap,
    step_m: float = 0.50,
    range_max_m: float = 12.0,
    n_rays: int = 36,
    ratio_thresh: float = 0.15,
    min_length_m: float = 4.0,
    pad_m: float = 0.35,
) -> Tuple[List[dict], Dict[Tuple[int, int], float]]:
    """Detect corridor-degenerate zones via LiDAR-visibility Fisher information."""
    stride = max(1, int(round(step_m / omap.resolution)))
    max_steps = max(2, int(round(range_max_m / omap.resolution)))
    ray_dirs = [
        (math.cos(2.0 * math.pi * k / n_rays), math.sin(2.0 * math.pi * k / n_rays))
        for k in range(n_rays)
    ]

    degen_scores: Dict[Tuple[int, int], float] = {}
    degen_nodes: set = set()

    sx_count = omap.width // stride
    sy_count = omap.height // stride
    for sy in range(sy_count):
        gy = sy * stride + stride // 2
        if gy <= 1 or gy >= omap.height - 2:
            continue
        for sx in range(sx_count):
            gx = sx * stride + stride // 2
            if gx <= 1 or gx >= omap.width - 2:
                continue
            if omap.cell(gx, gy) != 0:
                continue

            hxx = 0.0
            hxy = 0.0
            hyy = 0.0
            hits = 0
            for dx, dy in ray_dirs:
                hit = _raycast_hit(omap, gx + 0.5, gy + 0.5, dx, dy, max_steps)
                if hit is None:
                    continue
                nx, ny = _wall_normal(omap, hit[0], hit[1])
                if nx == 0.0 and ny == 0.0:
                    continue
                hxx += nx * nx
                hxy += nx * ny
                hyy += ny * ny
                hits += 1

            if hits < 6:
                continue
            tr = hxx + hyy
            disc = math.hypot(hxx - hyy, 2.0 * hxy)
            lam_max = 0.5 * (tr + disc)
            lam_min = max(0.0, 0.5 * (tr - disc))
            if lam_max <= 1e-6:
                continue
            ratio = lam_min / lam_max
            degen_scores[(gx, gy)] = ratio
            if ratio < ratio_thresh:
                degen_nodes.add((sx, sy))

    # 8-connected component clustering on coarse grid
    visited = set()
    zones: List[dict] = []
    cid = 0
    for node in sorted(degen_nodes):
        if node in visited:
            continue
        comp: List[Tuple[int, int]] = []
        q = deque([node])
        visited.add(node)
        while q:
            cx, cy = q.popleft()
            comp.append((cx, cy))
            for ox in (-1, 0, 1):
                for oy in (-1, 0, 1):
                    if ox == 0 and oy == 0:
                        continue
                    nb = (cx + ox, cy + oy)
                    if nb in degen_nodes and nb not in visited:
                        visited.add(nb)
                        q.append(nb)

        world_pts = [
            omap.grid_to_world(sx * stride + stride // 2, sy * stride + stride // 2)
            for sx, sy in comp
        ]
        xs = [p[0] for p in world_pts]
        ys = [p[1] for p in world_pts]
        span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if span < min_length_m or len(world_pts) < 3:
            continue

        hull = _convex_hull(world_pts)
        if len(hull) < 3:
            # Degenerate 1D line of sample points -> build padded AABB rectangle
            x0, x1 = min(xs) - pad_m, max(xs) + pad_m
            y0, y1 = min(ys) - pad_m, max(ys) + pad_m
            poly = [
                [round(x0, 3), round(y0, 3)],
                [round(x1, 3), round(y0, 3)],
                [round(x1, 3), round(y1, 3)],
                [round(x0, 3), round(y1, 3)],
            ]
        else:
            padded = _pad_polygon(hull, pad_m)
            poly = [[p[0], p[1]] for p in padded]

        cid += 1
        zones.append({
            'id': f'corridor_{cid}',
            'name': f'auto_corridor_{cid}',
            'profile': 'corridor',
            'scope': 'robot_pose',
            'priority': 10,
            'hysteresis_m': 0.15,
            'polygon': poly,
        })

    return zones, degen_scores


def build_zones_document(omap: OccupancyMap, zones: List[dict]) -> dict:
    """Assemble v1 zones.json dictionary compatible with semantic_zone.cpp."""
    return {
        'schema_version': 1,
        'map_hash': compute_map_hash(omap),
        'map_meta': {
            'width': omap.width,
            'height': omap.height,
            'resolution': omap.resolution,
            'origin_x': omap.origin_x,
            'origin_y': omap.origin_y,
        },
        'profiles': {},
        'zones': zones,
    }


def _write_png_rgb(path: str, width: int, height: int, rgb: bytearray) -> None:
    """Write an uncompressed/zlib RGB PNG using Python stdlib only."""
    def chunk(tag: bytes, payload: bytes) -> bytes:
        crc = zlib.crc32(tag + payload) & 0xFFFFFFFF
        return struct.pack('>I', len(payload)) + tag + payload + struct.pack('>I', crc)

    raw_rows = bytearray()
    stride = width * 3
    for y in range(height):
        raw_rows.append(0)  # Filter type 0 (None)
        raw_rows.extend(rgb[y * stride:(y + 1) * stride])

    ihdr = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    png = bytearray(b'\x89PNG\r\n\x1a\n')
    png.extend(chunk(b'IHDR', ihdr))
    png.extend(chunk(b'IDAT', zlib.compress(bytes(raw_rows), level=6)))
    png.extend(chunk(b'IEND', b''))
    with open(path, 'wb') as f:
        f.write(png)


def render_preview_png(
    omap: OccupancyMap,
    degen_scores: Dict[Tuple[int, int], float],
    zones: List[dict],
    out_path: str,
    ratio_thresh: float = 0.15,
) -> None:
    """Render occupancy grid + degeneracy heatmap + corridor polygon outlines to PNG."""
    w, h = omap.width, omap.height
    rgb = bytearray(w * h * 3)

    # Base map (top-down image orientation)
    for ry in range(h):
        iy = h - 1 - ry
        for x in range(w):
            v = omap.cell(x, ry)
            if v == 0:
                c = (245, 245, 245)
            elif v >= 65:
                c = (30, 30, 35)
            else:
                c = (180, 185, 190)
            idx = (iy * w + x) * 3
            rgb[idx] = c[0]
            rgb[idx + 1] = c[1]
            rgb[idx + 2] = c[2]

    # Overlay degenerate samples as orange/red blocks
    for (gx, gy), ratio in degen_scores.items():
        if ratio >= ratio_thresh:
            continue
        severity = max(0.0, min(1.0, 1.0 - ratio / max(1e-6, ratio_thresh)))
        col = (240, int(180 * (1.0 - severity)), 40)
        iy = h - 1 - gy
        for dy in range(-2, 3):
            ny = iy + dy
            if ny < 0 or ny >= h:
                continue
            for dx in range(-2, 3):
                nx = gx + dx
                if nx < 0 or nx >= w:
                    continue
                idx = (ny * w + nx) * 3
                rgb[idx] = col[0]
                rgb[idx + 1] = col[1]
                rgb[idx + 2] = col[2]

    # Draw polygon edges in blue
    for z in zones:
        poly = z.get('polygon', [])
        m = len(poly)
        for i in range(m):
            x0, y0 = poly[i]
            x1, y1 = poly[(i + 1) % m]
            gx0 = (x0 - omap.origin_x) / omap.resolution
            gy0 = (y0 - omap.origin_y) / omap.resolution
            gx1 = (x1 - omap.origin_x) / omap.resolution
            gy1 = (y1 - omap.origin_y) / omap.resolution
            steps = max(1, int(math.hypot(gx1 - gx0, gy1 - gy0) * 2.0))
            for s in range(steps + 1):
                t = s / steps
                px = int(round(gx0 + t * (gx1 - gx0)))
                py = h - 1 - int(round(gy0 + t * (gy1 - gy0)))
                if 0 <= px < w and 0 <= py < h:
                    idx = (py * w + px) * 3
                    rgb[idx] = 25
                    rgb[idx + 1] = 100
                    rgb[idx + 2] = 230

    _write_png_rgb(out_path, w, h, rgb)


def main() -> int:
    """CLI entry point for offline map analysis and semantic zone export."""
    parser = argparse.ArgumentParser(
        description='Analyze ROS 2 map degeneracy and export semantic zones.json.'
    )
    parser.add_argument('map_yaml', help='Path to ROS 2 map .yaml file')
    parser.add_argument(
        '-o', '--output', default='',
        help='Output zones.json path (default: <map_stem>.zones.json)'
    )
    parser.add_argument(
        '--preview-png', default='',
        help='Optional output PNG path visualizing degenerate zones'
    )
    parser.add_argument('--step-m', type=float, default=0.50, help='Sampling grid step (m)')
    parser.add_argument('--range-max', type=float, default=12.0, help='LiDAR raycast range (m)')
    parser.add_argument(
        '--ratio-thresh', type=float, default=0.15,
        help='Fisher eigenvalue ratio lambda_min/lambda_max threshold'
    )
    parser.add_argument(
        '--min-length-m', type=float, default=4.0,
        help='Minimum corridor cluster span (m)'
    )
    args = parser.parse_args()

    omap = load_ros_map(args.map_yaml)
    zones, scores = analyze_corridors(
        omap,
        step_m=args.step_m,
        range_max_m=args.range_max,
        ratio_thresh=args.ratio_thresh,
        min_length_m=args.min_length_m,
    )
    doc = build_zones_document(omap, zones)

    out_json = args.output
    if not out_json:
        stem, _ = os.path.splitext(args.map_yaml)
        out_json = stem + '.zones.json'
    with open(out_json, 'w', encoding='utf-8') as f:
        json.dump(doc, f, indent=2)
        f.write('\n')

    if args.preview_png:
        render_preview_png(omap, scores, zones, args.preview_png, args.ratio_thresh)

    print(
        f'map_hash={doc["map_hash"]} size={omap.width}x{omap.height} '
        f'detected_corridors={len(zones)} -> {out_json}'
    )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
