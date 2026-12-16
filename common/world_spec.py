# ファイル名 / File: common/world_spec.py
# 概要 / Description: worlds/<名前>/world.yaml を読み、世界の形 (壁の内側・障害物・出発点) を返す
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""World specs shared by the world generators, launch files and navigators.

Each world lives in worlds/<name>/ and its shape is written once, in
world.yaml. Everything else reads it from here.
"""
import math
import os
import subprocess
import time

from i18n import tr

import yaml

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
WORLDS_DIR = os.path.join(ROOT, 'worlds')


def names():
    """Names of the worlds (folders of worlds/ that have a world.yaml)."""
    return sorted(d for d in os.listdir(WORLDS_DIR)
                  if os.path.isfile(os.path.join(WORLDS_DIR, d, 'world.yaml')))


def load(name):
    path = os.path.join(WORLDS_DIR, name, 'world.yaml')
    with open(path, encoding='utf-8') as f:
        spec = yaml.safe_load(f)
    spec['dir'] = os.path.dirname(path)
    return spec


def spawn(spec):
    s = spec['spawn']
    return float(s['x']), float(s['y']), float(s.get('yaw', 0.0))


def wall_apothem(spec):
    """Distance from the center to the inner face of each wall side."""
    w = spec['wall']
    return w['inner_circumradius'] * math.cos(math.pi / w['sides'])


def side_normal_deg(spec, i):
    """Outward normal of wall side i (side 0 lies between vertex 0 and vertex 1)."""
    w = spec['wall']
    return w['first_vertex_deg'] + 180.0 / w['sides'] + 360.0 / w['sides'] * i


def vertex_column_centers(spec):
    """Centers of the vertex columns: the vertices of the wall centerline."""
    w = spec['wall']
    n = w['sides']
    r = (wall_apothem(spec) + w['thickness'] / 2) / math.cos(math.pi / n)
    return [(r * math.cos(math.radians(w['first_vertex_deg'] + 360.0 / n * k)),
             r * math.sin(math.radians(w['first_vertex_deg'] + 360.0 / n * k))) for k in range(n)]


def inside(spec, p, margin=0.0):
    """True if p is inside the wall, at least margin away from it."""
    a = wall_apothem(spec) - margin
    for i in range(spec['wall']['sides']):
        t = math.radians(side_normal_deg(spec, i))
        if p[0] * math.cos(t) + p[1] * math.sin(t) > a:
            return False
    return True


def obstacles(spec):
    """Obstacles as circles (x, y, r): pillars, vertex columns and blocks."""
    out = [tuple(map(float, c)) for c in spec.get('pillars', [])]
    if 'vertex_columns' in spec:
        r = spec['vertex_columns']['circumradius']
        out += [(x, y, r) for x, y in vertex_column_centers(spec)]
    out += [tuple(map(float, c)) for c in spec.get('blocks', [])]
    return out


def inner_wall_segments(spec):
    """Walls between pillars (inner_walls.connect, 1-based numbers into pillars) as ((x, y), (x, y))."""
    iw = spec.get('inner_walls')
    if not iw:
        return []
    pil = spec['pillars']
    return [((float(pil[a - 1][0]), float(pil[a - 1][1])), (float(pil[b - 1][0]), float(pil[b - 1][1])))
            for a, b in iw['connect']]


def _dist_to_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def clear(spec, p, margin):
    """True if p is at least margin away from every obstacle (circles and inner walls)."""
    if any(math.hypot(p[0] - x, p[1] - y) < r + margin for x, y, r in obstacles(spec)):
        return False
    iw = spec.get('inner_walls')
    if iw:
        half = iw['thickness'] / 2
        if any(_dist_to_segment(p, a, b) < half + margin for a, b in inner_wall_segments(spec)):
            return False
    return True


def random_goal(spec, start, rng, margin, min_dist):
    """A random point inside the wall, clear of obstacles by margin, min_dist from start."""
    lim = spec['wall']['inner_circumradius']
    for _ in range(10000):
        p = (rng.uniform(-lim, lim), rng.uniform(-lim, lim))
        if not inside(spec, p, margin):
            continue
        if not clear(spec, p, margin):
            continue
        if math.hypot(p[0] - start[0], p[1] - start[1]) < min_dist:
            continue
        return p
    raise RuntimeError(tr('ゴールを置ける場所が見つかりませんでした', 'Could not find a place for the goal'))


def detect(tries=4):
    """Name of the world running in Gazebo, by its model name. Retries while Gazebo starts."""
    specs = [load(n) for n in names()]
    for _ in range(tries):
        try:
            out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True,
                                 timeout=20).stdout
        except (OSError, subprocess.TimeoutExpired):
            out = ''
        for s in specs:
            if f'- {s["gz_model"]}' in out:
                return s['name']
        time.sleep(3)
    return None
