#!/usr/bin/env python3
# ファイル名 / File: common/make_polygon_world.py
# 概要 / Description: worlds/<名前>/world.yaml の数値から、正五角形の壁に文字を刻み、頂点に五角柱、中に柱と柱をつなぐ壁を置いた Gazebo の世界 (world.sdf) を作る
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu):  python3 worlds/<名前>/make_world.py  (各世界のフォルダーから呼ぶ)
# 要るもの: python3-pil (ROS 2 Jazzy desktop に含まれる)、DejaVu Sans Bold、ros-jazzy-turtlebot3-gazebo
"""Generate worlds/<name>/world.sdf from worlds/<name>/world.yaml.

The world keeps the 9 cylinder pillars of turtlebot3_world, replaces the hexagon
wall with a regular pentagon wall, and replaces the green hexagon blocks with a
green pentagonal column at each vertex of the wall. Each column has one edge
(its base) facing the center. The text is engraved into the outer face of the
wall on the side given in world.yaml (the -x side faces Gazebo's default camera).
All numbers come from world.yaml, which the navigators also read.
Optional: inner_walls in world.yaml connect pillars with walls, and top_engraving cuts
text into a plate on top of one of those walls, readable from directly above.
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import world_spec  # noqa: E402

SRC_DIR = '/opt/ros/jazzy/share/turtlebot3_gazebo'
SRC_MODEL = SRC_DIR + '/models/turtlebot3_world/model.sdf'
SRC_WORLD = SRC_DIR + '/worlds/turtlebot3_world.world'



def rgba(c):
    return ' '.join(f'{v:g}' for v in c) + ' 1'


def configure(name):
    """Read worlds/<name>/world.yaml into the module settings used below."""
    global SPEC, OUT, TEXT, FONT, R_INNER, THICK, HEIGHT, DEPTH, TEXT_H, PIXEL, TEXT_SIDE
    global COLUMN_R, COLUMN_H, WALL_RGBA, RECESS_RGBA, COLUMN_RGBA
    SPEC = world_spec.load(name)
    OUT = os.path.join(SPEC['dir'], 'world.sdf')
    w, e, c = SPEC['wall'], SPEC['engraving'], SPEC['vertex_columns']
    assert w['sides'] == 5 and c['sides'] == 5, 'この作り方は正五角形の壁と五角柱だけに対応する'
    TEXT, FONT = e['text'], e['font']
    R_INNER = w['inner_circumradius']   # 内側の頂点までの距離 / circumradius of the inner face [m]
    THICK = w['thickness']              # 壁の厚さ / wall thickness [m]
    HEIGHT = w['height']                # 壁の高さ / wall height [m]
    DEPTH = e['depth']                  # 刻みの深さ / engraving depth [m]
    TEXT_H = e['text_height']           # 文字の帯の高さ / height of the text band [m]
    PIXEL = e['pixel']                  # 文字の細かさ / engraving resolution [m]
    TEXT_SIDE = e['side']               # 刻む辺 / engraved side
    COLUMN_R = c['circumradius']        # 頂点の五角柱の外接円の半径 [m]
    COLUMN_H = c['height']              # 頂点の五角柱の高さ [m]
    WALL_RGBA = rgba(w['color'])
    RECESS_RGBA = rgba(e['recess_color'])
    COLUMN_RGBA = rgba(c['color'])


def material(rgba):
    return (f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def box_visual(name, x, y, z, yaw, sx, sy, sz, rgba):
    return (f'<visual name="{name}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.6f}</pose>'
            f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'
            f'{material(rgba)}</visual>')


def box_collision(name, x, y, z, yaw, sx, sy, sz):
    return (f'<collision name="{name}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.6f}</pose>'
            f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>')


def text_bitmap(text=None, height=None, pixel=None):
    """Return rows of booleans (True = engraved), top row first."""
    text, height, pixel = text or TEXT, height or TEXT_H, pixel or PIXEL
    rows = round(height / pixel)
    size = rows
    font = ImageFont.truetype(FONT, size)
    while True:
        l, t, r, b = font.getbbox(text)
        if b - t <= rows:
            break
        size -= 1
        font = ImageFont.truetype(FONT, size)
    img = Image.new('1', (r - l, rows), 0)
    ImageDraw.Draw(img).text((-l, (rows - (b - t)) // 2 - t), text, fill=1, font=font)
    w, h = img.size
    px = img.load()
    return [[bool(px[c, r_]) for c in range(w)] for r_ in range(h)]


def rectangles(mask):
    """Cover the False cells of mask with rectangles (greedy). Returns (row, col, h, w)."""
    h, w = len(mask), len(mask[0])
    used = [[mask[r][c] for c in range(w)] for r in range(h)]
    out = []
    for r in range(h):
        c = 0
        while c < w:
            if used[r][c]:
                c += 1
                continue
            c2 = c
            while c2 < w and not used[r][c2]:
                c2 += 1
            r2 = r + 1
            while r2 < h and all(not used[r2][k] for k in range(c, c2)):
                r2 += 1
            for rr in range(r, r2):
                for k in range(c, c2):
                    used[rr][k] = True
            out.append((r, c, r2 - r, c2 - c))
            c = c2
    return out


def wall_parts():
    apothem_in = R_INNER * math.cos(math.pi / 5)
    apothem_mid = apothem_in + THICK / 2
    length = 2 * (apothem_in + THICK) * math.tan(math.pi / 5)  # 外側の長さで角を閉じる
    parts = []
    for i in range(5):
        a = math.radians(world_spec.side_normal_deg(SPEC, i))   # 辺の外向きの向き
        nx, ny = math.cos(a), math.sin(a)
        cx, cy = apothem_mid * nx, apothem_mid * ny
        yaw = a + math.pi / 2                      # 箱の x を辺に沿わせる
        parts.append(box_collision(f'wall_{i}', cx, cy, HEIGHT / 2, yaw, length, THICK, HEIGHT))
        if i != TEXT_SIDE:
            parts.append(box_visual(f'wall_{i}', cx, cy, HEIGHT / 2, yaw, length, THICK, HEIGHT, WALL_RGBA))
            continue
        # 刻む辺: 奥の板 + 文字の帯の外側 + 文字の帯 (文字の部分を空ける)
        back = THICK - DEPTH
        bx = (apothem_in + back / 2) * nx
        by = (apothem_in + back / 2) * ny
        parts.append(box_visual('wall_text_back', bx, by, HEIGHT / 2, yaw, length, back, HEIGHT, WALL_RGBA))
        mask = text_bitmap()
        rows, cols = len(mask), len(mask[0])
        band_w, band_h = cols * PIXEL, rows * PIXEL
        z0 = HEIGHT / 2 - band_h / 2               # 帯の下端
        fd = apothem_in + back + DEPTH / 2          # 表の層の中心までの距離
        fx, fy = fd * nx, fd * ny
        # 見る人の右 = z x n (外から見て左から右へ読める向き)
        rx, ry = -ny, nx
        # 箱の x 軸 (yaw の向き) は右の向きと同じ / the box x axis equals the right direction

        def front(name, s0, s1, z_lo, z_hi):  # s は帯の左端から右へ測る [m]、壁の中心は s = 0
            s = (s0 + s1) / 2
            return box_visual(name, fx + s * rx, fy + s * ry, (z_lo + z_hi) / 2, yaw,
                              s1 - s0, DEPTH, z_hi - z_lo, WALL_RGBA)
        half = length / 2
        parts.append(front('text_left', -half, -band_w / 2, 0, HEIGHT))
        parts.append(front('text_right', band_w / 2, half, 0, HEIGHT))
        parts.append(front('text_below', -band_w / 2, band_w / 2, 0, z0))
        parts.append(front('text_above', -band_w / 2, band_w / 2, z0 + band_h, HEIGHT))
        for k, (r, c, h, w) in enumerate(rectangles(mask)):
            s0 = -band_w / 2 + c * PIXEL
            z_hi = z0 + band_h - r * PIXEL
            parts.append(front(f'text_px{k}', s0, s0 + w * PIXEL, z_hi - h * PIXEL, z_hi))
        # 刻みの底 (暗い色) / bottom of the engraving
        bd = apothem_in + back + 0.0005
        parts.append(box_visual('text_recess', bd * nx, bd * ny, HEIGHT / 2, yaw,
                                band_w, 0.001, band_h, RECESS_RGBA))
    return parts


def original_obstacles():
    """The 9 cylinder pillars of turtlebot3_world (the wall and the hexagon blocks are left out).

    They are copied from the original world, and checked against the pillars in world.yaml.
    """
    root = ET.parse(SRC_MODEL).getroot()
    link = root.find('.//link')
    out, found = [], set()
    for el in link:
        if el.tag in ('collision', 'visual') and el.find('.//cylinder') is not None:
            out.append(ET.tostring(el, encoding='unicode'))
            if el.tag == 'collision':
                x, y = (float(v) for v in el.find('pose').text.split()[:2])
                r = float(el.find('.//cylinder/radius').text)
                found.add((round(x, 3), round(y, 3), round(r, 3)))
    want = {tuple(round(float(v), 3) for v in c) for c in SPEC['pillars']}
    assert found == want, f'world.yaml の pillars が元の世界と違う: {sorted(found ^ want)}'
    return out


def vertex_columns():
    """A green pentagonal column at each vertex of the wall, one edge (base) facing the center."""
    out = []
    for i, (cx, cy) in enumerate(world_spec.vertex_column_centers(SPEC)):  # 壁の厚さの中心線の頂点
        th = math.atan2(cy, cx)                       # 頂点の向き / vertex direction
        # 頂点の1つを外 (th) に向けると、反対の辺 (底辺) が中心を向く
        pts = ''.join(f'<point>{COLUMN_R * math.cos(th + 2 * math.pi / 5 * k):.4f} '
                      f'{COLUMN_R * math.sin(th + 2 * math.pi / 5 * k):.4f}</point>' for k in range(5))
        geom = f'<geometry><polyline>{pts}<height>{COLUMN_H}</height></polyline></geometry>'
        pose = f'<pose>{cx:.4f} {cy:.4f} 0 0 0 0</pose>'
        out.append(f'<collision name="column_{i}">{pose}{geom}</collision>')
        out.append(f'<visual name="column_{i}">{pose}{geom}{material(COLUMN_RGBA)}</visual>')
    return out


def inner_walls():
    """Walls that connect pillars (inner_walls in world.yaml), as boxes from center to center."""
    iw = SPEC.get('inner_walls')
    if not iw:
        return []
    out = []
    for k, (a, b) in enumerate(world_spec.inner_wall_segments(SPEC)):
        cx, cy = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        h = iw['height']
        out.append(box_collision(f'inner_wall_{k}', cx, cy, h / 2, yaw, length, iw['thickness'], h))
        out.append(box_visual(f'inner_wall_{k}', cx, cy, h / 2, yaw, length, iw['thickness'], h,
                              rgba(iw['color'])))
    return out


def top_engraving():
    """Text cut into a thin plate on top of an inner wall, readable from directly above.

    top_engraving in world.yaml names the pillars at both ends of the wall (from = left end
    as seen from above, to = right end). The plate (depth thick) lies on the wall top between
    the edges of those pillars, so it also covers the pillars in between. The letters are holes
    in the plate down to a dark sheet, and the plate is only a visual (the walls below keep
    their collisions), so the laser and the navigators are not affected.
    """
    te = SPEC.get('top_engraving')
    if not te:
        return []
    iw, pillars = SPEC['inner_walls'], SPEC['pillars']
    ax, ay, ar = pillars[te['from'] - 1]
    bx, by, br = pillars[te['to'] - 1]
    dist = math.hypot(bx - ax, by - ay)
    dx, dy = (bx - ax) / dist, (by - ay) / dist     # 読む向き (上から見て左から右) / reading direction
    ux, uy = -dy, dx                                 # 文字の上 (読む向きを左へ 90°) / up of the letters
    yaw = math.atan2(dy, dx)
    length = dist - ar - br                          # 柱の縁から縁まで / pillar edge to pillar edge
    width = iw['thickness']
    depth, pixel = te['depth'], te['pixel']
    base = iw['height']                              # 壁のてっぺん / top of the wall
    s_mid = ar + length / 2                          # 板の中心 (from の柱の中心から) / plate center
    cx, cy = ax + s_mid * dx, ay + s_mid * dy
    mask = text_bitmap(te['text'], te['text_height'], pixel)
    rows, cols = len(mask), len(mask[0])
    band_w, band_h = cols * pixel, rows * pixel
    assert band_w <= length and band_h <= width, \
        f'top_engraving の文字 ({band_w:.2f} x {band_h:.2f} m) が板 ({length:.2f} x {width:.2f} m) に収まらない'
    rgba_plate, zc = rgba(iw['color']), base + depth / 2

    def plate(name, s0, s1, t0, t1):  # s は読む向き、t は文字の上の向き。板の中心が 0 / plate center is 0
        s, t = (s0 + s1) / 2, (t0 + t1) / 2
        ov = 0.0004  # 隣の箱と少し重ね、丸めの隙間から底が線で見えないようにする / overlap to hide seams
        return box_visual(name, cx + s * dx + t * ux, cy + s * dy + t * uy, zc, yaw,
                          s1 - s0 + ov, t1 - t0 + ov, depth, rgba_plate)
    hl, hw, bw, bh = length / 2, width / 2, band_w / 2, band_h / 2
    parts = [box_visual('top_text_recess', cx, cy, base + 0.0005, yaw, length, width, 0.001, RECESS_RGBA),
             plate('top_text_left', -hl, -bw, -hw, hw),
             plate('top_text_right', bw, hl, -hw, hw),
             plate('top_text_below', -bw, bw, -hw, -bh),
             plate('top_text_above', -bw, bw, bh, hw)]
    for k, (r, c, h, w) in enumerate(rectangles(mask)):
        s0 = -bw + c * pixel
        t_hi = bh - r * pixel
        parts.append(plate(f'top_text_px{k}', s0, s0 + w * pixel, t_hi - h * pixel, t_hi))
    return parts


def main(name):
    configure(name)
    walls = wall_parts() + top_engraving()
    obstacles = original_obstacles() + vertex_columns() + inner_walls()
    # 物理・プラグイン・地面・太陽は元の世界のまま使い、モデルだけを差し替える
    src = open(SRC_WORLD, encoding='utf-8').read()
    i, j = src.index('<model name="turtlebot3_world">'), src.index('</model>') + len('</model>')
    model = (f'<model name="{SPEC["gz_model"]}">\n      <static>1</static>\n      <link name="walls">\n        '
             + '\n        '.join(walls)
             + '\n      </link>\n      <link name="obstacles">\n        '
             + '\n        '.join(o.strip() for o in obstacles)
             + '\n      </link>\n    </model>')
    header = ('<!--\n'
              f'  ファイル名 / File: worlds/{name}/world.sdf\n'
              f'  概要 / Description: {SPEC["description"]} (world.yaml から make_world.py で生成。手で直さない)\n'
              '  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office\n'
              '  作成日 / Created: 2026-12-14\n'
              '  ライセンス / License: Apache-2.0 (turtlebot3_gazebo の世界から作ったため)\n'
              '  SPDX-License-Identifier: Apache-2.0\n'
              '  元 / Based on: turtlebot3_gazebo の turtlebot3_world (ROBOTIS)。壁を正五角形に、緑の六角形を頂点の五角柱に替えた。\n'
              '-->\n')
    head, rest = src[:i], src[j:]
    decl_end = head.index('?>') + 2
    sdf = head[:decl_end] + '\n' + header + head[decl_end:].lstrip('\n') + model + rest
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w', encoding='utf-8', newline='\n') as f:
        f.write(sdf)
    n_px = sum(1 for p in walls if 'text_px' in p)
    print(f'wrote {os.path.normpath(OUT)}: wall parts {len(walls)}, text boxes {n_px}')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('使い方: python3 common/make_polygon_world.py 世界の名前')
    main(sys.argv[1])
