#!/usr/bin/env python3
"""Tes offline tanpa ROS/Gazebo: (1) jarak jalur ke bola, (2) satu putaran kinematik dengan deteksi
kamera tiruan, (3) tes vision_core dengan gambar sintetis hasil proyeksi pinhole.
Jalankan:  python3 tools/sim_check.py [a|b]
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from asv_sim.field import get_lane, catmull_rom, wrap, BALL_R, CAM_X, CAM_H, CAM_PITCH, CAM_FOV
from asv_sim.controller import Controller


def check_path(lane):
    path = catmull_rom(lane['ctrl'], 0.1)
    dmin_ball = min(min(math.dist(p, (bx, by)) for p in path) for _, bx, by in lane['balls'])
    xs = [p[0] for p in path]; ys = [p[1] for p in path]
    print('  panjang jalur  : %.1f m (%d titik)' % (0.1 * len(path), len(path)))
    print('  jarak min ke bola (pusat): %.2f m  (butuh > %.2f)' % (dmin_ball, BALL_R + 0.25))
    for b in lane['boxes']:
        dm = min(math.dist(p, (b['x'], b['y'])) for p in path)
        print('  jarak min ke box %-5s: %.2f m' % (b['color'], dm))
    print('  bbox jalur     : x %.1f..%.1f  y %.1f..%.1f' % (min(xs), max(xs), min(ys), max(ys)))


def emulate_dets(lane, pose, rng):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    cam = (x + CAM_X * c, y + CAM_X * s)
    dets = []

    def proj(px, py):
        dx, dy = px - cam[0], py - cam[1]
        return c * dx + s * dy, -s * dx + c * dy
    for color, bx, by in lane['balls']:
        fwd, lat = proj(bx, by)
        if fwd < 0.3 or fwd > 12:
            continue
        b = math.atan2(lat, fwd)
        if abs(b) > CAM_FOV / 2:
            continue
        fwd *= 1 + rng.gauss(0, 0.04); lat *= 1 + rng.gauss(0, 0.04)
        dets.append(dict(color=color, kind='ball', x=CAM_X + fwd, y=lat, range=math.hypot(fwd, lat),
                         clipped=abs(b) > CAM_FOV / 2 - 0.08))
    for bx_ in lane['boxes']:
        fwd, lat = proj(bx_['x'], bx_['y'])
        if 0.4 < fwd < 6 and abs(math.atan2(lat, fwd)) < CAM_FOV / 2 - 0.1:
            dets.append(dict(color=bx_['color'], kind='box', x=CAM_X + fwd, y=lat,
                             range=math.hypot(fwd, lat), clipped=False))
    return dets


def run_lap(lane, seed=1, verbose=True):
    rng = random.Random(seed)
    ctl = Controller(lane)
    x, y, th = lane['spawn']
    v = w = 0.0
    t, dt = 0.0, 0.05
    collisions = 0
    min_clear = 9
    caps = []
    walls = (0.2, 59.8, 0.2, 29.8)
    while t < 600:
        dets = emulate_dets(lane, (x, y, th), rng)
        vc, wc, info = ctl.step((x, y, th), dets, None, t)
        if info['trigger']:
            caps.append((round(t, 1), info['trigger'], round(x, 2), round(y, 2)))
        if ctl.state == 'DONE':
            break
        # aktuator: lag orde-1 + batas akselerasi
        v += max(-2 * dt, min(2 * dt, vc - v)); w += max(-6 * dt, min(6 * dt, wc - w))
        x += v * math.cos(th) * dt; y += v * math.sin(th) * dt; th = wrap(th + w * dt)
        t += dt
        for _, bx, by in lane['balls']:
            d = math.hypot(x - bx, y - by) - BALL_R - 0.22
            min_clear = min(min_clear, d)
            if d < 0:
                collisions += 1
        if not (walls[0] < x < walls[1] and walls[2] < y < walls[3]):
            collisions += 1
    ok = ctl.state == 'DONE'
    if verbose:
        print('  selesai: %s  waktu: %.0f s  tabrakan(tick): %d  clearance min ke bola: %.2f m' % (ok, t, collisions, min_clear))
        print('  capture:', caps)
        print('  posisi akhir: (%.2f, %.2f)' % (x, y))
    return ok, collisions, caps


def synthetic_vision_test(lane):
    import numpy as np
    import cv2
    from asv_sim.vision_core import detect
    W, H = 640, 480
    f = (W / 2) / math.tan(CAM_FOV / 2)
    cx, cy = W / 2, H / 2
    p = CAM_PITCH
    # robot di titik foto box biru, menghadap timur; lalu di titik gate
    def project(wx, wy, wz, pose):
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        dx, dy = wx - x, wy - y
        X = c * dx + s * dy - CAM_X
        Y = -s * dx + c * dy
        Z = wz - CAM_H
        d = X * math.cos(p) - Z * math.sin(p)
        up = X * math.sin(p) + Z * math.cos(p)
        if d <= 0.05:
            return None
        return cx - f * Y / d, cy - f * up / d, d

    def render(pose):
        img = np.zeros((H, W, 3), np.uint8)
        hr = int(cy - f * math.tan(p))
        img[:hr] = (184, 209, 237)
        img[hr:] = (30, 105, 105)
        items = []
        for color, bx, by in lane['balls']:
            pr = project(bx, by, BALL_R, pose)
            if pr and 0 < pr[0] < W:
                items.append((pr[2], 'ball', color, bx, by, pr))
        for b in lane['boxes']:
            items.append((0, 'box', b['color'], b['x'], b['y'], None))
        RGB = {'red': (230, 15, 15), 'green': (15, 200, 25), 'blue': (0, 50, 240)}
        for _, kind, color, bx, by, pr in sorted(items, key=lambda i: -i[0]):
            if kind == 'ball':
                u, v, d = pr
                cv2.circle(img, (int(u), int(v)), max(1, int(round(f * BALL_R / d))), RGB[color], -1)
            else:
                bb = next(b for b in lane['boxes'] if b['color'] == color)
                pts = []
                for sx in (-1, 1):
                    for sy in (-1, 1):
                        for z in (0.0, 0.12):
                            q = project(bb['x'] + sx * bb['sx'] / 2, bb['y'] + sy * bb['sy'] / 2, z, pose)
                            if q:
                                pts.append((int(q[0]), int(q[1])))
                if len(pts) >= 4:
                    cv2.fillConvexPoly(img, cv2.convexHull(np.array(pts)), RGB[color])
        return img

    cap = lane['captures'][0]
    cases = [('blue box capture pt', (cap['pt'][0], cap['pt'][1], cap['yaw'])),
             ('green box capture pt', (lane['captures'][1]['pt'][0], lane['captures'][1]['pt'][1], lane['captures'][1]['yaw'])),
             ('gate atas', (21.0 if lane['green_side'] == 'right' else 39.0, 23.1,
                            math.pi if lane['green_side'] == 'right' else 0.0)),
             ('slalom kanan', (lane['ctrl'][2][0], lane['ctrl'][2][1], math.pi / 2))]
    for name, pose in cases:
        img = render(pose)
        dets, _ = detect(img, fov=CAM_FOV, pitch=CAM_PITCH, cam_h=CAM_H, cam_x=CAM_X)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        print('  [%s] pose=(%.1f,%.1f,%.0f deg) -> %d deteksi' % (name, pose[0], pose[1], math.degrees(pose[2]), len(dets)))
        for d in sorted(dets, key=lambda d: d['range'])[:5]:
            # kebenaran: cari objek terdekat dalam frame robot
            best = None
            objs = [(k, bx, by, col) for col, bx, by in lane['balls'] for k in ['ball'] if True]
            objs = [('ball', bx, by, col) for col, bx, by in lane['balls']] + \
                   [('box', b['x'], b['y'], b['color']) for b in lane['boxes']]
            for k, bx, by, col in objs:
                if k != d['kind'] or col != d['color']:
                    continue
                dx, dy = bx - pose[0], by - pose[1]
                gx, gy = c * dx + s * dy, -s * dx + c * dy
                e = math.hypot(gx - d['x'], gy - d['y'])
                if best is None or e < best[0]:
                    best = (e, gx, gy)
            print('     %-5s %-5s est=(%.2f,%.2f)  benar~(%.2f,%.2f)  err=%.2f m' %
                  (d['color'], d['kind'], d['x'], d['y'], best[1], best[2], best[0]) if best else
                  '     %s %s est=(%.2f,%.2f)' % (d['color'], d['kind'], d['x'], d['y']))
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'synthetic_view.png')
    cv2.imwrite(out, cv2.cvtColor(render((lane['captures'][0]['pt'][0], lane['captures'][0]['pt'][1], 0.0)), cv2.COLOR_RGB2BGR))


if __name__ == '__main__':
    name = sys.argv[1] if len(sys.argv) > 1 else 'a'
    lane = get_lane(name)
    print('== Lane %s ==' % name.upper())
    check_path(lane)
    print('-- satu putaran kinematik (deteksi tiruan, noise 4%) --')
    for seed in (1, 2, 3):
        run_lap(lane, seed)
    print('-- vision_core pada gambar sintetis --')
    synthetic_vision_test(lane)
