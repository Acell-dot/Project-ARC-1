"""Definisi lapangan ARC 60 x 30 m (dua lintasan 30 x 30).

Sumber data tunggal: dipakai oleh generator world, RViz markers, dan navigator.
Koordinat world: x ke kanan (0..60), y ke atas (0..30), meter.
Lane A = lintasan kiri (berlawanan arah jarum jam), Lane B = cermin (x -> 60 - x).
"""
import math

ARENA_W, ARENA_H = 60.0, 30.0
BALL_R = 0.25      # radius bola obstacle
MARK_R = 0.12      # radius bola biru kecil di dock
ROAD_W = 1.5       # lebar jalur visual
BOX_H = 0.12       # tinggi box target
CAM_X = 0.17       # posisi kamera di depan base_link
CAM_H = 0.30       # tinggi kamera dari lantai
CAM_PITCH = 0.15   # rad, menunduk
CAM_FOV = 1.4      # rad (horizontal)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _lane_a():
    gx = [12.7, 14.5, 16.4, 18.2]
    balls = []
    # gate atas: hijau di y=24.1 (kanan robot), merah di y=22.1 (kiri robot), jarak 2 m
    balls += [('green', x, 24.1) for x in gx]
    balls += [('red', x, 22.1) for x in gx]
    # slalom kiri (robot menghadap selatan -> kanan robot = barat = hijau)
    balls += [('green', 3.7, 18.4), ('red', 5.5, 18.0),
              ('green', 2.3, 15.0), ('red', 4.0, 15.0),
              ('green', 2.1, 11.8), ('red', 3.9, 12.0)]
    # slalom kanan (robot menghadap utara -> kanan robot = timur = hijau)
    balls += [('red', 24.5, 9.7), ('green', 26.3, 9.7),
              ('red', 23.5, 13.0), ('green', 25.2, 13.0),
              ('red', 24.8, 16.1), ('green', 26.5, 15.7)]
    ctrl = [
        (25.65, 2.4),                       # start (dock)
        (25.65, 4.8), (25.5, 7.4),
        (25.4, 9.7),                        # tengah pasangan R1
        (24.35, 13.0),                      # tengah pasangan R2
        (25.65, 15.9),                      # tengah pasangan R3
        (25.9, 18.5), (25.2, 20.7), (23.4, 22.4), (20.8, 23.1),
        (18.2, 23.1), (15.45, 23.1), (12.7, 23.1),   # gate atas (y tengah 23.1)
        (10.0, 23.0), (7.4, 22.0), (5.5, 20.0),
        (4.6, 18.2),                        # tengah pasangan L1
        (3.15, 15.0),                       # L2
        (3.0, 11.9),                        # L3
        (2.95, 9.4), (3.1, 7.5),
        (3.4, 6.3),                         # <- titik foto box BIRU (menghadap timur)
        (3.8, 5.2), (4.6, 4.7), (6.0, 4.5),
        (8.0, 4.5),                         # <- titik foto box HIJAU (menghadap selatan)
        (10.2, 4.0), (12.6, 3.1), (16.0, 2.2), (20.0, 1.8), (23.2, 2.2),
        (24.1, 2.4),                        # finish (di depan bola biru dock)
    ]
    return dict(
        balls=balls,
        marks=[(24.85, 3.2), (24.85, 2.4), (24.85, 1.6)],       # bola biru kecil (dock)
        boxes=[dict(color='blue', x=5.3, y=6.3, sx=0.4, sy=0.6),
               dict(color='green', x=8.0, y=3.0, sx=0.6, sy=0.4)],
        dock=dict(x=25.65, y=2.4, sx=1.7, sy=1.9),
        ctrl=ctrl,
        captures=[dict(name='blue_box', color='blue', pt=(3.4, 6.3), yaw=0.0, box=(5.3, 6.3)),
                  dict(name='green_box', color='green', pt=(8.0, 4.5), yaw=-math.pi / 2, box=(8.0, 3.0))],
        spawn=(25.65, 2.4, math.pi / 2),
        green_side='right',      # bola hijau di sisi kanan arah jalan robot
    )


def _mirror(l):
    m = lambda x: ARENA_W - x
    return dict(
        balls=[(c, m(x), y) for c, x, y in l['balls']],
        marks=[(m(x), y) for x, y in l['marks']],
        boxes=[dict(b, x=m(b['x'])) for b in l['boxes']],
        dock=dict(l['dock'], x=m(l['dock']['x'])),
        ctrl=[(m(x), y) for x, y in l['ctrl']],
        captures=[dict(c, pt=(m(c['pt'][0]), c['pt'][1]), yaw=wrap(math.pi - c['yaw']),
                       box=(m(c['box'][0]), c['box'][1])) for c in l['captures']],
        spawn=(m(l['spawn'][0]), l['spawn'][1], wrap(math.pi - l['spawn'][2])),
        green_side='left',       # cermin geometri => hijau di kiri arah jalan
    )


_A = _lane_a()
_B = _mirror(_A)


def get_lane(name):
    return _A if str(name).lower() == 'a' else _B


# ---------------------------------------------------------------- spline
def _cr_point(p0, p1, p2, p3, t, alpha=0.5):
    def tj(ti, a, b):
        return ti + max(math.dist(a, b), 1e-6) ** alpha
    t0 = 0.0
    t1 = tj(t0, p0, p1)
    t2 = tj(t1, p1, p2)
    t3 = tj(t2, p2, p3)
    tt = t1 + (t2 - t1) * t

    def lerp(a, b, ta, tb):
        w = (tt - ta) / (tb - ta)
        return (a[0] * (1 - w) + b[0] * w, a[1] * (1 - w) + b[1] * w)
    a1 = lerp(p0, p1, t0, t1)
    a2 = lerp(p1, p2, t1, t2)
    a3 = lerp(p2, p3, t2, t3)
    b1 = lerp(a1, a2, t0, t2)
    b2 = lerp(a2, a3, t1, t3)
    return lerp(b1, b2, t1, t2)


def resample(pts, step):
    out = [pts[0]]
    need = step
    for a, b in zip(pts, pts[1:]):
        seg = math.dist(a, b)
        if seg < 1e-9:
            continue
        pos = 0.0
        while seg - pos >= need:
            pos += need
            r = pos / seg
            out.append((a[0] + (b[0] - a[0]) * r, a[1] + (b[1] - a[1]) * r))
            need = step
        need -= (seg - pos)
    if math.dist(out[-1], pts[-1]) > 1e-6:
        out.append(pts[-1])
    return out


def catmull_rom(ctrl, step=0.1, samples=40):
    pts = list(ctrl)
    first = (2 * pts[0][0] - pts[1][0], 2 * pts[0][1] - pts[1][1])
    last = (2 * pts[-1][0] - pts[-2][0], 2 * pts[-1][1] - pts[-2][1])
    P = [first] + pts + [last]
    dense = []
    for i in range(1, len(P) - 2):
        for k in range(samples):
            dense.append(_cr_point(P[i - 1], P[i], P[i + 1], P[i + 2], k / samples))
    dense.append(pts[-1])
    return resample(dense, step)
