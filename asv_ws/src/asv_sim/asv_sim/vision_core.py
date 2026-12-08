"""Deteksi warna (bola merah/hijau, box hijau/biru) dari gambar kamera. Murni numpy + OpenCV."""
import math
import cv2
import numpy as np

# OpenCV HSV: H 0..179, S/V 0..255
HSV_RANGES = {
    'red':   [((0, 120, 70), (8, 255, 255)), ((172, 120, 70), (179, 255, 255))],
    'green': [((40, 110, 60), (85, 255, 255))],
    'blue':  [((106, 150, 60), (128, 255, 255))],
}
DRAW_RGB = {'red': (255, 70, 70), 'green': (70, 255, 70), 'blue': (90, 150, 255)}
BALL_DIAM = {'red': 0.5, 'green': 0.5, 'blue': 0.24}
BALL_CENTER_H = {'red': 0.25, 'green': 0.25, 'blue': 0.12}


def detect(rgb, fov=1.4, pitch=0.15, cam_h=0.30, cam_x=0.17, min_area=30):
    """Return (dets, horizon_row). dets: list dict(color, kind ball|box, x, y, range, bbox, clipped).

    x,y di frame base_link (x depan, y kiri +).
    Pembeda bola vs box: bola menjulang di atas garis horizon kamera (puncaknya lebih tinggi dari
    kamera), sedangkan box rendah (seluruhnya di bawah horizon).
    """
    h, w = rgb.shape[:2]
    f = (w / 2.0) / math.tan(fov / 2.0)
    cx, cy = w / 2.0, h / 2.0
    hr = cy - f * math.tan(pitch)           # baris horizon di gambar
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    kernel = np.ones((3, 3), np.uint8)
    dets = []
    for color, ranges in HSV_RANGES.items():
        mask = np.zeros((h, w), np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = cv2.contourArea(c)
            if area < min_area:
                continue
            bx, by, bw, bh = cv2.boundingRect(c)
            u = bx + bw / 2.0
            clipped = bx <= 0 or bx + bw >= w
            if by < hr - 1.0:                              # menjulang di atas horizon -> bola
                kind = 'ball'
                d = f * BALL_DIAM[color] / max(bw, 1)      # kedalaman sepanjang sumbu optik
                dz = cam_h - BALL_CENTER_H[color]
                X = (d - dz * math.sin(pitch)) / math.cos(pitch)
            elif color in ('green', 'blue') and bw >= 6:   # rendah di bawah horizon -> box
                kind = 'box'
                ang = math.atan((by + bh - cy) / f) + pitch
                if ang <= 0.03:
                    continue
                X = cam_h / math.tan(ang)                  # jarak ke sisi depan box (bidang lantai)
                d = X * math.cos(pitch) + cam_h * math.sin(pitch)
            else:
                continue
            y = -(u - cx) / f * d
            x = cam_x + X
            dets.append(dict(color=color, kind=kind, x=float(x), y=float(y),
                             range=float(math.hypot(x, y)), bbox=[int(bx), int(by), int(bw), int(bh)],
                             area=float(area), clipped=bool(clipped)))
    return dets, hr


def annotate(rgb, dets, horizon, title=''):
    out = rgb.copy()
    h, w = out.shape[:2]
    cv2.line(out, (0, int(horizon)), (w, int(horizon)), (200, 200, 200), 1, cv2.LINE_AA)
    for d in dets:
        bx, by, bw, bh = d['bbox']
        col = DRAW_RGB[d['color']]
        cv2.rectangle(out, (bx, by), (bx + bw, by + bh), col, 2)
        label = '%s %s %.1fm' % (d['color'].upper(), 'BOX' if d['kind'] == 'box' else 'BALL', d['range'])
        cv2.putText(out, label, (bx, max(38, by - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    n_r = sum(1 for d in dets if d['kind'] == 'ball' and d['color'] == 'red')
    n_g = sum(1 for d in dets if d['kind'] == 'ball' and d['color'] == 'green')
    n_b = sum(1 for d in dets if d['kind'] == 'box')
    cv2.rectangle(out, (0, 0), (w, 24), (0, 0, 0), -1)
    cv2.putText(out, '%s  red:%d green:%d box:%d' % (title, n_r, n_g, n_b), (6, 17),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return out


def banner(rgb, text, ok=True):
    out = rgb.copy()
    h, w = out.shape[:2]
    col = (40, 200, 60) if ok else (220, 50, 50)
    cv2.rectangle(out, (0, h - 34), (w, h), col, -1)
    cv2.putText(out, text, (8, h - 11), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.rectangle(out, (0, 0), (w - 1, h - 1), col, 4)
    return out
