"""Logika navigasi murni Python (tanpa ROS) supaya bisa dites offline.

Global : pure-pursuit di sepanjang centerline lintasan (pose dari ground-truth sim).
Lokal  : deteksi kamera (bola merah/hijau) -> centering di tengah gate + menjaga bola
         di sisi yang benar (hijau kanan / merah kiri untuk lane A, kebalikannya lane B).
Aksi   : di titik foto, robot berhenti, mengarahkan kamera ke box (pakai deteksi), lalu capture.
"""
import math
from .field import catmull_rom, wrap


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Controller:
    MARGIN = 0.65  # jarak lateral minimum pusat robot ke pusat bola

    def __init__(self, lane, v_nom=0.55, lookahead=0.75):
        self.lane = lane
        self.v_nom = v_nom
        self.L = lookahead
        self.path = catmull_rom(lane['ctrl'], 0.1)
        self.n = len(self.path)
        self.sgn_green = -1.0 if lane['green_side'] == 'right' else 1.0   # tanda y bola hijau di frame robot
        self.caps = []
        for c in lane['captures']:
            idx = min(range(self.n), key=lambda i: math.dist(self.path[i], c['pt']))
            self.caps.append(dict(c, idx=idx))
        self.next_cap = 0
        self.idx = 0
        self.state = 'FOLLOW'
        self.t_state = 0.0
        self.ok_since = None

    # ------------------------------------------------------------------
    def _update_idx(self, x, y):
        hi = min(self.n - 1, self.idx + 60)
        self.idx = min(range(self.idx, hi + 1),
                       key=lambda i: (self.path[i][0] - x) ** 2 + (self.path[i][1] - y) ** 2)

    def _find_gate(self, balls):
        reds = [b for b in balls if b['color'] == 'red']
        greens = [b for b in balls if b['color'] == 'green']
        best = None
        for g in greens:
            for r in reds:
                sep = math.hypot(r['x'] - g['x'], r['y'] - g['y'])
                if not (1.3 <= sep <= 2.5):
                    continue
                if (g['y'] - r['y']) * self.sgn_green <= 0:      # hijau harus di sisi yang benar
                    continue
                c = ((r['x'] + g['x']) / 2.0, (r['y'] + g['y']) / 2.0)
                if abs(c[1]) > 0.9:          # gate harus kira-kira di depan; tolak pasangan yang jauh ke samping
                    continue
                if best is None or c[0] < best[0]:
                    best = c
        return best

    def _avoid(self, balls):
        adj = 0.0
        for b in balls:
            if b['x'] > 3.0:
                continue
            want_right = (b['color'] == 'green') == (self.sgn_green < 0)
            if want_right:
                viol = b['y'] + self.MARGIN          # >0: bola terlalu ke kiri/tengah -> belok kiri
                if viol > 0:
                    adj += math.atan2(viol, max(b['x'], 0.5))
            else:
                viol = self.MARGIN - b['y']          # >0: bola terlalu ke kanan/tengah -> belok kanan
                if viol > 0:
                    adj -= math.atan2(viol, max(b['x'], 0.5))
        return clamp(0.9 * adj, -0.8, 0.8)

    # ------------------------------------------------------------------
    def step(self, pose, dets, front_min, now):
        """pose=(x,y,yaw) di frame map. dets: list deteksi (frame robot). Return (v, w, info)."""
        x, y, th = pose
        info = dict(state=self.state, trigger=None, gate=None, look=None, idx=self.idx, n=self.n,
                    box_seen=False)
        if self.state == 'DONE':
            return 0.0, 0.0, info
        self._update_idx(x, y)
        info['idx'] = self.idx

        if self.state == 'FOLLOW':
            if self.next_cap < len(self.caps):
                c = self.caps[self.next_cap]
                d = math.dist((x, y), c['pt'])
                if d < 0.4 or (self.idx >= c['idx'] and d < 1.0):
                    self.state = 'ALIGN'
                    self.t_state = now
                    self.ok_since = None
            if self.idx >= self.n - 5 and math.dist((x, y), self.path[-1]) < 0.4:
                self.state = 'DONE'
            info['state'] = self.state
            if self.state == 'DONE':
                return 0.0, 0.0, info

        if self.state == 'ALIGN':
            c = self.caps[self.next_cap]
            boxes = [d for d in dets if d['kind'] == 'box' and d['color'] == c['color']]
            if boxes:
                tgt = min(boxes, key=lambda d: d['range'])
                err = math.atan2(tgt['y'], tgt['x'])          # dari kamera, kiri +
                info['box_seen'] = True
            else:
                err = wrap(c['yaw'] - th)
            if abs(err) < 0.05:
                if self.ok_since is None:
                    self.ok_since = now
                elif now - self.ok_since > 0.6:
                    self.state = 'SHOOT'
                    self.t_state = now
                    info['trigger'] = c['color']
            else:
                self.ok_since = None
            if now - self.t_state > 12.0 and self.state == 'ALIGN':     # timeout: tetap foto
                self.state = 'SHOOT'
                self.t_state = now
                info['trigger'] = c['color']
            info['state'] = self.state
            w = clamp(1.8 * err, -1.0, 1.0)
            if abs(err) >= 0.05 and abs(w) < 0.2:
                w = math.copysign(0.2, err)
            if abs(err) < 0.05:
                w = 0.0
            return 0.0, w, info

        if self.state == 'SHOOT':
            if now - self.t_state > 2.0:
                self.state = 'FOLLOW'
                self.next_cap += 1
            info['state'] = self.state
            return 0.0, 0.0, info

        # ---------------- FOLLOW: pure pursuit + koreksi kamera
        j, acc = self.idx, 0.0
        while j < self.n - 1 and acc < self.L:
            acc += math.dist(self.path[j], self.path[j + 1])
            j += 1
        tx, ty = self.path[j]
        info['look'] = (tx, ty)
        co, si = math.cos(th), math.sin(th)
        rx = co * (tx - x) + si * (ty - y)
        ry = -si * (tx - x) + co * (ty - y)
        a_path = math.atan2(ry, rx)
        alpha = a_path

        balls = [d for d in dets if d['kind'] == 'ball' and d['color'] in ('red', 'green')
                 and not d.get('clipped') and 0.3 < d['x'] < 5.5]
        gate = self._find_gate(balls)
        if gate is not None:
            info['gate'] = gate
            wg = 0.85 * clamp((gate[0] - 0.6) / 1.0, 0.0, 1.0)
            a_gate = clamp(1.5 * math.atan2(gate[1], gate[0]), -1.2, 1.2)   # gain >1: koreksi lateral lebih cepat
            alpha = (1 - wg) * a_path + wg * a_gate
        alpha += self._avoid(balls)
        alpha = clamp(alpha, -1.5, 1.5)

        v = self.v_nom * clamp(1.0 - abs(alpha) / 1.4, 0.2, 1.0)
        if abs(alpha) > 1.1:
            v = 0.05
        if front_min is not None and front_min < 0.6:
            v *= 0.4
        w = clamp(1.8 * alpha, -1.6, 1.6)
        return v, w, info
