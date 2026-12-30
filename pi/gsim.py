"""ジェスチャー: 開発PC で試すための作り物の Depth（床・機体とゴミ箱・人の形）と、判定の試し（開発PC だけ。Pi には要らない）。

uv run --no-project --with numpy python gsim.py test [--quick] [--layout line,near] [--clip come,away] [--seed 1] [--verbose]
  人の立つ所（LAYOUTS）× 腕（右・左）× 動き（CLIPS）の組み合わせを描いて gesture.py の判定に流し、見分けたものを表にする。
  Depth のばらつきは場面ごとに --seed から決める（一部だけ流しても、全部のときと同じになる）。
uv run --no-project --with numpy python gsim.py prep --out <フォルダ>
  catch.py run を sim の機体と流すための floor.json・floor-bg.npy（人のいない背景）・calib.json を書く（カメラの高さ 1.1m・下向き 10°の置き方、家 -0.689,1.826）。
uv run --no-project --with numpy python gsim.py drive
  人がどかない場面で、機体の行き先（gesture.Drive）が止まったままにならないか、人に近づかないか（画は描かない。人の軸・足の点・床のちらつきを直に渡す。数秒）
catch.py run ... --fake-person demo / gesture.py rec --fake-person rec
  筋書きの人を描く作り物のカメラ（PersonCam）。demo は来て・離れて・家での離れて・反応してはいけない動き・去る、を通しで。
  rec は gesture.py の rec_plan の台本どおり。機体は catch.py が教える今の位置に描く（無ければ家）。

描き方: カメラの 2 画素ごとの光線と、床の平面・球（人の体と腕は球を並べ、機体とゴミ箱は球 2 つ）の交わりを出し、元の大きさに広げてから、
Depth のばらつき（04 で測った 0.0068·z²）、2% の抜け、人の縁のにじみ（前と後ろのあいだの距離）を足す。
人は身長 1.70m、腕は肩から指先まで 0.70m（上腕 0.30・前腕と手 0.40）。手の位置を決めて、ひじは 2 本の棒の曲げで出す
（手を上げているときはひじが外・下へ、下ろしているときは後ろへ。力を抜いた腕は、ひじが体の横に付く）。
"""
import argparse
import json
import math
import sys
import threading
import time
import zlib
from pathlib import Path

import numpy as np

import gesture

detect = gesture.import_detect()

FLOOR_04 = [-0.015574, -0.983049, -0.182678, 1.108253]
INTR_04 = dict(width=848, height=480, fx=425.624267578125, fy=425.624267578125, ppx=422.98321533203125, ppy=240.64956665039062)
SCALE = 0.001
HOME = np.array([-0.689, 1.826])  # 04 で缶が入った 4 回の平均（catch.py replay・sim の --place と同じ）
NOISE_A = 0.0068
RIM_H = 0.37


# ================= 描く =================

class Scene:
    def __init__(self, floor=FLOOR_04, intr=INTR_04, rng=None):
        self.intr = intr
        self.geom = detect.Geom(floor[:3], floor[3], intr)
        self.n, self.d = np.asarray(floor[:3], float) / np.linalg.norm(floor[:3]), floor[3]
        H, W = intr['height'], intr['width']
        self.H2, self.W2 = H // 2, W // 2
        v, u = np.mgrid[0:self.H2, 0:self.W2]
        self.fx2, self.fy2 = intr['fx'] / 2, intr['fy'] / 2
        self.px2, self.py2 = (intr['ppx'] - 0.5) / 2, (intr['ppy'] - 0.5) / 2
        rx = (u - self.px2) / self.fx2
        ry = (v - self.py2) / self.fy2
        D = np.stack([rx, ry, np.ones_like(rx)], -1)
        self.dz = 1 / np.linalg.norm(D, axis=-1)  # 単位の向きの z（距離 t → Depth z = t·dz）
        self.D = D * self.dz[..., None]
        den = D @ self.n
        with np.errstate(divide='ignore'):
            zf = -self.d / den
        self.floor_z = np.where((zf > 0) & (zf < 8.0), zf, 0.0)
        self.rng = rng or np.random.default_rng(0)

    def to_cam(self, F):
        return self.geom.R.T @ np.asarray(F, float) + self.geom.foot

    def render(self, spheres, noise=True):
        """spheres: [(床の座標の中心 (3,), 半径)]。戻り値: 元の大きさの Depth（uint16、mm）。"""
        z = self.floor_z.copy()
        for c, r in spheres:
            C = self.to_cam(c)
            if C[2] <= r + 0.05:
                continue
            u = self.fx2 * C[0] / C[2] + self.px2
            v = self.fy2 * C[1] / C[2] + self.py2
            rp = r * self.fx2 / (C[2] - r) + 2
            u0, u1 = int(max(0, u - rp)), int(min(self.W2, u + rp + 1))
            v0, v1 = int(max(0, v - rp)), int(min(self.H2, v + rp + 1))
            if u0 >= u1 or v0 >= v1:
                continue
            Dw = self.D[v0:v1, u0:u1]
            b = Dw @ C
            h = b * b - (C @ C - r * r)
            hit = h > 0
            t = b - np.sqrt(np.where(hit, h, 0))
            zz = t * self.dz[v0:v1, u0:u1]
            sub = z[v0:v1, u0:u1]
            m = hit & (zz > 0) & ((sub == 0) | (zz < sub))
            sub[m] = zz[m]
        if noise:
            # 人の縁のにじみ: となりと 0.2m 以上違う所の 4 割を、あいだの距離にする
            dzx = np.abs(np.diff(z, axis=1))
            e = np.zeros_like(z, bool)
            e[:, 1:] |= dzx > 0.2
            e &= self.rng.random(z.shape) < 0.4
            left = np.roll(z, 1, axis=1)
            w = self.rng.random(z.shape)
            z = np.where(e & (left > 0) & (z > 0), w * z + (1 - w) * left, z)
        full = np.repeat(np.repeat(z, 2, axis=0), 2, axis=1)
        if noise:
            full = full + self.rng.normal(0, 1, full.shape) * NOISE_A * full * full
            full[self.rng.random(full.shape) < 0.02] = 0
        return np.clip(full / SCALE, 0, 65535).astype(np.uint16)


def chain(a, b, r, k=0.7):
    """a から b への棒を、半径 r の球の並びにする（間隔 k·r）。"""
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(1, int(np.linalg.norm(b - a) / (k * r)))
    return [(a + (b - a) * (i / n), r) for i in range(n + 1)]


def robot_spheres(p):
    """機体とゴミ箱（縁 0.37m、太さ 0.3m ほど）。"""
    return [(np.array([p[0], p[1], 0.15]), 0.15), (np.array([p[0], p[1], 0.22]), 0.15)]


# ================= 人 =================

L_UP, L_LOW = 0.30, 0.40


def ik(S, T, pole):
    """肩 S から手 T へ、上腕 L_UP・前腕 L_LOW の 2 本で。ひじは pole の向きへ曲げる。戻り値: ひじ、手（届かなければ伸ばした先）。"""
    v = T - S
    dist = float(np.linalg.norm(v))
    u = v / max(dist, 1e-6)
    dist = min(max(dist, 0.12), L_UP + L_LOW - 1e-4)
    T = S + u * dist
    a = (L_UP ** 2 - L_LOW ** 2 + dist ** 2) / (2 * dist)
    h = math.sqrt(max(L_UP ** 2 - a * a, 0.0))
    p = pole - (pole @ u) * u
    p = p / max(np.linalg.norm(p), 1e-6)
    return S + u * a + p * h, T


def smooth(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


class Person:
    """床の上の人。pos (r, f)、yaw（前の向き。r 軸から左回り rad）。腕は 'R'・'L' ごとに手の位置の決め方を持つ。"""

    def __init__(self, pos, yaw, H=1.70):
        self.pos, self.yaw, self.k = np.asarray(pos, float), float(yaw), H / 1.70

    def basis(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([c, s, 0.0]), np.array([-s, c, 0.0]), np.array([0.0, 0.0, 1.0])

    def world(self, x, y, z):
        fw, lf, up = self.basis()
        return np.array([self.pos[0], self.pos[1], 0.0]) + fw * x + lf * y + up * z

    def shoulder(self, side):
        s = 1 if side == 'L' else -1
        return self.world(0.0, 0.19 * s * self.k, 1.42 * self.k)

    def local_dir(self, az, el):
        fw, lf, up = self.basis()
        return (fw * math.cos(az) + lf * math.sin(az)) * math.cos(el) + up * math.sin(el)

    def bin_dir(self, side, bin_xy):
        """肩からゴミ箱の縁の真ん中への向きを、体の向きからの (az, el) で。"""
        S = self.shoulder(side)
        v = np.array([bin_xy[0], bin_xy[1], RIM_H]) - S
        fw, lf, up = self.basis()
        az = math.atan2(v @ lf, v @ fw)
        el = math.atan2(v[2], math.hypot(v @ fw, v @ lf))
        return az, el

    def hand(self, side, spec, bin_xy):
        """spec から手の位置（床の座標）。spec: ('rest',) ('chest',) ('pos', x, y, z) ('point', daz°, del°) ('dir', az°, el°)。"""
        s = 1 if side == 'L' else -1
        k = spec[0]
        if k == 'rest':
            return self.world(0.03, 0.23 * s * self.k, 0.80 * self.k)
        if k == 'chest':
            return self.world(0.27, 0.04 * s, 1.22 * self.k)
        if k == 'pos':
            return self.world(spec[1], spec[2] * s, spec[3] * self.k)
        if k == 'to':  # ゴミ箱の向きへ、肩から水平に spec[1] m・床から spec[2] m の高さ（spec[3] は横のずれ m）
            az, _ = self.bin_dir(side, bin_xy)
            S = self.shoulder(side)
            f = self.local_dir(az, 0.0)
            q = S + f * spec[1] + np.array([-f[1], f[0], 0.0]) * (spec[3] if len(spec) > 3 else 0.0)
            return np.array([q[0], q[1], spec[2] * self.k])
        if k == 'bin':  # ゴミ箱の真上 spec[1] m（届かなければ腕を伸ばした先）
            T = np.array([bin_xy[0], bin_xy[1], RIM_H + spec[1]])
            S = self.shoulder(side)
            v = T - S
            n = float(np.linalg.norm(v))
            return T if n <= 0.66 else S + v / n * 0.66
        az, el = self.angles(side, spec, bin_xy)
        return self.shoulder(side) + self.local_dir(az, el) * 0.69

    def angles(self, side, spec, bin_xy):
        s = 1 if side == 'L' else -1
        if spec[0] == 'point':
            az, el = self.bin_dir(side, bin_xy)
            return az + math.radians(spec[1]) * s, el + math.radians(spec[2])
        return math.radians(spec[1]) * s, math.radians(spec[2])

    def spheres(self, hands):
        """hands: {'R': 手の位置, 'L': 手の位置}。"""
        k = self.k
        out = []
        for s in (1, -1):
            out += chain(self.world(0, 0.09 * s, 0.07 * k), self.world(0, 0.09 * s, 0.86 * k), 0.07)
            out += chain(self.world(0, 0.08 * s, 0.92 * k), self.world(0, 0.08 * s, 1.36 * k), 0.11)
        out += chain(self.world(0, 0, 1.45 * k), self.world(0, 0, 1.52 * k), 0.06)
        out.append((self.world(0.01, 0, 1.59 * k), 0.105))
        fw, lf, up = self.basis()
        for side, T in hands.items():
            s = 1 if side == 'L' else -1
            S = self.shoulder(side)
            # ひじの曲げる向き: 手を上げているときは外・下へ。下ろしているときは後ろへ（力を抜いた腕は、ひじが体の横に付く）
            w = smooth((T[2] - 0.85 * k) / (0.25 * k))
            E, T = ik(S, T, -up * 1.0 + lf * s * (0.1 + 0.5 * w) - fw * (0.8 - 0.5 * w))
            out += chain(S, E, 0.05)
            out += chain(E, T, 0.038)
        return out


# ---- 動き（腕ごとの手の決め方の、時刻の並び）----

# 腕の出し入れ: (手の所 a, 出した所 b, 回数, 1 往復の秒, 始める前に止める秒)。所は ('to', 肩からの水平の距離, 高さ, 横のずれ)
# 2026-12-30 の本物の人の、ゴミを入れる動きと しっしっ。どちらにも反応しなくてよい（ゴミを入れているときに帰ってはいけない）
PUMP = {
    'pump': (('to', 0.28, 0.95), ('to', 0.55, 1.05), 3, 0.90, 0.0),
    'pump_low': (('to', 0.32, 0.85), ('to', 0.52, 0.90), 2, 1.30, 0.3),
}


def clip_keys(name, side):
    """戻り値: {'R': [(t, spec)], 'L': [...]}, 長さ、歩く (t0, t1, 進む m) か None。side は動かす腕。"""
    other = 'L' if side == 'R' else 'R'
    rest = [(0.0, ('rest',))]
    K = {other: rest}
    walk = None
    P = ('point', 0, 0)
    if name == 'come':
        K[side] = [(0, ('rest',)), (0.5, P), (1.3, P), (1.65, ('chest',)), (2.1, ('chest',)), (2.7, ('rest',))]
    elif name == 'come_slow':
        K[side] = [(0, ('rest',)), (0.6, P), (1.7, P), (2.4, ('chest',)), (2.8, ('chest',)), (3.4, ('rest',))]
    elif name == 'come_long':
        K[side] = [(0, ('rest',)), (0.5, P), (3.0, P), (3.35, ('chest',)), (3.8, ('chest',)), (4.4, ('rest',))]
    elif name == 'away':  # 外へ払う（角度は外向きが +）
        K[side] = [(0, ('rest',)), (0.5, P), (1.3, P), (1.65, ('point', 70, 5)), (1.9, ('point', 70, 5)), (2.5, ('rest',))]
    elif name == 'away_in':  # 体の前を横切って払う
        K[side] = [(0, ('rest',)), (0.5, P), (1.3, P), (1.65, ('point', -60, 5)), (1.9, ('point', -60, 5)), (2.5, ('rest',))]
    elif name == 'away_up':  # 払いながら手を水平近くまで上げる（すぐ前では、こうなりやすい）
        K[side] = [(0, ('rest',)), (0.5, P), (1.3, P), (1.65, ('point', 70, 35)), (1.9, ('point', 70, 35)), (2.5, ('rest',))]
    elif name == 'away_in_up':  # 手を水平近くまで上げて、体の前を横切って払う
        K[side] = [(0, ('rest',)), (0.5, P), (1.3, P), (1.65, ('point', -70, 50)), (1.9, ('point', -70, 50)), (2.5, ('rest',))]
    elif name == 'drop_out':  # ゴミを入れて、手を外へ引く
        K[side] = [(0, ('rest',)), (0.6, ('bin', 0.25)), (1.4, ('bin', 0.25)), (1.8, ('pos', 0.1, 0.33, 0.85)), (2.3, ('rest',))]
    elif name == 'drop_long':  # ゴミ箱の上で長く持つ
        K[side] = [(0, ('rest',)), (0.6, ('bin', 0.35)), (3.0, ('bin', 0.30)), (3.5, ('rest',))]
    elif name == 'drop':  # ゴミを入れるふり（ゴミ箱の上へ手を出して離し、戻す）
        K[side] = [(0, ('rest',)), (0.6, ('bin', 0.25)), (1.4, ('bin', 0.25)), (2.0, ('rest',))]
    elif name == 'lower':
        K[side] = [(0, ('rest',)), (0.5, P), (1.6, P), (2.2, ('rest',))]
    elif name == 'throw_under':
        K[side] = [(0, ('rest',)), (0.4, ('pos', -0.35, 0.25, 0.72)), (0.65, ('point', 0, 30)), (0.95, ('pos', 0.3, 0.25, 0.85)),
                   (1.4, ('rest',))]
    elif name == 'throw_over':
        K[side] = [(0, ('rest',)), (0.5, ('pos', -0.2, 0.22, 1.75)), (0.75, ('point', 0, 40)), (1.0, ('pos', 0.25, 0.2, 0.9)),
                   (1.5, ('rest',))]
    elif name == 'stretch':  # 両腕を横に広げて止める
        K = {s: [(0, ('rest',)), (0.5, ('dir', 90, 0)), (1.8, ('dir', 90, 0)), (2.4, ('rest',))] for s in ('R', 'L')}
    elif name == 'cross':  # 腕を組む
        K = {s: [(0, ('rest',)), (0.5, ('pos', 0.24, -0.13, 1.18)), (2.0, ('pos', 0.24, -0.13, 1.18)), (2.5, ('rest',))]
             for s in ('R', 'L')}
    elif name == 'wave':  # 手を振る（顔の横）
        ks = [(0, ('rest',)), (0.5, ('pos', 0.1, 0.32, 1.75))]
        for i in range(6):
            ks.append((0.75 + 0.25 * i, ('pos', 0.1, 0.32 + (0.1 if i % 2 else -0.05), 1.75)))
        ks.append((2.6, ('rest',)))
        K[side] = ks
    elif name in PUMP:  # 手を前へ出し、出し入れするのを n 回（a と b のあいだの往復、1 往復 T 秒）
        a, b, n, T, wait = PUMP[name]
        ks = [(0, ('rest',)), (0.45, a), (0.45 + wait, a)]
        t = 0.45 + wait
        for _ in range(n):
            ks += [(t + T * 0.45, b), (t + T, a)]
            t += T
        K[side] = ks + [(t + 0.15, a), (t + 0.7, ('rest',))]
    elif name == 'beckon':  # 指して止め、来て の引き寄せを続けて 2 回（来て と見てほしい。離れて と見てはいけない）
        K[side] = [(0, ('rest',)), (0.5, P), (1.3, P), (1.65, ('chest',)), (2.0, P), (2.35, ('chest',)), (2.7, ('chest',)), (3.3, ('rest',))]
    elif name == 'windup':  # 下手投げの前に、手を 2 回前後に振る
        ks = [(0, ('rest',))]
        for i in range(2):
            ks += [(0.4 + 0.7 * i, ('pos', 0.32, 0.23, 0.90)), (0.75 + 0.7 * i, ('pos', -0.30, 0.25, 0.75))]
        K[side] = ks + [(1.75, ('point', 0, 30)), (2.1, ('pos', 0.3, 0.25, 0.85)), (2.6, ('rest',))]
    elif name == 'shake':  # ゴミ箱の上で、手に付いたゴミを 1 回振って落とす
        K[side] = [(0, ('rest',)), (0.6, ('bin', 0.30)), (0.8, ('bin', 0.20)), (1.0, ('bin', 0.30)), (1.4, ('bin', 0.30)), (2.0, ('rest',))]
    elif name == 'walk':
        ks = []
        for i in range(8):
            ks.append((0.25 * i, ('pos', 0.18 if i % 2 else -0.15, 0.22, 0.82)))
        K = {'R': ks, 'L': [(t, ('pos', -sp[1] + 0.03, 0.22, 0.82)) for t, sp in ks]}
        walk = (0.0, 1.75, 1.0)
    elif name == 'stand':
        K = {'R': rest, 'L': rest}
    else:
        raise ValueError(name)
    end = max(k[-1][0] for k in K.values())
    return K, end, walk


def hand_at(person, side, keys, t, bin_xy):
    if t <= keys[0][0]:
        return person.hand(side, keys[0][1], bin_xy)
    for (t0, s0), (t1, s1) in zip(keys, keys[1:]):
        if t <= t1:
            x = smooth((t - t0) / max(t1 - t0, 1e-6))
            if s0[0] in ('point', 'dir') and s1[0] in ('point', 'dir'):  # 腕を伸ばしたまま向きを変える
                a0 = person.angles(side, s0, bin_xy)
                a1 = person.angles(side, s1, bin_xy)
                az = a0[0] + gesture.wrap(a1[0] - a0[0]) * x
                el = a0[1] + (a1[1] - a0[1]) * x
                return person.shoulder(side) + person.local_dir(az, el) * 0.69
            return person.hand(side, s0, bin_xy) * (1 - x) + person.hand(side, s1, bin_xy) * x
    return person.hand(side, keys[-1][1], bin_xy)


class Actor:
    """筋書き: 時刻の並びで、立つ所・向き・動きを決める。steps: [(t0, 'move', 先 (r, f), 秒) | (t0, 'clip', 名前, 腕) | (t0, 'face', 'bin'|角度)]"""

    def __init__(self, pos, face='bin', steps=(), H=1.70):
        self.p0 = np.asarray(pos, float)
        self.face0 = face
        self.steps = sorted(steps, key=lambda s: s[0])
        self.H = H

    def state(self, t, bin_xy):
        pos, face = self.p0.copy(), self.face0
        clip = None
        for s in self.steps:
            if s[0] > t:
                break
            if s[1] == 'move':
                q = np.asarray(s[2], float)
                x = min(1.0, (t - s[0]) / s[3])
                pos = pos + (q - pos) * x
            elif s[1] == 'face':
                face = s[2]
            elif s[1] == 'clip':
                clip = (s[0], s[2], s[3])
        yaw = self.yaw_of(pos, face, bin_xy)
        p = Person(pos, yaw, self.H)
        hands = {sd: p.hand(sd, ('rest',), bin_xy) for sd in ('R', 'L')}
        if clip is not None:
            K, end, walk = clip_keys(clip[1], clip[2])
            tc = t - clip[0]
            if tc <= end:
                for sd, ks in K.items():
                    hands[sd] = hand_at(p, sd, ks, tc, bin_xy)
        return p, hands

    @staticmethod
    def yaw_of(pos, face, bin_xy):
        if face == 'bin':
            return math.atan2(bin_xy[1] - pos[1], bin_xy[0] - pos[0])
        if face == 'cam':
            return math.atan2(-pos[1], -pos[0])
        return math.radians(face)


# ================= 判定の試し =================

LAYOUTS = {
    # 名前: (家からのずれ (r, f), 向き, 説明)
    'line': ((1.5, 0.0), 'bin', '投げる線（家から 1.5m）でゴミ箱を向く。カメラから見て横向き'),
    'near': ((0.9, 0.0), 'bin', '家から 0.9m でゴミ箱を向く'),
    'front': ((0.70, 0.0), 'bin', 'ゴミ箱の 0.70m 前（来て で呼んだあと。ここから 離れて）'),
    'beside': ((0.9, 0.0), 'cam', '家から 0.9m で、カメラのほうを向く（ゴミ箱は体の横）'),
    'diag': ((0.9, 0.9), 'bin', 'ゴミ箱の斜め奥 1.3m でゴミ箱を向く'),
    'far': ((1.2, 1.3), 'bin', 'カメラから 3.2m でゴミ箱を向く'),
    'behind': ((0.0, 1.0), 'bin', 'ゴミ箱の奥 1.0m で、ゴミ箱（カメラのほう）を向く'),
    'at_line': ((0.50, 0.0), 'bin', '来て で呼んだあと: ゴミ箱の 0.50m 前（投げる線の側）'),
    'at_opp': ((-0.50, 0.0), 'bin', '同じ、反対側'),
    'at_back': ((0.0, 0.50), 'bin', '同じ、奥'),
    'at_diag': ((0.35, 0.35), 'bin', '同じ、斜め奥'),
    'at_close': ((0.32, 0.32), 'bin', 'ゴミを入れるときに自分から寄った所（0.45m）'),
    'hidden': ((0.0, -0.55), 'bin', 'カメラとゴミ箱のあいだで、カメラに背を向けて指す（見えなくてよい）'),
}
CLIPS = ['come', 'come_slow', 'come_long', 'beckon', 'away', 'away_up', 'away_in', 'away_in_up', 'lower', 'drop', 'drop_out', 'drop_long', *PUMP, 'shake', 'throw_under', 'throw_over', 'windup', 'stretch', 'cross',
         'wave', 'walk']
WANT = dict(come='come', come_slow='come', come_long='come', beckon='come')
SWEEPS = ('away', 'away_up', 'away_in', 'away_in_up')  # 大きく払う: ゴミ箱のすぐ前（gesture.NEAR_AWAY より近い）だけ 離れて。離れた所では何もしない


def run_case(scene, people_fn, layout, side, clip, rng, hz=15.0, log=None):
    off, face, _ = LAYOUTS[layout]
    pos = HOME + np.array(off)
    steps = [(1.0, 'clip', clip, side)]
    K, end, walk = clip_keys(clip, side)
    if walk:
        yaw = Actor.yaw_of(pos, face, HOME)
        q = pos + np.array([math.cos(yaw), math.sin(yaw)]) * walk[2]
        steps.append((1.0 + walk[0], 'move', q, walk[1] - walk[0]))
    act = Actor(pos, face, steps)
    gs = gesture.Gestures(log)
    got = []
    n_people = []
    for i in range(int((1.0 + end + 1.5) * hz)):
        t = i / hz
        p, hands = act.state(t, HOME)
        frame = scene.render(robot_spheres(HOME) + p.spheres(hands))
        ppl = people_fn(frame)
        n_people.append(len(ppl))
        got += [e['kind'] for e in gs.update(t, ppl, HOME) if (e['kind'] == 'away' if layout.startswith('at') else e['kind'] == 'come' or e['d'] < gesture.NEAR_AWAY)]
    return got, max(n_people), min(n_people[:int(hz)])


def cmd_test(a):
    rng = np.random.default_rng(a.seed)
    scene = Scene(rng=rng)
    bg = scene.render(robot_spheres(HOME), noise=False)
    pp = gesture.People(scene.geom, SCALE, (INTR_04['height'], INTR_04['width']), bg, gesture.STRIDE)
    layouts = list(LAYOUTS) if not a.layout else a.layout.split(',')
    clips = CLIPS if not a.clip else a.clip.split(',')
    sides = ['R', 'L'] if not a.quick else ['R']
    print('人の立つ所: ' + '、'.join(f'{k}（{v[2]}）' for k, v in LAYOUTS.items() if k in layouts))
    print('動き: ' + ' '.join(clips) + '（来て は離れた所だけ、大きく払うのは 0.8m より近い所だけ見分ければ ○。ほかは何も見分けなければ ○）')
    print(f"{'立つ所':8s}{'腕':3s} " + ' '.join(f'{c:>11s}' for c in clips))
    tot = dict(ok=0, n=0)
    per = {}
    t0 = time.perf_counter()
    for lay in layouts:
        for sd in sides:
            cells = []
            for c in clips:
                log = [] if a.verbose else None
                rng = np.random.default_rng([a.seed, zlib.crc32(f'{lay}/{sd}/{c}'.encode())])  # 場面ごとに決める（一部だけ流しても同じ）
                scene.rng = rng
                got, npmax, np0 = run_case(scene, pp, lay, sd, c, rng, log=log)
                want = 'away' if c in SWEEPS and math.hypot(*LAYOUTS[lay][0]) < gesture.NEAR_AWAY else WANT.get(c)
                if lay.startswith('at') and want == 'come':  # もう目の前なので、来て は見ない
                    want = None
                ok = bool(got) if want == 'away' and lay.startswith('at') else got == ([want] if want else [])
                if lay != 'hidden':
                    tot['n'] += 1
                    tot['ok'] += ok
                    per.setdefault(c, [0, 0])
                    per[c][0] += ok
                    per[c][1] += 1
                s = ('○' if ok else '×') + (','.join(x[:4] for x in got) if got else '-')
                if np0 != 1:
                    s += f'(人{np0})'
                cells.append(f'{s:>11s}')
                if a.verbose and log:
                    for x in log:
                        print('   ', lay, sd, c, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in x.items()})
            print(f'{lay:8s}{sd:3s} ' + ' '.join(cells), flush=True)
    print(f'hidden を除いて {tot["ok"]} / {tot["n"]} が思ったとおり（{time.perf_counter() - t0:.0f} 秒）')
    print('動きごと: ' + '、'.join(f'{c} {v[0]}/{v[1]}' for c, v in per.items()))
    print(f'人を取り出す 1 回: {pp.ms:.1f}ms（最後の 1 回。開発PC）')
    return 0 if tot['ok'] == tot['n'] else 1


def drive_case(name, people, gestures, seed=0, sec=45.0, flick=0.3):
    """people(t, 機体の所) → [(id, 軸)]。gestures: [(時刻, 種類, 人の id)]。戻り値: 0.1 秒ごとの (時刻, 状態, 所, 受けられるか, いちばん近い人)。"""
    from types import SimpleNamespace as NS

    import rim
    rng = np.random.default_rng(seed)
    cal = rim.Calib.from_place(HOME[0], HOME[1], 90.0)
    scene, H = Scene(), HOME
    o = cal.to_odo(H)

    class Link:
        st, goal = NS(x=float(o[0]), y=float(o[1])), np.array(o, float)

        def armed(self):
            return True

        def set_target(self, kind, x, y, lv, *_):
            self.goal = np.array([x, y], float)

    link, evs = Link(), []
    pp = NS(static=np.zeros((0, 2), np.float32), static_h=np.zeros(0, np.float32), low=np.zeros((0, 2), np.float32))
    ui = NS(do=lambda *a: None, result=lambda *a, **k: None)
    d = gesture.Drive(link, cal, scene.geom, scene.intr, pp, ui, lambda n, **k: evs.append((n, k)))
    out, todo, t = [], sorted(gestures), 0.0
    while t < sec:
        t += 1 / 15
        g = link.goal - (link.st.x, link.st.y)
        n = float(np.hypot(*g))
        g = g * min(1.0, 300.0 / 15 / n) if n > 1e-6 else g
        link.st = NS(x=link.st.x + g[0], y=link.st.y + g[1])
        rb = cal.to_floor((link.st.x, link.st.y))
        ps = [(i, np.asarray(c, float)) for i, c in people(t, rb)]
        low = [c + rng.normal(0, 0.04, (12, 2)) + (dx, 0) for _, c in ps for dx in (-0.1, 0.1)]  # 足
        if rng.random() < flick:  # 物が無いのに、1 枚だけ床の点がまとまって出る（2026-12-28 の記録）
            low.append(H + rng.uniform(-0.3, 0.3, 2) + rng.normal(0, 0.06, (20, 2)))
        pp.low = np.vstack(low).astype(np.float32) if low else np.zeros((0, 2), np.float32)
        tr = [NS(id=i, p=dict(axis=c)) for i, c in ps]
        ev = []
        while todo and todo[0][0] <= t:
            _, kind, i = todo.pop(0)
            c = dict(ps)[i]
            ev.append(dict(kind=kind, id=i, axis=c, d=float(np.linalg.norm(c - rb))))
        d.step(t, tr, ev, d.state == 'off')
        out.append((t, d.state, rb, d.state == 'off' or getattr(d, 'open', False), min((float(np.linalg.norm(c - rb)) for _, c in ps), default=9.0)))
    return d, out, evs


def cmd_drive(a):
    H, ok = HOME, True
    side = H + (0.05, -0.55)  # 家のゴミ箱の、カメラ側のすぐ前
    follow = lambda t, rb: rb + (0.0, -0.75)  # noqa: E731  いつも機体のそばにいる人
    cases = [
        # 名前, 人, 身ぶり, 家へ戻るはずか
        ('床のちらつきだけ（人は去った）', lambda t, rb: [(1, side if t < 3 else (9, 9))], [(1.0, 'away', 1)], True),
        ('払った人が、家の前にずっといる', lambda t, rb: [(1, side)], [(1.0, 'away', 1)], True),
        ('よけた先で、横の人が払う（2026-12-30）', lambda t, rb: [(1, side if t < 5 else H + (-0.40, 0.70))], [(1.0, 'away', 1), (8.0, 'away', 1)], True),
        ('家へのまっすぐな道に、人が立ち続ける', lambda t, rb: [(1, side), (2, H + (0.0, 0.36) if t > 4 else (9, 9))], [(1.0, 'away', 1)], None),
        ('家の所に、人が立ち続ける', lambda t, rb: [(1, side if t < 4 else H)], [(1.0, 'away', 1)], False),
        ('家の所の人が、もう 1 回払う', lambda t, rb: [(1, side if t < 4 else H + (0, 0.1))], [(1.0, 'away', 1), (14.0, 'away', 1)], False),
        ('まわりに人が 4 人いて、動かない', lambda t, rb: [(1, side), (2, H + (0.75, 0.6)), (3, H + (-0.7, 0.7)), (4, H + (0.9, -0.3))], [(1.0, 'away', 1)], True),
        ('呼んだ人が、目の前にずっといる', lambda t, rb: [(1, H + (1.4, 0.1))], [(1.0, 'come', 1)], True),
    ]
    for name, people, ges, back in cases:
        for seed in range(3):
            d, out, evs = drive_case(name, people, ges, seed)
            moved = any(o[1] != 'off' for o in out)
            idle = max_run([not o[3] for o in out]) / 15
            t_off = next((o[0] for o in reversed(out) if o[1] != 'off'), 0.0)
            near = min((o[4] for k, o in enumerate(out[1:], 1) if np.linalg.norm(o[2] - out[k - 1][2]) > 0.005 and o[4] < out[k - 1][4] - 1e-4), default=9.0)  # 人へ近づきながら動いたとき
            home = out[-1][1] == 'off'
            good = moved and idle < 25.0 and near > 0.35 and (back is None or home == back)
            ok &= good
            print('○' if good else '×', f'{name} {seed}: 受けられない時間の続き {idle:.1f} 秒、' + (f'家に戻ったのは {t_off:.1f} 秒' if home else f'戻らず（{out[-1][1]}）')
                  + f'、近づいた所 {near:.2f}m、' + ' '.join(f"{k['state']}({k['why']})" for n, k in evs if n == 'g_state'))
    return 0 if ok else 1


def max_run(xs):
    best = n = 0
    for x in xs:
        n = n + 1 if x else 0
        best = max(best, n)
    return best


def cmd_prep(a):
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    scene = Scene()
    bg = scene.render(robot_spheres(HOME), noise=False)
    (out / 'floor.json').write_text(json.dumps(dict(n=FLOOR_04[:3], d=FLOOR_04[3], intr=INTR_04, scale=SCALE, note='gsim'),
                                               indent=1), encoding='utf-8')
    np.save(gesture.bg_path(out / 'floor.json'), bg)
    import rim
    rim.Calib.from_place(HOME[0], HOME[1], 90.0).save(out / 'calib.json')
    np.savez_compressed(out / 'calib-ir.npz', bright=np.full((480, 848), 37.0, np.float16), lit=np.full((480, 848), 37.0, np.float16), gain=16.0)  # catch.FakeIr の床の明るさ（spot.py）
    print(f'書いた: {out}/floor.json・floor-bg.npy・calib.json・calib-ir.npz（家 {HOME[0]:+.3f},{HOME[1]:.3f}、前 +f）')
    return 0


# ================= catch.py 用の作り物のカメラ =================

def scenario(name):
    """筋書き。時刻はカメラを開いてから（catch.py run は、開いて 2 秒背景を取ってから機体が始める）。"""
    H = HOME
    line = H + (1.5, 0.0)
    if name == 'demo':
        # 人はカメラから見て横向き（左の腕がカメラ側）。払うのはカメラのほうへ（体の陰へ払うと見えない）
        return Actor(line, 'bin', [
            (6.0, 'clip', 'come', 'R'),  # 来て → 人の前へ
            (17.0, 'clip', 'away_up', 'L'),  # 離れて → 家へ戻る
            (24.0, 'move', H + (0.75, 0.0), 1.5),  # 家のそばへ歩く
            (28.0, 'clip', 'away_in', 'R'),  # 家での離れて（反対の腕で体の前をカメラのほうへ）→ よける
            (34.0, 'move', H + (1.6, 0.0), 1.7),  # 家から 1.6m へ → 5 秒で家へ戻る
            (46.0, 'clip', 'lower', 'R'),  # 指して下ろす（何もしない）
            (50.0, 'clip', 'throw_over', 'R'),  # 投げるふり（何もしない）
            (54.0, 'clip', 'come', 'L'),  # 左の腕で来て
            (64.0, 'move', H + (2.6, 0.0), 1.8),  # 写らない所へ離れる → 5 秒で家へ戻る
        ])
    if name == 'empty':  # だれも写っていない（床を測るとき）
        return Actor(H + (4.6, 0.0), 'bin', [])
    if name == 'near_away':  # 来て → 缶を入れる → その場で離れて（2 回）→ 家のそばで離れて（2 回）
        s = []
        for t in (6.0, 26.0):
            s += [(t, 'clip', 'come', 'R'), (t + 8.0, 'clip', 'drop', 'R'), (t + 12.0, 'clip', 'away_up', 'L')]
        for t in (48.0, 72.0):
            s += [(t, 'move', H + (0.8, 0.0), 1.5), (t + 4.0, 'clip', 'away', 'L'), (t + 11.0, 'move', line, 1.5)]
        return Actor(line, 'bin', s)
    if name in FLY:  # 家のそばで離れて → 機体がよけているあいだに、投げる（fly は PersonCam が描く）
        s = [(3.0, 'move', H + (0.70, 0.0), 1.5), (6.0, 'clip', 'away', 'L')]
        return Actor(line, 'bin', s + [(8.6, 'move', line if name == 'aside_throw' else H + (-0.05, 0.05), 1.0)])
    if name == 'stand':
        return Actor(line, 'bin', [])
    if name == 'rec':
        return rec_actor()
    raise ValueError(name)


# 飛ぶゴミ: 名前 → [(手を離れる時刻, 手の所, 落ちる所（縁の高さ）, 飛ぶ秒)]。aside_throw はよけた所から受けに行く、aside_block は道に人がいるので行かない
FLY = {'aside_throw': [(11.6, (1.2, 0.3, 1.1), (-0.05, 0.25, RIM_H), 0.85)],
       'aside_block': [(11.6, (1.2, 0.5, 1.1), (0.45, 0.15, RIM_H), 0.85)]}


def rec_actor(wait=8.0):
    """gesture.py rec の台本（rec_plan）どおりに動く人。rec はカメラを開いて wait 秒数え、5 秒背景を取ってから始める（そのあいだは写らない所）。
    人はカメラから見て横向きで、左の腕がカメラ側。"""
    H = HOME
    out_of_view = H + (4.6, 0.0)
    plan = gesture.rec_plan()
    # 区切りごとの (動き, 腕)。並びは rec_plan と同じ
    acts = {
        'ゴミ箱の前に立つ': ('move', H + (0.50, 0.0), 'bin'),
        'いつも投げる所に立つ': ('move', H + (1.5, 0.0), 'bin'),
    }
    clips = [('away_up', 'L'), ('away_in_up', 'R'), ('away', 'L'), ('drop', 'R'), ('drop_long', 'R'), ('pump', 'L'), ('cross', 'R'), ('come', 'R'), ('come', 'R'), ('throw_over', 'R'), ('throw_under', 'R')]
    t = wait + 5.0 + 0.4
    steps = []
    ci = 0
    for kind, text, _, sec in plan:
        if kind == 'move':
            _, q, face = acts[text]
            steps += [(t + 0.5, 'face', face), (t + 0.5, 'move', q, 3.0)]
        else:
            c, side = clips[ci]
            steps.append((t + 1.0, 'clip', c, side))
            ci += 1
        t += sec
    assert ci == len(clips), (ci, len(clips))
    return Actor(out_of_view, 'bin', steps)


class PersonCam:
    """筋書きの人と、catch.py が教える機体（bin_fn）を描いて、60fps で渡す（描くのは別のスレッドで、できるだけ速く）。"""

    def __init__(self, name):
        self.actor, self.fly = scenario(name), list(FLY.get(name, []))
        self.clip = None  # 飛んでいるあいだの画（(初めの時刻, 画の並び)。描くのが間に合わないので、前もって描く）
        self.scene = Scene(rng=np.random.default_rng(3))
        self.intr, self.scale = dict(INTR_04), SCALE
        self.bin_fn = None
        self.t0 = time.perf_counter()
        self.frame = self._draw(0.0)
        self.n = 0
        self.got = -1
        self.skipped = self.lost = 0
        self.run_ev = threading.Event()
        self.run_ev.set()
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def _draw(self, t):
        rb = None
        if self.bin_fn is not None:
            try:
                rb = self.bin_fn()
            except Exception:
                rb = None
        rb = HOME if rb is None else rb
        p, hands = self.actor.state(t, rb)
        return self.scene.render(robot_spheres(rb) + p.spheres(hands))

    def _loop(self):
        while self.run_ev.is_set():
            if self.fly and self.now() > self.fly[0][0] - 1.6:  # 機体は、そのとき居る所に描いたまま
                t0, a, b, T = self.fly.pop(0)
                a, b = np.add(a, (*HOME, 0.0)), np.add(b, (*HOME, 0.0))
                v = (b - a) / T + (0, 0, 0.5 * 9.81 * T)
                rb = HOME if self.bin_fn is None else self.bin_fn()
                p, hands = self.actor.state(t0, rb)
                S = robot_spheres(rb) + p.spheres(hands)
                q = [a + v * t - (0, 0, 0.5 * 9.81 * t * t) for t in np.arange(0, T, 1 / 60)]
                self.clip = (t0, [self.scene.render(S + [(c, 0.035)]) for c in q])
                print(f'作り物: {t0:.1f} 秒に投げる。描き終えたのは {self.now():.1f} 秒', flush=True)
            self.frame = self._draw(self.now())

    def now(self):
        return time.perf_counter() - self.t0

    def get(self, timeout=1.0):
        t_next = (self.n + 1) / 60.0
        dt = t_next - self.now()
        if dt > 0:
            time.sleep(dt)
        self.n += 1
        t = self.n / 60.0
        if self.clip is not None and 0 <= (k := int(round((t - self.clip[0]) * 60))) < len(self.clip[1]):
            return (self.n, t, self.clip[1][k])
        return (self.n, t, self.frame)

    def stop(self):
        self.run_ev.clear()
        self.th.join(2)


def main(argv):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    t = sub.add_parser('test')
    t.add_argument('--quick', action='store_true', help='右の腕だけ')
    t.add_argument('--layout', default='')
    t.add_argument('--clip', default='')
    t.add_argument('--seed', type=int, default=1)
    t.add_argument('--verbose', action='store_true')
    sub.add_parser('drive')
    p = sub.add_parser('prep')
    p.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    return {'test': cmd_test, 'drive': cmd_drive, 'prep': cmd_prep}[a.cmd](a)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
