"""家のまわりの、機体がぶつからずに動ける距離の表（numpy だけ）。

なぜ: まわりをきっちり空けて置くのは、実際の場所では難しい。壁や物があれば、機体のほうがその手前で止まる。
床を測ったときの背景（人のいない Depth）から、家を中心に 5° ごとの「進んでよい距離」を、投げ始める前に 1 回だけ計算する。
投げているあいだは表を引くだけなので、缶を追う速さは変わらない。
"""
import math

import numpy as np

N = 72
CORRIDOR = 0.20  # 通り道の幅の半分（m。機体の角は中心から 0.17m）
FRONT = 0.25  # 物の手前で止まる、中心から物までの距離（m。角の 0.17m と、行き過ぎ・測りのずれ）
KEEP = 0.35  # 家の機体が写っている所は、物とみない
H_MIN = 0.15  # 背景では、床からこれより高い物だけを見る（m）。床の点は、ならしたあとも 5〜10cm 揺れる（2026-12-28・29 の記録 31 本）
PTS, SPAN = 25, 0.15  # 背景の物は、通り道の SPAN（m）の幅にこれだけ点があるとき（壁は数百点、20cm の箱で 60 点ほど）
PTS_LIVE = 6  # 今の枚で背景より手前に出た点（人の足など）は、これだけで物とみる
FAR = 1.5  # これより先は見ない


def level(F, r_max=3.8, h_max=0.25, it=8):
    """床の点が 0 になるように、高さのずれを (x, y) の 2 次の面で当てはめる。Depth の距離のずれは画の場所で違い、床が最大 10cm 高くも低くも見えるため。
    F: 床の座標の点（N×3）。戻り値: (x, y) から高さのずれを返す関数。床が足りなければ 0。"""
    def basis(x, y):
        return np.stack([np.ones_like(x), x, y - 2.0, x * x, x * (y - 2.0), (y - 2.0) ** 2], -1)
    m = (np.abs(F[:, 2]) < h_max) & (np.hypot(F[:, 0], F[:, 1]) < r_max)
    if m.sum() < 500:
        return lambda x, y: np.zeros(np.shape(x), np.float32)
    P = F[m].astype(float)
    P = P[::max(1, len(P) // 6000)]
    A, h = basis(P[:, 0], P[:, 1]), P[:, 2]
    c = np.zeros(6)
    c[0] = np.median(h)
    for i in range(it):
        s = 0.06 if i < 3 else 0.025
        w = 1 / (1 + ((h - A @ c) / s) ** 2) ** 2  # 床から離れた点（物・壁）は効かせない
        c = np.linalg.solve(A.T @ (A * w[:, None]) + 1e-6 * np.eye(6), A.T @ (w * h))
    return lambda x, y: np.where(np.hypot(x, y) < r_max, basis(np.asarray(x, float), np.asarray(y, float)) @ c, 0.0)


def shadow(S, h, home, cam_h, rim_h=0.37, r=0.17):
    """家にあるゴミ箱の縁をかすめる線の近くの点（縁と、その奥が混ざった Depth の尾）。物ではないので外す。戻り値: 点ごとの真偽。"""
    H = float(np.hypot(*home))
    u = np.asarray(home, float) / H
    s, p = S @ u, np.abs(S[:, 0] * u[1] - S[:, 1] * u[0])
    line = rim_h - (s - H - r) * (cam_h - rim_h) / (H + r)  # 縁の奥の端を通る線の、その距離での高さ
    return (s > H - r) & (p < (r + 0.08) * s / H) & (h < np.clip(line, 0.0, rim_h) + 0.12)


def along(S, a, u, far=FAR, keep=KEEP, pts=PTS, span=SPAN):
    """a から向き u（単位ベクトル）へ、点 S（N×2）にぶつからずに進める距離（m）。"""
    if len(S) == 0:
        return far
    w = S - a
    s = w @ u
    k = (s > 0) & (s < far + FRONT) & (np.abs(w[:, 0] * u[1] - w[:, 1] * u[0]) < CORRIDOR) & (np.hypot(w[:, 0], w[:, 1]) > keep)
    q = np.sort(s[k])
    if len(q) < pts:
        return far
    i = np.nonzero(q[pts - 1:] - q[:len(q) - pts + 1] < span)[0]
    return max(0.0, float(q[i[0]]) - FRONT) if len(i) else far


class Free:
    """家からの向きごとの、進んでよい距離。static: 背景の、床より高い点（床の座標）。seen(p): 床の点 p が画に写っているか。
    見えない所には何があるか分からないので、dist は hidden（前から空けてもらっている範囲）までにする。"""

    def __init__(self, static, home, seen, hidden=0.70, far=1.0):
        self.home, self.tab = np.asarray(home, float), np.empty(N)
        for i in range(N):
            t = 2 * math.pi * i / N
            u = np.array([math.cos(t), math.sin(t)])
            L = min(far, along(static, self.home, u))
            r = hidden
            while r + 0.05 <= L and seen(self.home + u * (r + 0.05 + 0.17)):
                r += 0.05
            self.tab[i] = min(L, r)

    def dist(self, dx, dy):
        """床の座標の向き (dx, dy) へ、家から進んでよい距離（m）。となりの向きも見て、短いほう。"""
        a = math.atan2(dy, dx) * N / (2 * math.pi)
        i = math.floor(a)
        return min(self.tab[i % N], self.tab[(i + 1) % N])

    def near(self, d=0.55):
        """d（m）まで進めない向きの名前（無ければ空）。"""
        name = '右', '右の奥', '奥', '左の奥', '左', '左の手前', '手前', '右の手前'
        return '・'.join(name[k] for k in range(8) if min(self.tab[(N * k // 8 + j) % N] for j in range(-4, 5)) < d)

    def text(self):
        q = [self.tab[int(N * k / 8)] for k in (2, 0, 6, 4)]
        return f'奥 {q[0]:.2f}・右 {q[1]:.2f}・手前 {q[2]:.2f}・左 {q[3]:.2f}m'


def _test():
    """作り物の部屋（床・壁・箱・家のゴミ箱を描いた Depth）で、進んでよい距離と、「離れて」のよける所を確かめる。"""
    import time
    from types import SimpleNamespace as NS

    import catch
    import gesture
    import place
    import rim
    intr = dict(width=848, height=480, fx=425.6, fy=425.6, ppx=423.0, ppy=240.6)
    n = np.array([-0.0918, -0.9331, -0.3477])
    cam_h, home, dq = 1.866, np.array([-0.40, 2.16]), (0.0459, -0.0434, 0.006)  # 2026-12-29 の部屋の置き方
    g = catch.FixGeom(n / np.linalg.norm(n), cam_h, intr, dq)
    v, u = np.mgrid[0:480, 0:848]
    u, v = u.ravel(), v.ravel()
    ray = np.stack([(u - intr['ppx']) / intr['fx'], (v - intr['ppy']) / intr['fy'], np.ones(u.size)], -1) @ g.R.T  # 床の座標の向き（奥行き 1 あたり）
    C = np.array([0.0, 0.0, cam_h])

    def room(walls=(), boxes=(), seed=0):
        """walls: (点, 法線の向き°)。boxes: (x, y, 半幅, 高さ)。戻り値: Depth の背景（1mm 単位）。"""
        z = np.where(ray[:, 2] < -1e-3, -cam_h / np.minimum(ray[:, 2], -1e-3), 6.0)
        z = np.minimum(z, 6.0)

        def hit(t, ok):
            np.minimum(z, np.where(ok & (t > 0.2), t, 9.0), out=z)
        for p, deg in walls:
            m = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])
            q = ray[:, :2] @ m
            t = (np.asarray(p) @ m) / np.where(np.abs(q) < 1e-6, 1e-6, q)
            hit(t, C[2] + t * ray[:, 2] > 0)
        for bx, by, w, h in boxes + ((home[0], home[1], 0.13, rim.BIN_H + 0.09),):
            for t in ((bx - w) / ray[:, 0], (bx + w) / ray[:, 0], (by - w) / ray[:, 1], (by + w) / ray[:, 1], (h - cam_h) / ray[:, 2]):
                P = C + t[:, None] * ray
                hit(t, (np.abs(P[:, 0] - bx) < w + 1e-6) & (np.abs(P[:, 1] - by) < w + 1e-6) & (P[:, 2] < h + 1e-6) & (P[:, 2] > 0))
        rng = np.random.default_rng(seed)
        blob = np.repeat(np.repeat(rng.normal(0, 0.0045, (30, 53)), 16, 0), 16, 1)[:480, :848].ravel()  # 続く揺れ（視差で 0.2 画素ほど、16 画素のかたまり）
        inv = 1 / z + rim.inv_shift(dq, u, v) + blob + rng.normal(0, 0.002, z.size)
        im = (1000 / inv).reshape(480, 848)
        e = np.abs(np.diff(im, axis=1, prepend=im[:, :1])) > 150  # 縁では、手前と奥が混ざる
        im[e] = (0.5 * (im + np.roll(im, 1, 1)))[e]
        return im.astype(np.float32)

    def table(bg):
        pp = gesture.People(g, 0.001, bg.shape, bg, gesture.STRIDE)
        S = pp.static[~shadow(pp.static, pp.static_h, home, cam_h)]
        return Free(S, home, lambda q: place.in_view([(q[0], q[1], 0.0)], g, intr)), pp

    ok = True

    def check(name, val, lo, hi):
        nonlocal ok
        ok &= lo <= val <= hi
        print('○' if lo <= val <= hi else '×', f'{name}: {val:.2f}m（{lo:.2f}〜{hi:.2f}）')
    for s in range(4):
        f, _ = table(room(seed=s))
        check(f'何も無い部屋 {s}: いちばん短い向き', f.tab.min(), 0.70, 1.0)
    for d in (0.4, 0.6, 0.8):
        f, _ = table(room(walls=((home + (-d, 0), 0),)))
        check(f'左 {100 * d:.0f}cm に壁: 左', f.dist(-1, 0), d - FRONT - 0.08, d - FRONT + 0.03)
        check('  反対の右', f.dist(1, 0), 0.70, 1.0)
        f, _ = table(room(walls=((home + (0, d), 90),)))
        check(f'奥 {100 * d:.0f}cm に壁: 奥', f.dist(0, 1), d - FRONT - 0.14, d - FRONT + 0.05)
    f, _ = table(room(boxes=((home[0] + 0.7, home[1], 0.1, 0.25),)))
    check('右 60cm から先に 20cm の箱: 右', f.dist(1, 0), 0.60 - FRONT - 0.08, 0.60 - FRONT + 0.05)
    q = np.random.default_rng(0).normal(size=(2000, 2))
    t0 = time.perf_counter()
    for a in q:
        f.dist(a[0], a[1])
    us = 1e6 * (time.perf_counter() - t0) / len(q)
    ok &= us < 50
    print('○' if us < 50 else '×', f'表を引くのは 1 回 {us:.1f} マイクロ秒')
    person = dict(axis=home + (0.55, 0.05))
    for name, kw, lo in (('壁なし', {}, 0.60), ('左 40cm に壁', dict(walls=((home + (-0.4, 0), 0),)), 0.20),
                         ('左 40cm と奥 40cm に壁', dict(walls=((home + (-0.4, 0), 0), (home + (0, 0.4), 90))), 0.10)):
        bg = room(**kw)
        f, pp = table(bg)
        dr = gesture.Drive(NS(st=None), NS(home=home), g, intr, pp, NS(result=lambda *a, **k: None), lambda *a, **k: None)
        tgt = dr.plan_aside(person)
        gain = -1.0 if tgt is None else float(np.linalg.norm(tgt - person['axis']) - np.linalg.norm(home - person['axis']))
        check(f'「離れて」{name}: 人から離れた分', gain, lo, 0.75)
        if tgt is not None:
            w = tgt - home
            gap = min([float(abs((np.asarray(p) - tgt) @ (math.cos(math.radians(a)), math.sin(math.radians(a))))) for p, a in kw.get('walls', ())], default=9.0)
            print(f'    よける所: 右へ {100 * w[0]:+.0f}cm・奥へ {100 * w[1]:+.0f}cm、壁まで {100 * min(gap, 9):.0f}cm')
            ok &= gap > 0.20
    print('○ 全部' if ok else '× だめな所がある')
    return 0 if ok else 1


if __name__ == '__main__':
    import sys
    if sys.argv[1:] == ['test']:
        import catch  # noqa: F401
        sys.exit(_test())
    print(__doc__)
