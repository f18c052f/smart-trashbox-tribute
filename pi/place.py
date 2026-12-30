"""置く段。カメラの画に「ここにゴミ箱を置けばよい」所を緑で重ねて、状態のページに出す（スマホでも、Pi につないだ画面でも同じ）。

緑の所 = 座標合わせで回る所（CALIB_POINTS）の全部で、機体とゴミ箱が画に写りきり（zone）、椅子・人・机などの物にも、その陰にも
かからない所（clear）。床の平面と物は、いま見えている Depth から 1 秒に 1 回見直すので、カメラや椅子を動かすと緑も動く。巻尺は要らない。
"""
import io
import math

import numpy as np

import free

import detect

CALIB_POINTS = '0,0:-280,-50:-280,350:280,350:280,-50:0,0'  # 座標合わせで回る所（mm。右,前）。床でうまくいった、カメラから離れる側へずらした形
ROBOT_R = 0.17  # 機体の角まで（m）
RIM_H = 0.37
MARGIN = 6  # 画の端からの余白（画素）
R_RANGE, F_RANGE = (-1.1, 1.1), (1.4, 2.5)  # 家の候補（カメラの真下からの右・前、m）。前は右を 0.1 までにしていて、右の空いた床に緑が出なかった（2026-12-30 夜）
OBJ_H = 0.10  # 床からこれより高い点を、物とみる（m）。床の点は、ならしたあとも数 cm 揺れる
GAP, GAP_TALL, TALL = 0.05, 0.25, 0.60  # 機体の角（ROBOT_R）と物のあいだに、これだけあける（m）。TALL より高い物（椅子・人・机）は広くあける（椅子の脚は低くて拾えず、人は動く）
CELL, CELL_PTS = 0.05, 3  # 物を数えるます（m）と、物があるとみる点の数（2 画素おき）
OBJ_CELLS, OBJ_LOW = 4, 0.20  # ますの数がこれより少ない塊か、いちばん高い所がこれより低い（m）塊は、床の揺れとみる（床の揺れは 0.18m まで見えた。2026-12-30 夜）
BIN_H, BIN_W = (0.25, 0.55), 0.50  # 高さと幅がこのくらいの、離れて立っている物は、置いたゴミ箱とみて、物に数えない（緑が消えないように）。ゴミ箱と同じ大きさの箱は、見分けられずに緑が重なる
STOPS_MIN = 4  # 座標合わせで回る 6 か所のうち、空いていてほしい数（4 か所撮れれば、粗い座標合わせにならない。回れない所は、機体が飛ばす）
R_MIN_CELLS = 12  # 緑がこれより少なければ（0.1m 四方の数）、カメラの向きを直してもらう
CAPTION = '<b>底の車輪が緑に入るように置く</b>（機体の前、USB の側を、カメラから遠ざかる向きに）。緑は、物の無い床。投げる人の手元も画に入る向きだと、早く見つけられる'


def in_view(P, geom, intr, margin=MARGIN):
    """床の座標の点（N×3）が全部、画に写るか。"""
    C = np.asarray(P, float) @ geom.R + geom.foot
    if (C[:, 2] < 0.3).any():
        return False
    u, v = geom.fx * C[:, 0] / C[:, 2] + geom.ppx, geom.fy * C[:, 1] / C[:, 2] + geom.ppy
    return bool((u >= margin).all() and (u <= intr['width'] - margin).all() and (v >= margin).all() and (v <= intr['height'] - margin).all())


def zone(geom, intr, points=CALIB_POINTS, step=0.1):
    """置いてよい所（床の (r, f) の並び。step ごと）。機体の前がカメラから遠ざかる向きのつもりで見る。"""
    pts = [tuple(float(v) / 1000 for v in p.split(',')) for p in points.split(':')]
    a = np.arange(0, 2 * np.pi, np.pi / 4)
    ring = np.array([(ROBOT_R * np.cos(t), ROBOT_R * np.sin(t), z) for t in a for z in (0.0, RIM_H)])
    out = []
    for r in np.arange(R_RANGE[0], R_RANGE[1] + 1e-9, step):
        for f in np.arange(F_RANGE[0], F_RANGE[1] + 1e-9, step):
            if all(in_view(ring + (r + x, f + y, 0.0), geom, intr) for x, y in pts):
                out.append((float(r), float(f)))
    return out


def things(z, geom):
    """床の上の物を Depth から拾う。z: 距離のずれを直して、2 画素おきに抜いた画（m、0 は測れなかった所）。戻り値: (物のあるますの床の位置 N×2, ますごとにあける幅 N, 物が写っている画素（1/2 の大きさの画）)。
    揺れを消すため、z は続けて撮った何枚かの真ん中の値にする。置いたゴミ箱らしい物は除く。"""
    v, u = np.nonzero(z > 0)
    zz = z[v, u]
    P = np.stack([(2 * u - geom.ppx) / geom.fx * zz, (2 * v - geom.ppy) / geom.fy * zz, zz], -1)
    F = (P - geom.foot) @ geom.R.T
    F[:, 2] -= free.level(F)(F[:, 0], F[:, 1])
    k = F[:, 2] > OBJ_H
    F, v, u = F[k], v[k], u[k]
    mask = np.zeros(z.shape, bool)
    mask[v, u] = True
    m = (np.abs(F[:, 0]) < 2.5) & (F[:, 1] > 0.3) & (F[:, 1] < 4.0)  # この外は、床に置ける所から遠い
    F, v, u = F[m], v[m], u[m]
    i, j = ((F[:, 1] - 0.3) / CELL).astype(int), ((F[:, 0] + 2.5) / CELL).astype(int)
    shape = (int(3.7 / CELL) + 2, int(5.0 / CELL) + 2)
    occ = np.bincount(i * shape[1] + j, minlength=shape[0] * shape[1]).reshape(shape) >= CELL_PTS
    gap = np.full(shape, GAP)
    drop = np.zeros(shape, bool)
    for n, i0, i1, j0, j1 in detect.blobs(occ):
        q = (i >= i0) & (i < i1) & (j >= j0) & (j < j1)
        h, w = np.percentile(F[q, 2], 98), np.ptp(np.percentile(F[q, :2], (5, 95), axis=0), axis=0).max()  # 縁の奥へ尾を引く点は、幅に入れない
        if n < OBJ_CELLS or h < OBJ_LOW or w <= BIN_W and BIN_H[0] < h < BIN_H[1]:
            drop[i[q], j[q]] = True
        elif h > TALL:
            gap[i[q], j[q]] = GAP_TALL
    occ &= ~drop
    q = ~occ[i, j]  # 除いた塊と、まばらな点
    mask[v[q], u[q]] = False
    ci, cj = np.nonzero(occ)
    return np.stack([(cj + 0.5) * CELL - 2.5, (ci + 0.5) * CELL + 0.3], -1), gap[ci, cj], mask


def clear(cells, z, geom, intr, points=CALIB_POINTS):
    """cells（zone の答え）のうち、機体が物にも物の陰にもかからない所。座標合わせで回る所も STOPS_MIN か所は空いている所。
    そういう所が無ければ、置く所だけ空いている所。"""
    obj, gap, mask = things(z, geom)
    a = np.arange(0, 2 * np.pi, np.pi / 4)
    ring = np.concatenate([[(0.0, 0.0, 0.0)], np.stack([ROBOT_R * np.cos(a), ROBOT_R * np.sin(a), 0 * a], -1)])
    memo = {}

    def ok(r, f):
        k = round(r, 2), round(f, 2)
        if k not in memo:
            C = (ring + (r, f, 0.0)) @ geom.R + geom.foot
            u, v = (geom.fx * C[:, 0] / C[:, 2] + geom.ppx) / 2, (geom.fy * C[:, 1] / C[:, 2] + geom.ppy) / 2
            u, v = np.clip(u.astype(int), 0, mask.shape[1] - 1), np.clip(v.astype(int), 0, mask.shape[0] - 1)
            memo[k] = not mask[v, u].any() and not (len(obj) and (np.hypot(obj[:, 0] - r, obj[:, 1] - f) < ROBOT_R + gap).any())
        return memo[k]

    pts = [tuple(float(v) / 1000 for v in p.split(',')) for p in points.split(':')]
    here = [c for c in cells if ok(*c)]
    full = [c for c in here if sum(ok(c[0] + x, c[1] + y) for x, y in pts) >= STOPS_MIN]
    return full or here


def advice(tilt, roll, height, cells):
    """直す所（無ければ空）。"""
    out = []
    if abs(roll) > 10:
        out.append(f'カメラが横に傾いている（{abs(roll):.0f}°）。水平に近づける')
    if len(cells) < R_MIN_CELLS:
        if height < 0.9:
            out.append(f'カメラが低い（{height:.1f}m）。高くする')
        out.append('カメラを少し下へ向ける' if tilt < 20 else 'カメラを少し上へ向ける' if tilt > 30 else 'カメラを高くするか、後ろへ下げる')
    return out


def describe(tilt, roll, height):
    return f'カメラの高さ {height:.2f}m・下向き {tilt:.0f}°・傾き {roll:+.0f}°'


def tilt_roll(n):
    return math.degrees(math.asin(-n[2])), math.degrees(math.asin(n[0]))


def draw(gray, geom, cells, step=0.1):
    """gray（480×848 の 8bit）に、置いてよい所を緑で重ねて JPEG にする。PIL が無ければ None。"""
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        return None
    im = Image.fromarray(gray).convert('RGB')
    if geom is not None and cells:
        over = Image.new('RGBA', im.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(over)
        h = step / 2
        for r, f in cells:
            P = np.array([(r - h, f - h, 0), (r + h, f - h, 0), (r + h, f + h, 0), (r - h, f + h, 0)]) @ geom.R + geom.foot
            d.polygon([(geom.fx * p[0] / p[2] + geom.ppx, geom.fy * p[1] / p[2] + geom.ppy) for p in P], fill=(0, 230, 80, 90))
        im = Image.alpha_composite(im.convert('RGBA'), over).convert('RGB')
    b = io.BytesIO()
    im.save(b, 'JPEG', quality=70)
    return b.getvalue()


def gray_of_depth(depth_m):
    """赤外線の画が無いとき（開発PC の作り物のカメラ）: 近いほど明るい画。"""
    return np.where(depth_m > 0, np.clip(255 - depth_m * 55, 20, 255), 0).astype(np.uint8)


def _test():
    """`place.py test`: 作り物の床（壁・机と椅子の人・箱・置いたゴミ箱）を、カメラの向きをいろいろ変えて写し、緑が物に重ならず、空いた床とゴミ箱の所には出ることを確かめる。"""
    intr = dict(width=848, height=480, fx=424.0, fy=424.0, ppx=424.0, ppy=240.0)
    rng = np.random.default_rng(0)
    BIN = (0.55, 1.95)
    person, chair, box = (-1.3, -0.45, 0.9, 1.7, 0.0, 1.25), (-0.45, -0.25, 1.1, 1.5, 0.0, 0.45), (1.0, 1.65, 1.4, 1.8, 0.0, 0.30)
    ng = 0
    for name, objs, tilt, roll in [(f'{n}・下向き {t}°・傾き {r}°', o, t, r) for n, o in (('物なし', []), ('左に人と椅子', [person, chair]), ('右に人と椅子', [(-b, -a, c, d, e, f) for a, b, c, d, e, f in (person, chair)]), ('人・椅子・箱', [person, chair, box]))
                                   for t, r in ((20, 0), (26, 0), (31, -7), (34, 5))]:
        t, r = math.radians(tilt), math.radians(roll)
        n = np.array([math.sin(r), -math.sqrt(1 - math.sin(t) ** 2 - math.sin(r) ** 2), -math.sin(t)])
        geom = detect.Geom(n, 1.85, intr)
        v, u = np.mgrid[0:480:2, 0:848:2]
        D = np.stack([(u - geom.ppx) / geom.fx, (v - geom.ppy) / geom.fy, np.ones(u.shape)], -1) @ geom.R.T
        O = -geom.foot @ geom.R.T
        bin_ = (BIN[0] - 0.13, BIN[0] + 0.13, BIN[1] - 0.13, BIN[1] + 0.13, 0.0, RIM_H)
        z = np.full(u.shape, 9.0)
        with np.errstate(divide='ignore', invalid='ignore'):
            for q in (-O[2] / D[..., 2], (3.3 - O[1]) / D[..., 1], (2.4 - O[0]) / D[..., 0], (-2.4 - O[0]) / D[..., 0]):  # 床と、前・右・左の壁
                z = np.where((q > 0) & (q < z), q, z)
            for b in objs + ([bin_] if not any(o[0] < BIN[0] + 0.3 and o[1] > BIN[0] - 0.3 and o[3] > BIN[1] - 0.3 for o in objs) else []):
                t0, t1 = (np.array(b[0::2]) - O) / D, (np.array(b[1::2]) - O) / D
                lo, hi = np.minimum(t0, t1).max(-1), np.maximum(t0, t1).min(-1)
                z = np.where((lo < hi) & (lo > 0) & (lo < z), lo, z)
        z = z + rng.normal(0, 0.003, z.shape) * z * z + 0.01 * np.sin(u / 60.0) * np.sin(v / 45.0)  # 1 点ごとの揺れと、ゆるい波
        z[(z > 6) | (rng.random(z.shape) < 0.03)] = 0
        seen = zone(geom, intr)
        cells = clear(seen, z.astype(np.float32), geom, intr)
        hit = [c for c in cells for b in objs if math.hypot(max(b[0] - c[0], c[0] - b[1], 0), max(b[2] - c[1], c[1] - b[3], 0)) < ROBOT_R]
        want = [c for c in seen if all(math.hypot(max(b[0] - c[0], c[0] - b[1], 0), max(b[2] - c[1], c[1] - b[3], 0)) > 0.75 for b in objs) and abs(c[0]) < 1.4 and c[1] < 2.3]
        miss = [c for c in want if c not in cells]
        at_bin = any(math.hypot(c[0] - BIN[0], c[1] - BIN[1]) < 0.08 for c in cells) or objs and objs[0][0] > 0
        ok = bool(cells) and not hit and len(miss) <= 0.1 * len(want) and at_bin
        ng += not ok
        print('○' if ok else '×', name, f'写りきる {len(seen)}・緑 {len(cells)}・物に重なる {len(hit)}・空いているのに出ない {len(miss)}/{len(want)}・ゴミ箱の所 {"○" if at_bin else "×"}')
    print('全部○' if not ng else f'× が {ng}')
    return ng


if __name__ == '__main__':
    import sys
    if sys.argv[1:] == ['test']:
        sys.exit(1 if _test() else 0)
    print(__doc__)
