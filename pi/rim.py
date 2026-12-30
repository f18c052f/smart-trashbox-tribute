"""座標合わせの計算（numpy だけ。Pi でも開発PC でも動く）。

- 床の座標（m。detect.py と同じ: カメラの真下が原点、右 r・前 f・上 z）と、機体のオドメトリの座標（mm。自動に入ったときの
  機体の中心が原点、そのときの前が +Y・右が +X）のあいだの変換 Calib。床 = 原点の床の位置 + 物差し · 回転(φ) · オドメトリ / 1000。
  物差し: 本当に動いた距離 ÷ オドメトリの距離。オドメトリは 2〜3% 短い（2026-12-29。1 にしていたので、床の座標が縮み、落ちる所が 10cm 奥に出ていた）。
- fit_se2: (オドメトリの位置, 床の位置) の組から、変換を最小二乗で求める（2 組から。1 組なら向きは与える）。
- bin_center: Depth の画から、すぼまったゴミ箱の壁（上の外径 Ø220・底 Ø180・高さ 0.235m）を当てはめて中心を出す
  （黒いゴミ箱は、置く所によって中空の筒に見えず、出せないことがある）。
- marker_center: ゴミ箱の真ん中に立てた目印の缶（縁より上に出た所）の中心を、投げた缶と同じやり方（近いほうから 25% の距離と重心）で出す。
"""
import itertools
import json
import math

import numpy as np

BIN_H = 0.235  # ゴミ箱の高さ（m）
BIN_R_TOP, BIN_R_BOT = 0.110, 0.0873  # 外の半径（上・底。底は 03 で測った Ø174.5）
CAN_R = 0.033
CAN_H = 0.122


class Calib:
    def __init__(self, c0, phi, boot=None, odo_seq=None, note='', scale=1.0):
        self.boot, self.odo_seq, self.note, self.scale = boot, odo_seq, note, float(scale)
        self.set(c0, phi)
        self.home = self.c0.copy()  # 家（待つ所）の床の位置（m）。投げる段で c0・phi を直しても（spot.py）、家は動かない

    def set(self, c0, phi):
        self.c0 = np.asarray(c0, float)  # オドメトリの原点の床の位置（m）
        self.phi = float(phi)  # オドメトリの +X が床の r 軸から左回りに何 rad か（+Y はそこから 90° 左）
        c, s = math.cos(self.phi), math.sin(self.phi)
        self.R = np.array([[c, -s], [s, c]])

    def vec(self, d_mm):
        """オドメトリで d（mm）動いたときの、床の上の動き（m）。"""
        return self.R @ np.asarray(d_mm, float) * self.scale / 1000.0

    def to_floor(self, xy_mm):
        return self.c0 + self.vec(xy_mm)

    def to_odo(self, rf):
        return self.R.T @ (np.asarray(rf, float) - self.c0) * 1000.0 / self.scale

    def heading_deg(self):
        """オドメトリの +Y（機体の前）が、床の r 軸から左回りに何度か。90° なら前が +f（カメラから遠ざかる向き）。"""
        return math.degrees(self.phi) + 90.0

    def save(self, path, extra=None):
        d = dict(c0=self.c0.tolist(), phi=self.phi, scale=self.scale, heading_deg=self.heading_deg(), boot=self.boot, odo_seq=self.odo_seq,
                 note=self.note, home=self.home.tolist())
        if extra:
            d.update(extra)
        with open(path, 'w', encoding='utf-8') as f:
            json.dump(d, f, ensure_ascii=False, indent=1)

    @staticmethod
    def load(path):
        with open(path, encoding='utf-8') as f:
            d = json.load(f)
        cal = Calib(d['c0'], d['phi'], d.get('boot'), d.get('odo_seq'), d.get('note', ''), d.get('scale', 1.0))
        cal.home = np.asarray(d.get('home', d['c0']), float)
        return cal

    @staticmethod
    def from_place(r, f, heading_deg):
        """機体の原点の床の位置と、前（+Y）の向き（r 軸から左回りの度）から作る（記録を流すときと sim 用）。"""
        return Calib((r, f), math.radians(heading_deg - 90.0))


def fit_se2(odo_mm, floor_m, phi=None):
    """オドメトリの位置（mm、N×2）と床の位置（m、N×2）から Calib と残り（m、N）を出す。N = 1 なら phi を与える。"""
    a = np.asarray(odo_mm, float) / 1000.0
    b = np.asarray(floor_m, float)
    if len(a) == 1 or phi is not None:
        if phi is None:
            raise ValueError('1 組だけなら向きを与える')
        c, s = math.cos(phi), math.sin(phi)
        R = np.array([[c, -s], [s, c]])
        c0 = (b - a @ R.T).mean(axis=0)
        cal = Calib(c0, phi)
    else:
        am, bm = a.mean(axis=0), b.mean(axis=0)
        A, B = a - am, b - bm
        phi = math.atan2(np.sum(A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0]), np.sum(A[:, 0] * B[:, 0] + A[:, 1] * B[:, 1]))
        c, s = math.cos(phi), math.sin(phi)
        R = np.array([[c, -s], [s, c]])
        cal = Calib(bm - R @ am, phi)
    res = np.linalg.norm(b - (cal.c0 + a @ cal.R.T), axis=1)
    return cal, res


def floor_points(frame, geom, scale, box, zlim, step=1):
    """画の画素を床の座標に直し、床の上で box = (r0, r1, f0, f1)、高さ zlim = (z0, z1) の中の点を返す（N×3、と画素 u, v、奥行き）。"""
    fr = frame[::step, ::step].astype(np.float32) * scale
    H, W = fr.shape
    v, u = np.mgrid[0:H, 0:W]
    u = u * step
    v = v * step
    ok = fr > 0
    z = fr[ok]
    uu, vv = u[ok], v[ok]
    P = np.stack([(uu - geom.ppx) / geom.fx * z, (vv - geom.ppy) / geom.fy * z, z], -1)
    F = (P - geom.foot) @ geom.R.T
    m = (F[:, 0] > box[0]) & (F[:, 0] < box[1]) & (F[:, 1] > box[2]) & (F[:, 1] < box[3]) & (F[:, 2] > zlim[0]) & (F[:, 2] < zlim[1])
    return F[m], uu[m], vv[m], z[m]


def bin_center(frame, geom, scale, near, rim_h, search=0.15, tol=0.008):
    """すぼまったゴミ箱の壁を当てはめて中心を出す。near: だいたいの中心（床の m）。rim_h: 縁の高さ。
    戻り値: dict(c=中心, n_in=当てはまった点の数, n=点の数, n_inside=壁より内側に 2cm 以上入った点の数, ok=使えそうか)。"""
    zb = rim_h - BIN_H  # ゴミ箱の底の高さ
    box = (near[0] - search - 0.13, near[0] + search + 0.13, near[1] - search - 0.13, near[1] + search + 0.13)
    F, _, _, _ = floor_points(frame, geom, scale, box, (zb + 0.03, rim_h - 0.01))
    if len(F) < 50:
        return dict(c=None, n_in=0, n=len(F), n_inside=0, ok=False)
    rz = BIN_R_BOT + (BIN_R_TOP - BIN_R_BOT) * (F[:, 2] - zb) / BIN_H - 0.0015  # 外の壁と内の壁の間
    best = (-1, None)
    for cr in np.arange(near[0] - search, near[0] + search + 1e-9, 0.005):
        dr = F[:, 0] - cr
        for cf in np.arange(near[1] - search, near[1] + search + 1e-9, 0.005):
            dd = np.hypot(dr, F[:, 1] - cf) - rz
            n = int(np.sum(np.abs(dd) < tol)) - int(np.sum(dd < -0.02))  # 壁の内側に点があるのは筒でない
            if n > best[0]:
                best = (n, (cr, cf))
    c = np.array(best[1])
    for _ in range(5):  # 当てはまった点で細かく直す（Gauss-Newton）
        dx, dy = F[:, 0] - c[0], F[:, 1] - c[1]
        d = np.hypot(dx, dy)
        res = d - rz
        m = np.abs(res) < tol * 1.5
        if m.sum() < 10:
            break
        J = -np.stack([dx[m] / d[m], dy[m] / d[m]], 1)
        step, *_ = np.linalg.lstsq(J, -res[m], rcond=None)
        c = c + step
    dd = np.hypot(F[:, 0] - c[0], F[:, 1] - c[1]) - rz
    n_in, n_inside = int(np.sum(np.abs(dd) < tol)), int(np.sum(dd < -0.02))
    # 壁の点が、カメラから見える側の半周より広くあるか（向きの広がり）
    ang = np.arctan2(F[np.abs(dd) < tol, 1] - c[1], F[np.abs(dd) < tol, 0] - c[0])
    spread = float(np.ptp(np.unwrap(np.sort(ang)))) if len(ang) > 5 else 0.0
    ok = n_in >= 80 and n_inside < 0.5 * n_in and spread > 1.5  # 目安。Depth のばらつきで内側に入る点もある
    return dict(c=c, n_in=n_in, n=len(F), n_inside=n_inside, spread_deg=math.degrees(spread), ok=bool(ok))


def marker_center(frame, geom, scale, near, rim_h, search=0.25):
    """ゴミ箱の真ん中に立てた目印の缶（縁より上の部分）の中心を出す。投げた缶と同じく、近いほうから 25% の奥行きと、画素の重心を使い、
    光線の向きに缶の半径を足す（detect.Geom.to_floor と同じ）。戻り値: dict(c=中心の床の位置（m、高さ込み）, n=画素の数) か None。"""
    box = (near[0] - search, near[0] + search, near[1] - search, near[1] + search)
    F, uu, vv, z = floor_points(frame, geom, scale, box, (rim_h + 0.02, rim_h + CAN_H + 0.03))
    if len(F) < 20:
        return None
    # いちばん多い塊（床の上で 6cm 以内）
    c = np.median(F[:, :2], axis=0)
    m = np.hypot(F[:, 0] - c[0], F[:, 1] - c[1]) < 0.06
    if m.sum() < 20:
        return None
    zq = np.percentile(z[m], 25)
    X = geom.to_floor(float(uu[m].mean()), float(vv[m].mean()), float(zq))
    return dict(c=X, n=int(m.sum()))


# ---- 缶を落とさない座標合わせ（2026-12-28）: 赤外線の画（Depth と同じ座標）で、黒いゴミ箱の輪郭を当てはめる ----
BASE_R = 0.16  # ゴミ箱の下の駆動ベース（明るい所と暗い所がある）が写るかもしれない半径（m）。ここは見ない


IR_BLACK = 16.0  # 赤外線の画の、真っ暗な所の値（D435。感度を 16〜128 に変えても同じ）


def dark_mask(img, bright, ratio=0.5):
    """bright（ゴミ箱の無いときの明るさ）より暗くなった画素。真っ暗な所の値を引いてから比べる
    （引かないと、部屋が暗いときに床とゴミ箱の比が 1 に近づいて見分けられない。2026-12-28 の床の試し）。"""
    b = np.asarray(bright, float) - IR_BLACK
    return (np.asarray(img, float) - IR_BLACK < ratio * b) & (b > 3)


def bright_view(imgs):
    """別々の場所で撮った画（5 枚ほど）から、機体の無いときの明るさを出す: 画素ごとの中央値。
    四隅と真ん中で撮れば、同じ画素に機体が写るのは多くて 2 枚なので、残らない。"""
    return np.median(np.asarray(imgs, float), axis=0)


def _silhouette(rays, h, c, rim_h, grow=0.0):
    """床の座標の光線（M×3）が、中心 c のゴミ箱（上のほうが広い、ふたをした円錐台）に当たるか、その下の駆動ベースに当たるか（M の bool 2 つ）。
    h: カメラの高さ。カメラは座標の (0, 0, h)。grow: 太らせる長さ（m）。"""
    zb, r_top, r_bot, rim_h = rim_h - BIN_H - grow, BIN_R_TOP + grow, BIN_R_BOT + grow, rim_h + grow
    ox, oy = -c[0], -c[1]
    dx, dy, dz = rays[:, 0], rays[:, 1], rays[:, 2]
    k = (r_top - r_bot) / (rim_h - zb)
    dzn = np.where(dz < -1e-6, dz, -1e-6)
    t = (rim_h - h) / dzn
    hit = (dz < -1e-6) & ((ox + t * dx) ** 2 + (oy + t * dy) ** 2 < r_top ** 2)  # 口
    q0, q1 = r_bot + k * (h - zb), k * dz  # 横: x² + y² = (BOT + k·(z − zb))²
    A, B, C = dx * dx + dy * dy - q1 * q1, 2 * (ox * dx + oy * dy - q0 * q1), ox * ox + oy * oy - q0 * q0
    D = B * B - 4 * A * C
    t = (-B - np.sqrt(np.maximum(D, 0))) / (2 * A)
    z = h + t * dz
    hit |= (D > 0) & (t > 0) & (z >= zb) & (z <= rim_h)
    A, B, C = dx * dx + dy * dy, 2 * (ox * dx + oy * dy), ox * ox + oy * oy - BASE_R ** 2
    D = B * B - 4 * A * C
    s = np.sqrt(np.maximum(D, 0))
    z0, z1 = h + (-B - s) / (2 * A) * dz, h + (-B + s) / (2 * A) * dz  # 円柱に入る高さと出る高さ
    base = (D > 0) & (np.minimum(z0, z1) < zb) & (np.maximum(z0, z1) > -0.05) & ~hit
    return hit, base


def bin_find(mask, geom, rim_h, r=(-1.6, 1.6), f=(1.0, 3.6), step=0.05):
    """暗くなった画素 mask から、ゴミ箱のだいたいの中心を探す（床の m）。見つからなければ None。"""
    R, F = np.meshgrid(np.arange(r[0], r[1], step), np.arange(f[0], f[1], step))
    cen = np.stack([R.ravel(), F.ravel()], -1)
    a = np.arange(0, 2 * np.pi, np.pi / 6)
    pts = [(q * BIN_R_TOP * np.cos(t), q * BIN_R_TOP * np.sin(t), rim_h) for q in (0.3, 0.85) for t in a]
    pts += [(0.8 * BIN_R_BOT * np.cos(t), 0.8 * BIN_R_BOT * np.sin(t), rim_h - w * BIN_H) for w in (0.35, 0.6, 0.85) for t in a]
    X = np.array(pts)[None] + np.concatenate([cen, np.zeros((len(cen), 1))], 1)[:, None]
    P = X @ geom.R + geom.foot
    H, W = mask.shape
    u = np.round(geom.fx * P[..., 0] / P[..., 2] + geom.ppx).astype(int)
    v = np.round(geom.fy * P[..., 1] / P[..., 2] + geom.ppy).astype(int)
    ok = (u >= 0) & (u < W) & (v >= 0) & (v < H)
    score = (mask[np.clip(v, 0, H - 1), np.clip(u, 0, W - 1)] & ok).mean(axis=1)
    if score.max() < 0.6:
        return None
    return cen[score > score.max() - 0.05].mean(axis=0)


def closed_view(img, px=100, q=4):
    """1 か所の画だけから、機体の無いときの明るさを出す: px 画素より小さい暗い所を、まわりの明るさで埋める（広げてから縮める）。"""
    a = np.asarray(img, float)
    H, W = a.shape[0] // q, a.shape[1] // q
    s, k = a[:H * q, :W * q].reshape(H, q, W, q).mean((1, 3)), px // q // 2

    def slide(x, f):
        for ax in (0, 1):
            y = np.pad(x, [(k, k) if i == ax else (0, 0) for i in (0, 1)], mode='edge')
            x = f(np.lib.stride_tricks.sliding_window_view(y, 2 * k + 1, axis=ax), -1)
        return x
    s = slide(slide(s, np.max), np.min)
    return np.maximum(a, np.repeat(np.repeat(s, q, 0), q, 1)[:a.shape[0], :a.shape[1]])


def _bin_maps(masks, geom, rim_h, r=(-1.6, 1.6), f=(0.9, 3.6), step=0.05):
    """場所ごとの mask から、床の升ごとの「ゴミ箱の所は暗く、すぐ外は暗くない」度合い（1 がよい）を出す。戻り値: (R, F, 升の中心, 度合いのリスト)。"""
    R, F = np.arange(r[0], r[1], step), np.arange(f[0], f[1], step)
    cen = np.stack(np.meshgrid(R, F), -1).reshape(-1, 2)
    a = np.arange(0, 2 * np.pi, np.pi / 6)
    into = np.array([(q * BIN_R_TOP * np.cos(t), q * BIN_R_TOP * np.sin(t), rim_h) for q in (0.3, 0.85) for t in a]
                    + [(0.8 * BIN_R_BOT * np.cos(t), 0.8 * BIN_R_BOT * np.sin(t), rim_h - w * BIN_H) for w in (0.35, 0.6) for t in a])
    ring = np.array([(q * BIN_R_TOP * np.cos(t), q * BIN_R_TOP * np.sin(t), rim_h) for q in (1.5, 2.0) for t in a])  # 口の高さの、口より外
    H, W = masks[0].shape

    def look(pts):
        P = (pts[None] + np.pad(cen, ((0, 0), (0, 1)))[:, None]) @ geom.R + geom.foot
        z = np.maximum(P[..., 2], 0.3)
        u, v = np.round(geom.fx * P[..., 0] / z + geom.ppx).astype(int), np.round(geom.fy * P[..., 1] / z + geom.ppy).astype(int)
        return np.clip(v, 0, H - 1), np.clip(u, 0, W - 1), (P[..., 2] > 0.3) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
    (v0, u0, k0), (v1, u1, k1) = look(into), look(ring)
    k1 &= (cen / np.hypot(*cen.T)[:, None]) @ ring[:, :2].T > -0.3 * BIN_R_TOP  # 手前の外は、画ではゴミ箱の横の壁に重なるので見ない
    S = []
    for m in masks:
        s = ((m[v0, u0] & k0).mean(1) - (m[v1, u1] & k1).sum(1) / np.maximum(k1.sum(1), 1)).reshape(len(F), len(R))
        q = np.pad(s, 1, constant_values=-1.0)  # 床の見込みが少し違っても届くように、となりの升のよい値を使う
        S.append(np.max([q[1 + i:1 + i + len(F), 1 + j:1 + j + len(R)] for i in (-1, 0, 1) for j in (-1, 0, 1)], 0))
    return R, F, cen, S


def _bin_moved(maps, odo_mm, phi, scale):
    """機体の前が phi のとき、原点をどの升に置くと、場所ごとにどれだけ合うか。戻り値: (度合い（場所 × 升）, 場所ごとの動き m)。"""
    R, F, cen, S = maps
    step, mv = R[1] - R[0], [Calib((0, 0), phi, scale=scale).vec(x) for x in np.asarray(odo_mm, float)]
    T = np.full((len(S), len(cen)), -1.0)
    for i, d in enumerate(mv):
        jr, jf = np.round((cen[:, 0] + d[0] - R[0]) / step).astype(int), np.round((cen[:, 1] + d[1] - F[0]) / step).astype(int)
        ok = (jr >= 0) & (jr < len(R)) & (jf >= 0) & (jf < len(F))
        T[i, ok] = S[i][jf[ok], jr[ok]]
    return T, mv


def bins_find(masks, odo_mm, geom, rim_h, scale=1.03, **kw):
    """何か所かの mask から、ゴミ箱のだいたいの中心を、まとめて探す。戻り値: 場所ごとの中心のリスト（床の m）か None。
    1 枚ずつ探すと、人の髪や服、影と取り違える（2026-12-30。ゴミ箱は 6 枚とも見えていたのに、人が写っていて失敗した）。
    「ゴミ箱の所は暗く、すぐ外は暗くない」形が、オドメトリのとおりに動いている置き方（原点と向き）を探す。いちばん合わない 1 か所は数えない。"""
    maps, best = _bin_maps(masks, geom, rim_h, **kw), None
    for phi in np.arange(-math.pi, math.pi, math.radians(4)):
        T, mv = _bin_moved(maps, odo_mm, phi, scale)
        t = T.sum(0) - T.min(0)
        if best is None or t.max() > best[0]:
            best = (t.max(), maps[2][t > t.max() - 0.02].mean(0), mv)
    return [best[1] + d for d in best[2]] if best[0] > 0.5 * (len(masks) - 1) else None


def bin_silhouette(mask, geom, rim_h, near, search=0.10, skip=(1, 1, 1)):
    """mask にゴミ箱の輪郭を当てはめて、床の上の中心を出す。near: だいたいの中心（m）。
    skip: 粗い・中・細かい の 3 段で、画素を何個おきに見るか（1 なら全部。Pi で速くするため）。
    戻り値: dict(c=中心, iou=重なり（1 がよい）, n=輪郭の中の画素, edge=探した範囲の端か画の外に当たったか, cut=画の外へ切れているか)。"""
    H, W = mask.shape
    m = search + 0.25
    P = np.array([[near[0] + a, near[1] + b, z] for a in (-m, m) for b in (-m, m) for z in (0.0, rim_h)]) @ geom.R + geom.foot
    u, v = geom.fx * P[:, 0] / P[:, 2] + geom.ppx, geom.fy * P[:, 1] / P[:, 2] + geom.ppy
    u0, u1, v0, v1 = int(max(0, u.min())), int(min(W, u.max() + 1)), int(max(0, v.min())), int(min(H, v.max() + 1))
    if u1 - u0 < 10 or v1 - v0 < 10:
        return dict(c=None, iou=0.0, n=0, edge=True, cut=True)
    vv, uu = np.mgrid[v0:v1, u0:u1]
    rays = np.stack([(uu.ravel() - geom.ppx) / geom.fx, (vv.ravel() - geom.ppy) / geom.fy, np.ones(uu.size)], -1) @ geom.R.T
    M = mask[v0:v1, u0:u1].ravel()
    h = -float(geom.foot @ geom.n)

    def iou(c, k=1):
        hit, base = _silhouette(rays[::k], h, c, rim_h)
        m = M[::k]
        both = np.sum(hit & m)
        return float(both) / max(1.0, float(np.sum(hit | (m & ~base)))), int(hit.sum())

    c = np.asarray(near, float)
    for (step, half), k in zip(((0.02, search), (0.005, 0.02), (0.00125, 0.005)), skip):
        g = np.arange(-round(half / step), round(half / step) + 1) * step
        cand = [(iou((c[0] + x, c[1] + y), k)[0], c[0] + x, c[1] + y) for x in g for y in g]
        top = max(s for s, _, _ in cand)
        near_top = np.array([(x, y) for s, x, y in cand if s > top - 0.002])  # 同じくらいよい所の真ん中
        c = near_top.mean(axis=0)
    s, n = iou(c)
    hit, _ = _silhouette(rays, h, c, rim_h)
    U, V = uu.ravel()[hit], vv.ravel()[hit]
    cut = len(U) == 0 or U.min() <= 0 or V.min() <= 0 or U.max() >= W - 1 or V.max() >= H - 1
    return dict(c=c, iou=s, n=n, edge=bool(cut or np.max(np.abs(c - np.asarray(near, float))) > search), cut=bool(cut))


def _soft(rays, h, c, rim_h, grow, w=0.004):
    """_silhouette と同じ形を、なめらかに数える: 光線が縁から w（m）ほど内側なら 1、外側なら 0、あいだは連続。戻り値: (度合い, 駆動ベースかもしれない所)。
    中か外かの 2 つで数えると、少し動かしても値が変わらない所があって、計算が収まらなかった（下向きが 0.5〜1° 揺れた。2026-12-29）。"""
    zb, rt, rb = rim_h - BIN_H, BIN_R_TOP + grow, BIN_R_BOT + grow
    d, dz, L2 = rays[:, :2], np.minimum(rays[:, 2], -1e-6), (rays ** 2).sum(1)
    o, A = -np.asarray(c, float), (d ** 2).sum(1)

    def disk(z, r):  # 高さ z の円の内側へ、縁からどれだけ入っているか（光線に直角に測る）
        p = o + ((z - h) / dz)[:, None] * d
        q = np.hypot(p[:, 0], p[:, 1]) + 1e-9
        k = (p * d).sum(1) / q / np.sqrt(A)
        return (r - q) * np.sqrt(np.maximum(1 - k * k * (1 - dz * dz / L2), 1e-6))

    t = -(d @ o) / A  # 軸にいちばん近い所
    z, p = h + t * dz, o + t[:, None] * d
    q = np.hypot(p[:, 0], p[:, 1])
    side = np.minimum(rb + (rt - rb) * np.clip((z - zb) / BIN_H, 0, 1) - q, np.minimum(z - zb, rim_h - z) * np.sqrt(A / L2))
    e = np.maximum(np.maximum(disk(rim_h, rt), disk(zb, rb)), side)
    return 1 / (1 + np.exp(-np.clip(e / w, -40, 40))), (q < BASE_R + 0.01) & (z < zb + 0.03)


def _match(mask, g, c, rim_h, grow=0.0):
    """床の点 c にゴミ箱があるとした輪郭と mask の、(重なり, 重心のずれ（画素。右・下）) か None。"""
    H, W = mask.shape
    P = np.array([[c[0] + a, c[1] + b, z] for a in (-0.24, 0.24) for b in (-0.24, 0.24) for z in (0.06, rim_h + 0.02)]) @ g.R + g.foot
    u, v = g.fx * P[:, 0] / P[:, 2] + g.ppx, g.fy * P[:, 1] / P[:, 2] + g.ppy
    vv, uu = np.mgrid[int(max(0, v.min())):int(min(H, v.max() + 1)), int(max(0, u.min())):int(min(W, u.max() + 1))]
    vv, uu = vv.ravel(), uu.ravel()
    ray, h = np.stack([(uu - g.ppx) / g.fx, (vv - g.ppy) / g.fy, np.ones(uu.size)], -1) @ g.R.T, -float(g.foot @ g.n)
    hit, wide = _silhouette(ray, h, c, rim_h, grow)[0], _silhouette(ray, h, c, rim_h, 0.025)[0]
    # 当てはめで見なかった所（底の縁と駆動ベース。LED と金具が光る）は、合否でも見ない。前は見ていて、LED の光だけで不合格になった（2026-12-30）
    low = _soft(ray, h, c, rim_h, grow)[1]
    hit, m = hit & ~low, mask[vv, uu] & wide & ~low
    if not hit.any() or not m.any():
        return None
    return float(np.sum(hit & m) / max(1, np.sum(hit | m))), (float(uu[hit].mean() - uu[m].mean()), float(vv[hit].mean() - vv[m].mean()))


SCALE, SCALE_SD = 1.03, 0.02  # 物差し（Calib.scale）の見当。座標合わせの画 8 回で 1.02〜1.03、投げた缶の落ち方（重力）から 1.03〜1.04（2026-12-29）


def pose_fit(masks, odo_mm, intr, n, d, make_geom, rim_h=0.37, near=None, scale=SCALE, scale_sd=SCALE_SD):
    """何か所かの mask（dark_mask）と、そのときのオドメトリの位置から、カメラの高さ・傾き、座標合わせ、オドメトリの物差しを、いっしょに求める。
    Depth の距離は使わない（機体が動いた距離と、ゴミ箱の大きさだけが物差し）。輪郭の太り（画のにじみ、±4mm）も一緒に求める。
    n, d: 床の平面の初めの見込み（Depth の床）。make_geom: detect.Geom。near: 1 か所目のだいたいの中心（m。無ければ探す）。
    戻り値: dict(n, d, cal, iou=場所ごとの重なり, px=場所ごとの輪郭の重心のずれ（画素。右・下）, tilt, roll, grow, scale_sd, n_iter) か None。"""
    odo = np.asarray(odo_mm, float)
    n = np.asarray(n, float) / np.linalg.norm(n)
    g0 = make_geom(n, d, intr)
    cs = []
    seen = bins_find(masks, odo, g0, rim_h, scale) if near is None else None
    for i, m in enumerate(masks):
        c = np.asarray(near, float) if (near is not None and i == 0) else seen[i] if seen else bin_find(m, g0, rim_h)
        if c is None:
            return None
        cs.append(bin_silhouette(m, g0, rim_h, c, search=0.15, skip=(9, 9, 4))['c'])
        if cs[-1] is None:
            return None
    cal0, _ = fit_se2(odo, np.array(cs))
    fx, fy, px, py = intr['fx'], intr['fy'], intr['ppx'], intr['ppy']
    H, W = masks[0].shape

    def geom(p):
        t, ro = p[0], p[1]
        return make_geom(np.array([math.sin(ro), -math.cos(t) * math.cos(ro), -math.sin(t) * math.cos(ro)]), p[2], intr)

    def place(p):
        return Calib(p[3:5], p[5], scale=p[6])

    def rois(p, step):
        """場所ごとに見る範囲（ゴミ箱のまわり）の、光線・暗いか・画素。"""
        g, cal, out = geom(p), place(p), []
        for m, o in zip(masks, odo):
            c = cal.to_floor(o)
            P = np.array([[c[0] + a, c[1] + b, z] for a in (-0.24, 0.24) for b in (-0.24, 0.24) for z in (0.06, rim_h + 0.02)]) @ g.R + g.foot
            u, v = fx * P[:, 0] / P[:, 2] + px, fy * P[:, 1] / P[:, 2] + py
            vv, uu = np.mgrid[int(max(0, v.min())):int(min(H, v.max() + 1)):step, int(max(0, u.min())):int(min(W, u.max() + 1)):step]
            vv, uu = vv.ravel(), uu.ravel()
            out.append((np.stack([(uu - px) / fx, (vv - py) / fy, np.ones(uu.size)], -1), m[vv, uu].astype(float), uu, vv))
        return out

    def res(p, R, keep=None):
        g, cal, out, K = geom(p), place(p), [], []
        for i, ((ray, M, _, _), o) in enumerate(zip(R, odo)):
            a, b = _soft(ray @ g.R.T, p[2], cal.to_floor(o), rim_h, p[7])
            K.append(~b if keep is None else keep[i])  # 駆動ベースの所は比べない（傾きを出すあいだは固定）
            out.append((a - M) * K[-1])
        return np.concatenate(out), K

    p = np.array([math.asin(-n[2]), math.asin(n[0]), d, *cal0.c0, cal0.phi, scale, 0.0])
    p0 = p.copy()
    prior = np.array([0.3 / math.radians(3.0)] * 2 + [0.0] * 4 + [1 / scale_sd, 1 / 0.004]) / 0.7  # 0.7: 隣の画素はそろって間違うので、画素の重みを下げた分
    eps = np.array([0.001, 0.001, 0.003, 0.002, 0.002, 0.005, 0.003, 0.0005])
    lam, it = 1e-2, 0
    for step in (3, 2):  # 粗く合わせてから、細かく
        R = rois(p, step)
        for _ in range(15):
            it += 1
            r0, K = res(p, R)
            if sum(k.sum() for k in K) < 100 * len(K):
                return None
            J = np.stack([(res(p + e, R, K)[0] - res(p - e, R, K)[0]) / (2 * e.max()) for e in np.diag(eps)], 1)
            w = step * step / 4.0  # 間引いても、画の重みは同じ
            A, b, c0 = w * J.T @ J + np.diag(prior ** 2), w * J.T @ r0 + prior ** 2 * (p - p0), w * r0 @ r0 + ((prior * (p - p0)) ** 2).sum()
            for _ in range(8):
                q = p - np.linalg.solve(A + lam * np.diag(np.diag(A)), b)
                rq = res(q, R, K)[0]
                cq = w * rq @ rq + ((prior * (q - p0)) ** 2).sum()
                if cq < c0:
                    break
                lam *= 5
            else:
                break
            p, lam = q, max(lam / 5, 1e-7)
            if c0 - cq < 1e-4 * c0:
                break
    if not 0.5 < p[2] < 3.5 or not 0.85 < p[6] < 1.15:
        return None
    g, cal = geom(p), place(p)
    q = [_match(m, g, cal.to_floor(o), rim_h, p[7]) for m, o in zip(masks, odo)]
    if any(x is None for x in q):
        return None
    return dict(n=g.n, d=float(p[2]), cal=cal, iou=[x[0] for x in q], px=[x[1] for x in q], tilt=math.degrees(p[0]), roll=math.degrees(p[1]), grow=float(p[7]),
                scale_sd=float(np.sqrt(np.linalg.inv(A)[6, 6]) / 0.7), n_iter=it)


PX_OK, IOU_OK = 1.0, 0.90  # pose_fit の合否: 場所ごとの輪郭のずれ（画素）と重なり。正しい 14 回は 0.8 まで（1 か所滑った回だけ 1.3）・0.91 以上、1 か所を 5cm ずらすと 14 回とも 1.0 を超える（2026-12-30）


def pose_ok(r):
    return r is not None and max(math.hypot(*x) for x in r['px']) <= PX_OK and min(r['iou']) >= IOU_OK


def pose_gap(a, b, make_geom, intr, rim_h=0.37, reach=700):
    """2 つの pose_fit の答えで、画の同じ所を機体の座標に直したときの、いちばん大きな違い（mm）。家と、そのまわり reach（mm）の、口の高さで見る。"""
    ga, gb = make_geom(a['n'], a['d'], intr), make_geom(b['n'], b['d'], intr)
    out = []
    for x in (-reach, 0, reach):
        for y in (-reach, 0, reach):
            ray = gb.R @ (np.array([*a['cal'].to_floor((x, y)), rim_h]) @ ga.R + ga.foot)
            q = np.array([0.0, 0.0, b['d']]) + ray * (rim_h - b['d']) / ray[2]
            out.append(math.hypot(*(np.asarray(b['cal'].to_odo(q[:2])) - (x, y))))
    return max(out)


SAME_MM = 40.0  # 1 か所ずつ外した答えどうしが、これより違えば信じない


def pose_fit_drop(masks, odo_mm, intr, n, d, make_geom, rim_h=0.37, retry=None, **kw):
    """pose_fit をし、合わなければ、1 か所ずつ外して計算し直す（機体が滑った、人の影が入った、などが 1 か所だけのとき、始めからやり直さずに済む）。
    外す所を取り違えても、残りの 5 か所にうまく合ってしまうことがある（2026-12-30、8cm ずれて合格した）。だから全部の外し方を試し、合格した答えどうしが違えば、不合格にする。
    ふつうは Pi で 10 秒、計算し直すと 1 分ほど。retry: 計算し直す前に呼ぶ。戻り値: pose_fit の戻り値に、drop（外した番号か None）を足した物。"""
    r = pose_fit(masks, odo_mm, intr, n, d, make_geom, rim_h, **kw)
    if r is None or pose_ok(r) or len(masks) < 6:
        return r and dict(r, drop=None)
    if retry:
        retry()
    good = []
    for k in range(len(masks)):
        keep = [i for i in range(len(masks)) if i != k]
        q = pose_fit([masks[i] for i in keep], np.asarray(odo_mm, float)[keep], intr, n, d, make_geom, rim_h, **kw)
        if pose_ok(q):
            good.append(dict(q, drop=k))
    if not good or any(pose_gap(p, q, make_geom, intr, rim_h) > SAME_MM for i, p in enumerate(good) for q in good[:i]):
        return dict(r, drop=None)
    return min(good, key=lambda q: max(math.hypot(*x) for x in q['px']))


ROUGH_IOU, ROUGH_MM = 0.80, 40.0  # 粗い座標合わせの合否: 場所ごとの重なり（正しい 17 回は 0.87 以上）と、場所どうしの合わなさ（同じく 28mm まで）


def view_of(imgs, odo_mm):
    """撮れた所の画から、機体の無いときの明るさを出す。4 か所以上なら中央値、2〜3 か所なら明るいほう、1 か所なら暗い所を埋める。"""
    odo = np.asarray(odo_mm, float)
    u = [i for i in range(len(odo)) if all(math.hypot(*(odo[i] - odo[j])) > 50 for j in range(i))]
    return bright_view([imgs[i] for i in u]) if len(u) >= 4 else np.max([np.asarray(imgs[i], float) for i in u], 0) if len(u) > 1 else closed_view(imgs[0])


def few_fit(imgs, odo_mm, intr, n, d, make_geom, rim_h=0.37, scale=SCALE):
    """6 か所を回れないとき（狭い、何枚も人に隠れた）の、粗い座標合わせ。見えた所だけから求める。
    カメラの高さ・傾きは求めず、Depth の床 n, d（距離のずれ dq を直した物）をそのまま使う。物差しは scale。
    2 か所以上（20cm より離れた所）で見えれば、向きも出す。1 か所しか回っていなければ、機体の前は、カメラからまっすぐ遠ざかる向きとみる
    （本物の 17 回では、手で置いた向きはそこから −12〜+11°。投げる段で動けば、spot.py が直す）。
    imgs: 赤外線の画。戻り値: pose_fit と同じ形（used: 使った場所、gap: 場所どうしの合わなさ m、turned: 向きを測ったか）か None。"""
    odo, g = np.asarray(odo_mm, float), make_geom(n, d, intr)
    bright = view_of(imgs, odo)
    masks = [dark_mask(x, bright) for x in imgs]

    def far(k):
        return len(k) > 1 and max(math.hypot(*(odo[i] - odo[j])) for i in k for j in k) > 200
    alone = not far(range(len(odo)))
    maps, best = _bin_maps(masks, g, rim_h), None
    for phi in np.arange(-math.pi / 4, math.pi / 4, math.radians(4)):  # 機体の前は、カメラから遠ざかる向き（±45°）に置いてもらっている
        T, mv = _bin_moved(maps, odo, phi, scale)
        t = np.maximum(T - 0.45, 0).sum(0)  # 合わない所（人に隠れた、写っていない）は、引かずに数えない
        if best is None or t.max() > best[0]:
            top = t > t.max() - 0.02
            best = (t.max(), maps[2][top].mean(0), mv, np.nonzero(T[:, top].mean(1) > 0.5)[0])
    if best[0] <= 0:
        return None
    c, k = {}, []
    for i in best[3]:
        s = bin_silhouette(masks[i], g, rim_h, best[1] + best[2][i], search=0.15, skip=(9, 4, 1))
        q = None if s['c'] is None else _match(masks[i], g, s['c'], rim_h)
        if q and q[0] >= ROUGH_IOU:
            c[i] = s['c']
            k.append(i)
    # 互いに合う所が、いちばん多い組を使う（人の見間違いと、機体が途中で滑った所を外す）。何か所も回ったのに 1 か所しか合わなければ、使わない
    good, n_seen = [], len(k)
    for m in range(n_seen, 0, -1):
        for q in itertools.combinations(k, m):
            if not alone and not far(q):
                continue
            q = list(q)
            cal, res = fit_se2(odo[q] * scale, np.array([c[i] for i in q]), math.atan2(-c[q[0]][0], c[q[0]][1]) if alone else None)
            if res.max() < ROUGH_MM / 1000:
                good.append((q, cal, res))
        if good:
            break
    if not good or len(good[0][0]) * 2 < n_seen or len(good[0][0]) == 2 < n_seen and len(good) > 1:
        return None  # 合う所が半分に足りない、または 2 か所ずつの組がいくつもあって、どれが本当か決められない
    k, cal, res = max(good, key=lambda q: (max(q[0]), -q[2].max()))  # 同じ数なら、滑ったあとの（新しい所が入った）組
    cal = Calib(cal.c0, cal.phi, scale=scale)
    q = [_match(masks[i], g, cal.to_floor(odo[i]), rim_h) for i in k]
    if any(x is None for x in q):
        return None
    return dict(n=g.n, d=float(d), cal=cal, iou=[x[0] for x in q], px=[x[1] for x in q], tilt=math.degrees(math.asin(-g.n[2])), roll=math.degrees(math.asin(g.n[0])),
                grow=0.0, scale_sd=SCALE_SD, used=[int(i) for i in k], gap=float(res.max()), turned=not alone, drop=None)


def inv_shift(dq, u, v):
    """画素 (u, v) での、Depth の 1/距離 の余り（1/m）。dq = (a, b, c): a + b·x + c·y、x・y は画の真ん中が 0、端が ±1。"""
    return dq[0] + dq[1] * (np.asarray(u, float) - 424.0) / 424.0 + dq[2] * (np.asarray(v, float) - 240.0) / 240.0


def depth_fix(depth_m, n, d, intr, zr=(1.5, 3.3)):
    """床の画素で、Depth の 1/距離 と、床の平面までの 1/距離 の差を、画の上の 1 次式 dq に当てはめる（左右のカメラの向きのわずかなずれは、
    視差 = 1/距離 に一定の余りとして出る。2026-12-28 のカメラは、左で 14%・右で 6% 短かった）。
    戻り値: dict(dq, before=(5%, 50%, 95%)・after=直す前と後の Depth ÷ 平面, n) か None。"""
    H, W = depth_m.shape
    vv, uu = np.mgrid[0:H:3, 0:W:3]
    ray = np.stack([(uu - intr['ppx']) / intr['fx'], (vv - intr['ppy']) / intr['fy'], np.ones(uu.shape)], -1)
    pl = -d / np.minimum(ray @ np.asarray(n, float), -1e-6)
    m = depth_m[::3, ::3]
    q = m / pl
    ok = (m > 0) & (pl > zr[0]) & (pl < zr[1])
    if ok.sum() < 1000:
        return None
    med = float(np.median(q[ok]))
    ok &= np.abs(q - med) < 0.12
    u, v, y = uu[ok], vv[ok], 1 / m[ok] - 1 / pl[ok]
    A = np.stack([np.ones(len(u)), (u - 424.0) / 424.0, (v - 240.0) / 240.0], -1)
    w = np.ones(len(u), bool)
    for _ in range(8):
        c = np.linalg.lstsq(A[w], y[w], rcond=None)[0]
        e = np.abs(y - A @ c)
        w = e < 3 * 1.4826 * np.median(e[w]) + 1e-6
    after = 1 / (1 / m[ok] - A @ c) / pl[ok]
    return dict(dq=[float(x) for x in c], before=np.percentile(q[ok], [5, 50, 95]), after=np.percentile(after[w], [5, 50, 95]), n=int(w.sum()))
