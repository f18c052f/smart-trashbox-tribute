"""Pi で動かす、缶の検出と縁を通る所の予測（pyrealsense2 は使わず、numpy だけ）。

python3 detect.py replay <記録> --floor n0,n1,n2,d --bin r,f [--rim 0.37] [--cell 4] [--sim] [--out <結果.json>]
  記録をメモリに読み込み、カメラから届いたつもりで 1 枚ずつ処理して、段ごとの時間と、缶の列を出す（Pi でも開発PC でも動く）。
  --sim: 実際に動かすときのように、処理が間に合わなかった枚を落とす（受け取りに 1 枚 6ms かかるとして足す）。
  --out: 予測と缶の列を JSON に書く。

1 枚ごと:
  1. 半分に間引いた画像で、背景より 0.25m 以上手前の画素を出す。
  2. cell×cell のます目で数え、行ごとの連なり（ラン）をつないで塊に分ける。缶くらいの小さな塊だけ、元の画像のます目の範囲で
     距離（近いほうから 25%）と重心を取り、床の座標に直す（速い候補）。
  3. 缶をまだ決めていないあいだ: 候補を、直前 5 点から予想してつなぐ（track.py と同じ）。5 点以上（90 枚/秒なら 6 点以上）の列を、重み付きの当てはめ（下の D2）で
     落ちる物の軌跡に合うか、落ちる所がゴミ箱の近くかを確かめ、合えば缶と決める。
  4. 缶と決めたとき: 列の点を、取っておいた最近の画で出し直す（細かい飛び出しを消し、いちばん大きな塊だけ。track.py と同じ点になる）。
     最初の点より前の枚も、軌跡から画像の上の位置を予想し、その周りを全画素で探して、手から離れた缶の塊があれば足す。
  5. 缶と決めたあと: 画面全体の候補は探さず、軌跡から予想した所の周りだけを探して足し、前の枚の答えから 2 回だけ直して（D2）、
     縁を通る時刻と位置を出す。
予測の計算（D2）と点のばらつきの大きさは、投げた記録で計算のしかたを比べて決めた。
"""
import math
import sys
import time

import numpy as np

np.median(np.ones((2, 2)), axis=0)  # 起動して初めて使うとき、Pi で 33ms かかる（初めの投げが、そのぶん遅れていた）
G = 9.81
CAN_R = 0.033  # 缶の半径。見えている面から中心まで、光線の向きに足す
THR = 0.25  # 背景よりこれだけ手前なら「出た」
FAR = 4.0
K_DRAG = 0.30  # 空気抵抗の係数 k（1/m）。加速度 = (0, 0, −g) − k·|v|·v。飛ぶ物を見つけるまで（点が少なく、k がほとんど効かない）だけ使う
# 見つけたあとは、k も投げごとに軌跡から求める（fit）。缶は 0.22〜0.31、丸めた紙はもっと大きい。K0 ± K_SD は、点が少ないうちの見当（2026-12-29）
K0, K_SD, K_MAX = 0.40, 0.25, 2.0
BASE = 0.05  # D435 の左右のカメラの間（m）。視差（画素）= fx × BASE / 距離
# fit で見込む 1 点のばらつき（画素）。視差のほうは、1 枚ごと・続く枚でそろって出る分（SEC_SLOW 秒ほど続く）・投げごとの一定のずれ
SIG_UV, SIG_D, SIG_SLOW, SEC_SLOW, SIG_ALL = 3.0, 0.14, 0.30, 0.15, 0.25
NOISE_A, NOISE_U, NOISE_V = 0.0068, 2.31, 2.62  # 1 点のばらつき: 奥行き a·z²（m）、横・縦の画素
F_SCALE = 2.5  # soft_l1 の幅（ばらつきの何倍から外れ気味とみるか）
H = 1 / 30  # 軌跡の積分の刻み（RK4。あいだは 3 次で補う）


# ---- 床の座標とばらつき ----
class Geom:
    def __init__(self, n, d, intr):
        n = np.asarray(n, float)
        self.n = n / np.linalg.norm(n)
        self.foot = -d * self.n
        f = np.array([0.0, 0.0, 1.0]) - self.n[2] * self.n
        self.fwd = f / np.linalg.norm(f)
        self.right = np.cross(self.fwd, self.n)
        self.R = np.stack([self.right, self.fwd, self.n])  # 床の座標 = R @ (カメラの座標 − 真下の点)
        self.fx, self.fy, self.ppx, self.ppy = intr["fx"], intr["fy"], intr["ppx"], intr["ppy"]

    def fix(self, u, v, z):
        """Depth の距離のずれを直した距離（ここでは直さない。catch.FixGeom が直す）。"""
        return z

    def to_floor(self, u, v, z):
        rx, ry = (u - self.ppx) / self.fx, (v - self.ppy) / self.fy
        k = z + CAN_R / math.sqrt(rx * rx + ry * ry + 1)
        return self.R @ (np.array([rx * k, ry * k, k]) - self.foot)

    def to_floor_many(self, u, v, z):
        """to_floor と同じ。u, v, z は配列で、戻り値は (N, 3)。"""
        rx, ry = (u - self.ppx) / self.fx, (v - self.ppy) / self.fy
        k = z + CAN_R / np.sqrt(rx * rx + ry * ry + 1)
        return (np.stack([rx * k, ry * k, k], -1) - self.foot) @ self.R.T

    def project(self, X):
        """缶の中心の床の座標 → 見えている面の画素 (u, v) と奥行き z。"""
        P = self.R.T @ np.asarray(X, float) + self.foot
        P = P - P / np.linalg.norm(P) * CAN_R
        return self.fx * P[0] / P[2] + self.ppx, self.fy * P[1] / P[2] + self.ppy, float(P[2])

    def white(self, u, v, z):
        """床の座標の差 → ばらつきで割った差（奥行き、横の画素、縦の画素。3 つとも 1σ = 1）の行列。u, v, z は配列。"""
        rx, ry = (u - self.ppx) / self.fx, (v - self.ppy) / self.fy
        B = np.zeros((len(u), 3, 3))
        B[:, 0, 2] = 1 / (NOISE_A * z * z)
        B[:, 1, 0], B[:, 1, 2] = self.fx / z / NOISE_U, -rx * self.fx / z / NOISE_U
        B[:, 2, 1], B[:, 2, 2] = self.fy / z / NOISE_V, -ry * self.fy / z / NOISE_V
        return B @ self.R.T

    def white1(self, u, v, z):
        """white の 1 点だけの形（速い）。"""
        a, b = self.fx / z / NOISE_U, self.fy / z / NOISE_V
        return np.array(((0.0, 0.0, 1 / (NOISE_A * z * z)), (a, 0.0, -(u - self.ppx) / self.fx * a), (0.0, b, -(v - self.ppy) / self.fy * b))) @ self.R.T


# ---- 1 枚ごとの候補 ----
def runs(occ, conn8=False):
    """小さな bool の格子 occ の塊を、行ごとの連なり（ラン）を上下でつないで求める（conn8 なら斜めもつなぐ）。
    戻り値: ランの行・始め・終わり+1（list）と、ランごとの塊の番号。"""
    h, w = occ.shape
    p = np.zeros((h, w + 2), np.int8)
    p[:, 1:-1] = occ
    d = np.diff(p, axis=1)
    r0, c0 = np.nonzero(d == 1)
    c1 = np.nonzero(d == -1)[1]
    n = len(r0)
    rl, c0l, c1l = r0.tolist(), c0.tolist(), c1.tolist()
    if n == 0:
        return rl, c0l, c1l, []
    st = np.searchsorted(r0, np.arange(h + 2)).tolist()
    par = list(range(n))
    e = 1 if conn8 else 0

    def find(a):
        while par[a] != a:
            par[a] = par[par[a]]
            a = par[a]
        return a

    for r in range(h - 1):
        i, i1, j, j1 = st[r], st[r + 1], st[r + 1], st[r + 2]
        while i < i1 and j < j1:
            if c0l[i] < c1l[j] + e and c0l[j] < c1l[i] + e:
                a, b = find(i), find(j)
                if a != b:
                    par[max(a, b)] = min(a, b)
            if c1l[i] < c1l[j]:
                i += 1
            else:
                j += 1
    return rl, c0l, c1l, [find(i) for i in range(n)]


def blobs(occ):
    """4 近傍の塊ごとの [ます数, 縦の最小, 縦の最大+1, 横の最小, 横の最大+1]。"""
    rl, c0l, c1l, root = runs(occ)
    out = {}
    for i, a in enumerate(root):
        b = out.get(a)
        if b is None:
            out[a] = [c1l[i] - c0l[i], rl[i], rl[i] + 1, c0l[i], c1l[i]]
        else:
            b[0] += c1l[i] - c0l[i]
            b[1] = min(b[1], rl[i]); b[2] = max(b[2], rl[i] + 1)
            b[3] = min(b[3], c0l[i]); b[4] = max(b[4], c1l[i])
    return list(out.values())


def opening(m):
    """3×3 の opening（1〜2 画素の飛び出しを消す。外は 0 とみる。track.py の binary_opening と同じ）。"""
    h, w = m.shape
    p = np.zeros((h + 2, w + 2), bool)
    q = p.copy()
    p[1:-1, 1:-1] = m
    q[1:-1, 1:-1] = _tri(p, np.logical_and, h, w)
    return _tri(q, np.logical_or, h, w)


def _tri(p, op, h, w):
    """外側 1 画素を足した p の、3×3 の AND か OR（横 3 つ、縦 3 つの順にまとめる）。"""
    a = op(op(p[:, :-2], p[:, 1:-1]), p[:, 2:])
    return op(op(a[:-2], a[1:-1]), a[2:])


class Detector:
    WIN = 32  # 予想した位置の周りを探すときの窓の半分（画素）。缶は 1.8m 先で幅 16・高さ 29 画素

    def __init__(self, bg, scale, geom, cell=4, min_cnt=2):
        """bg: 背景の Depth（元の大きさ、Depth の単位）。cell: 半分の画像の上のます目の大きさ。"""
        self.sc, self.g, self.cell, self.min_cnt = scale, geom, cell, min_cnt
        far, thr = int(FAR / scale), int(THR / scale)
        bg = bg.astype(np.int32)
        lim = np.where(bg == 0, far, np.minimum(bg - thr, far)).clip(0, 65535).astype(np.uint16)
        self.lim = lim  # これより近ければ「出た」（元の大きさ）
        self.lim2 = np.ascontiguousarray(lim[::2, ::2])
        H2, W2 = self.lim2.shape
        self.gh, self.gw = H2 // cell, W2 // cell
        self.lim2m = np.where(self.lim2 > 0, self.lim2 - 1, 0).astype(np.uint16)  # 0 < z < lim は、符号なしの z − 1 < lim − 1 と同じ（比べるのが 1 回で済む）
        self.fg, self.zm = np.empty((H2, W2), bool), np.empty((H2, W2), np.uint16)  # 使い回す場所
        self.max_cells = int(12 * (8 / cell) ** 2)  # 人などの大きな塊を外す（8×8 のます目で 12 ます）

    def _cells(self, f2):
        """半分の画像 f2 の、ます目ごとの「出た」画素の数。self.fg に画素ごとの真偽を残す。"""
        c, gh, gw = self.cell, self.gh, self.gw
        np.subtract(f2, 1, out=self.zm)
        np.less(self.zm, self.lim2m, out=self.fg)
        if c == 4 and self.fg.shape[1] == gw * 4:  # 横の 4 画素を 1 つの整数とみて足す（reshape して sum するより 10 倍ほど速い）
            w = self.fg[:gh * 4].view(np.uint32)
            return ((w[0::4] + w[1::4] + w[2::4] + w[3::4]) * np.uint32(0x01010101)) >> np.uint32(24)
        return self.fg[:gh * c, :gw * c].reshape(gh, c, gw, c).sum(axis=(1, 3))

    def candidates(self, frame):
        """速い候補: (床の座標 X, u, v, z, 窓)。窓は元の画像の (v0, v1, u0, u1)。
        半分の画像のまま、全部の塊をまとめて計算する。塊を 1 つずつ元の画像で測ると、壁や寝具のちらつきで 1 枚に 40〜60 個の塊が出る部屋では
        Pi で 10ms かかった（2026-12-28）。粗い点でも、つなぐのには足りる（缶と決めたときに measure で出し直す）。条件は _point と同じ。"""
        f2 = frame[::2, ::2]
        cnt = self._cells(f2)
        rl, c0l, c1l, root = runs(cnt >= self.min_cnt)
        n = len(rl)
        if n == 0:
            return []
        r, a0, L, lab = np.array(rl), np.array(c0l), np.array(c1l), np.array(root)
        L -= a0
        run = np.bincount(lab, L, n)[lab] <= self.max_cells  # 人などの大きな塊を外す
        # ます目ごとに: 縦 ci、横 cj、塊の番号 lb
        r, a0, L, lab = r[run], a0[run], L[run], lab[run]
        if len(r) == 0:
            return []
        e = np.cumsum(L)
        ci, lb = np.repeat(r, L), np.repeat(lab, L)
        cj = np.arange(e[-1]) - np.repeat(e - L - a0, L)
        m = np.bincount(lb, cnt[ci, cj], n)[lb] >= 5
        ci, cj, lb = ci[m], cj[m], lb[m]
        if len(ci) == 0:
            return []
        # 画素ごとに: 半分の画像の縦 y、横 x、奥行き d、塊の番号 q。塊ごとに、奥行きの順に並べる
        c, gh, gw = self.cell, self.gh, self.gw
        kk, dy, dx = np.nonzero(self.fg[:gh * c, :gw * c].reshape(gh, c, gw, c)[ci, :, cj])
        y, x, q = ci[kk] * c + dy, cj[kk] * c + dx, lb[kk]
        d = f2[y, x]
        o = np.argsort(q * 65536 + d)
        y, x, q, d = y[o], x[o], q[o], d[o]
        st = np.r_[0, np.nonzero(np.diff(q))[0] + 1]
        px = np.diff(np.r_[st, len(q)])
        z = d[st + (px - 1) // 4] * self.sc  # 近いほうから 25%
        x0, x1, y0, y1 = (f.reduceat(g, st) for g in (x, y) for f in (np.minimum, np.maximum))
        w, h = 2 * (x1 - x0 + 1), 2 * (y1 - y0 + 1)
        sz = 4 * px * (z / 1.85) ** 2
        ok = (sz >= 40) & (sz <= 1200) & (np.maximum(h, w) <= 4 * np.minimum(h, w) + 4)  # 後のほうは、人の腕の細長いかけら
        if not ok.any():
            return []
        u, v = 2.0 * np.add.reduceat(x, st) / px + 0.5, 2.0 * np.add.reduceat(y, st) / px + 0.5
        X = self.g.to_floor_many(u, v, z)
        ok &= (X[:, 2] >= 0.2) & (X[:, 1] > 1.0) & (X[:, 1] < 2.7)
        s = 2 * c
        return [(X[i], float(u[i]), float(v[i]), float(z[i]),
                 (max(int(y0[i]) // c * s - 2, 0), (int(y1[i]) // c + 1) * s + 2, max(int(x0[i]) // c * s - 2, 0), (int(x1[i]) // c + 1) * s + 2))
                for i in np.nonzero(ok)[0].tolist()]

    def _point(self, sub, vv, uu, u0, v0):
        """塊の画素 → (X, u, v, z)。缶らしくなければ None。"""
        npx = len(vv)
        if npx < 20:
            return None
        vals = sub[vv, uu]
        k = (npx - 1) // 4
        z = float(np.partition(vals, k)[k]) * self.sc  # 近いほうから 25%
        s = (z / 1.85) ** 2
        if not (40 <= npx * s <= 1200):
            return None
        hgt, wid = int(vv.max() - vv.min()) + 1, int(uu.max() - uu.min()) + 1
        if max(hgt, wid) > 4 * min(hgt, wid) + 4:
            return None  # 人の腕の細長いかけら
        u, v = float(uu.mean()) + u0, float(vv.mean()) + v0
        X = self.g.to_floor(u, v, z)
        if X[2] < 0.2 or not (1.0 < X[1] < 2.7):
            return None
        return X, u, v, z

    def measure(self, frame, box, near=None):
        """窓の中で、細かい飛び出しを消して（3×3 の opening）塊に分け（斜めもつなぐ）、缶の点 (X, u, v, z) を出す（track.py と同じ点）。
        near が None なら、いちばん大きな塊。(u, v) なら、窓の縁に触れない塊のうち、そこにいちばん近いもの（手とつながっている缶は縁に触れる）。"""
        H, W = frame.shape
        v0, v1, u0, u1 = max(box[0], 0), min(box[1], H), max(box[2], 0), min(box[3], W)
        if v1 - v0 < 3 or u1 - u0 < 3:
            return None
        sub = frame[v0:v1, u0:u1]
        m = opening((sub > 0) & (sub < self.lim[v0:v1, u0:u1]))
        rl, c0l, c1l, root = runs(m, conn8=True)
        if not root:
            return None
        h, w = m.shape
        # 窓の縁（画面の縁と重なる辺は除く。缶が画面の縁にかかっても、手とつながっているとはみない）
        et, eb, el, er = (0 if box[0] >= 0 else -1), (h - 1 if box[1] <= H else -1), (0 if box[2] >= 0 else -1), (w if box[3] <= W else -1)
        st = {}
        for i, a in enumerate(root):
            L = c1l[i] - c0l[i]
            b = st.get(a)
            edge = rl[i] == et or rl[i] == eb or c0l[i] == el or c1l[i] == er
            if b is None:
                st[a] = [L, L * rl[i], L * (c0l[i] + c1l[i] - 1) / 2, edge]
            else:
                b[0] += L; b[1] += L * rl[i]; b[2] += L * (c0l[i] + c1l[i] - 1) / 2; b[3] = b[3] or edge
        if near is None:
            best = max(st, key=lambda a: st[a][0])
        else:
            nu, nv = near[0] - u0, near[1] - v0
            ok = [a for a, b in st.items() if not b[3] and b[0] >= 20]
            if not ok:
                return None
            best = min(ok, key=lambda a: (st[a][2] / st[a][0] - nu) ** 2 + (st[a][1] / st[a][0] - nv) ** 2)
        sel = [i for i, a in enumerate(root) if a == best]
        r = np.array([rl[i] for i in sel]); a0 = np.array([c0l[i] for i in sel]); L = np.array([c1l[i] - c0l[i] for i in sel])
        vv = np.repeat(r, L)
        uu = np.arange(L.sum()) - np.repeat(np.cumsum(L) - L, L) + np.repeat(a0, L)
        return self._point(sub, vv, uu, u0, v0)

    def size(self, frame, u, v, z):
        """点 (u, v, z) の周りの、同じ奥行き（±0.15m）の「出た」画素の数を、1.85m 先での数に直したもの。"""
        w = int(24 * 1.85 / z)
        v0, u0 = max(int(v) - w, 0), max(int(u) - w, 0)
        sub = frame[v0:int(v) + w, u0:int(u) + w]
        lo, hi = int((z - 0.15) / self.sc), int((z + 0.15) / self.sc)
        return int(((sub > lo) & (sub < hi) & (sub < self.lim[v0:int(v) + w, u0:int(u) + w])).sum()) * (z / 1.85) ** 2

    def around(self, frame, u, v, z):
        """画素 (u, v)・距離 z の物のまわり 5〜13cm のうち、同じ距離（±0.3m）の物が写っている割合（0〜1）。"""
        r0, r1 = 0.05 * self.g.fx / z, 0.13 * self.g.fx / z
        v0, u0 = max(0, int(v - r1)), max(0, int(u - r1))
        S = frame[v0:int(v + r1) + 1, u0:int(u + r1) + 1] * self.sc
        q = np.hypot(np.arange(v0, v0 + S.shape[0])[:, None] - v, np.arange(u0, u0 + S.shape[1])[None, :] - u)
        m = (q > r0) & (q < r1)
        return float((np.abs(S[m] - z) < 0.30).mean()) if m.any() else 0.0  # Depth の無い画素（0）は z − 0 が大きいので入らない

    def near(self, frame, X):
        """床の座標 X の缶が写っていそうな所の周りを探す。"""
        u, v, _ = self.g.project(X)
        if not (0 <= u < frame.shape[1] and 0 <= v < frame.shape[0]):
            return None
        W = self.WIN
        return self.measure(frame, (int(v) - W, int(v) + W, int(u) - W, int(u) + W), near=(u, v))


# ---- 軌跡（空気抵抗あり）と、重み付きの当てはめ（D2）----
def rk4(x0, x1, x2, v0, v1, v2, k, h, bx=0.0, by=0.0, bz=-G):
    """bx・by・bz: 空気抵抗のほかに、いつも掛かる加速度（重力と、回りながら飛ぶ物の曲がり）。"""
    hh, h6 = h / 2, h / 6
    q = k * math.sqrt(v0 * v0 + v1 * v1 + v2 * v2)
    a0, a1, a2 = bx - q * v0, by - q * v1, bz - q * v2
    b0, b1, b2 = v0 + hh * a0, v1 + hh * a1, v2 + hh * a2
    q = k * math.sqrt(b0 * b0 + b1 * b1 + b2 * b2)
    c0, c1, c2 = bx - q * b0, by - q * b1, bz - q * b2
    d0, d1, d2 = v0 + hh * c0, v1 + hh * c1, v2 + hh * c2
    q = k * math.sqrt(d0 * d0 + d1 * d1 + d2 * d2)
    e0, e1, e2 = bx - q * d0, by - q * d1, bz - q * d2
    f0, f1, f2 = v0 + h * e0, v1 + h * e1, v2 + h * e2
    q = k * math.sqrt(f0 * f0 + f1 * f1 + f2 * f2)
    g0, g1, g2 = bx - q * f0, by - q * f1, bz - q * f2
    return (x0 + h6 * (v0 + 2 * b0 + 2 * d0 + f0), x1 + h6 * (v1 + 2 * b1 + 2 * d1 + f1), x2 + h6 * (v2 + 2 * b2 + 2 * d2 + f2),
            v0 + h6 * (a0 + 2 * c0 + 2 * e0 + g0), v1 + h6 * (a1 + 2 * c1 + 2 * e1 + g1), v2 + h6 * (a2 + 2 * c2 + 2 * e2 + g2))


def acc(b):
    return (0.0, 0.0, -G) if b is None else (float(b[0]), float(b[1]), float(b[2]) - G)


def nodes(s, n, h, k=None, b=None):
    """b: 曲がり（m/s²。床の座標の 3 つ。無ければ 0）。"""
    k, a = K_DRAG if k is None else k, acc(b)
    y = tuple(float(q) for q in s)
    out = [y]
    for _ in range(n):
        y = rk4(*y, k, h, *a)
        out.append(y)
    return np.array(out)


def interp(Y, h, sn):
    j = np.clip(np.floor(sn).astype(int), 0, len(Y) - 2)
    t = sn - j
    t2, t3 = t * t, t * t * t
    return ((2 * t3 - 3 * t2 + 1)[:, None] * Y[j, :3] + ((t3 - 2 * t2 + t) * h)[:, None] * Y[j, 3:]
            + (-2 * t3 + 3 * t2)[:, None] * Y[j + 1, :3] + ((t3 - t2) * h)[:, None] * Y[j + 1, 3:])


def sens(Y, h, k=None):
    """節ごとの ∂位置/∂初めの速さ。J は区間のまんなかの速さで一定とみる。"""
    k = K_DRAG if k is None else k
    v = 0.5 * (Y[:-1, 3:] + Y[1:, 3:])
    s = np.linalg.norm(v, axis=1)[:, None, None]
    J = -k * h * (s * np.eye(3) + v[:, :, None] * v[:, None, :] / np.maximum(s, 1e-9))
    J2 = J @ J
    I = np.eye(3)
    E, Fm = I + J + J2 / 2 + J2 @ J / 6, h * (I + J / 2 + J2 / 6)
    Pxv = np.zeros((len(Y), 3, 3))
    Pvv = I
    for j in range(len(Y) - 1):
        Pxv[j + 1] = Pxv[j] + Fm[j] @ Pvv
        Pvv = E[j] @ Pvv
    return Pxv


def init_ballistic(tt, X):
    """抵抗なしの当てはめ（式で解ける）。時刻 tt[0] の位置と速さ。"""
    t = tt - tt[0]
    A = np.stack([np.ones_like(t), t], 1)
    Y = X.copy()
    Y[:, 2] += 0.5 * G * t * t
    c = np.linalg.lstsq(A, Y, rcond=None)[0]
    return np.r_[c[0], c[1]]


def gn(s, tt, X, M, iters):
    """時刻 tt[0] の位置と速さ s を、重み付き・soft_l1 の最小二乗でガウス・ニュートン法により iters 回直す。
    戻り値: (s, 最後の白くした残差 (N, 3), s の不確かさ（6×6 の共分散。1 点のばらつきが NOISE_* のとおりとして）)。"""
    sn = (tt - tt[0]) / H
    n = max(1, math.ceil(sn[-1] - 1e-9))
    j = np.clip(np.floor(sn).astype(int), 0, n - 1)
    f = sn - j
    f2, f3, a = f * f, f * f * f, f[:, None, None]
    B = np.stack([2 * f3 - 3 * f2 + 1, (f3 - 2 * f2 + f) * H, -2 * f3 + 3 * f2, (f3 - f2) * H], 1)[:, None]  # interp と同じ 3 次の重み
    jj, N = np.stack([j, j + 1], 1), len(tt)
    r = J = None
    for it in range(iters):
        Y = nodes(s, n, H)
        r = (M @ ((B @ Y.reshape(-1, 2, 3)[jj].reshape(N, 4, 3))[:, 0] - X)[:, :, None]).reshape(-1)
        if it == 0:  # 傾きは少ししか変わらないので、初めの物を使い続ける（落ちる所の差は 1mm 未満。Pi で 1 回 0.4〜0.6ms）
            Pxv = sens(Y, H)
            J = np.concatenate([M, M @ ((1 - a) * Pxv[j] + a * Pxv[j + 1])], 2).reshape(-1, 6)
        w = 1 / np.sqrt(1 + (r / F_SCALE) ** 2)
        A = J.T @ (J * w[:, None]) + 1e-9 * np.eye(6)
        if not math.isfinite(A.sum()) or np.abs(s[3:]).max() > 50:  # 落ちる物ではない列で、計算があふれた
            return np.full(6, np.nan), np.full_like(X, np.nan), np.eye(6)
        s = s - np.linalg.solve(A, J.T @ (w * r))
    return s, r.reshape(-1, 3), np.linalg.inv(A)


class Noise:
    """視差のずれは続く枚でそろって出る。それを、ばらばらの 1σ に直す行列 W（下三角）。点が後ろに足されたときは、行を足すだけで済む。"""

    def __init__(self):
        self.t, self.W = np.empty(0), np.empty((0, 0))

    def get(self, t):
        n = len(self.t)
        if n > len(t) or not np.array_equal(self.t, t[:n]):
            n = 0
        if n == 0:
            C = SIG_SLOW ** 2 * np.exp(-np.abs(t[:, None] - t) / SEC_SLOW) + SIG_ALL ** 2 + SIG_D ** 2 * np.eye(len(t))
            self.W = np.linalg.inv(np.linalg.cholesky(C))
        for i in range(n or len(t), len(t)):
            a = self.W @ (SIG_SLOW ** 2 * np.exp(-np.abs(t[:i] - t[i]) / SEC_SLOW) + SIG_ALL ** 2)
            d = math.sqrt(SIG_SLOW ** 2 + SIG_ALL ** 2 + SIG_D ** 2 - float(a @ a))
            W = np.zeros((i + 1, i + 1))
            W[:i, :i], W[i, :i], W[i, i] = self.W, -(a @ self.W) / d, 1 / d
            self.W = W
        self.t = t.copy()
        return self.W


def fit(g, s, k, noise, t, u, v, z, iters):
    """時刻 t[0] の位置と速さ s と、空気抵抗 k を、画素の位置（u, v）と視差（1/距離）から、最小二乗で求める。
    ゴミの種類を決めない: k は K0 ± K_SD を弱い重しにして、軌跡の曲がり方から出す。視差のずれは続く枚でそろうので、その分だけ弱く効かせる（noise）。
    戻り値: (s, k, 7×7 の共分散, 終わりのほうの点の、1/距離 の余り（測った値 − 軌跡）) か None。"""
    fB, n = g.fx * BASE, len(t)
    d, W = fB / g.fix(u, v, z), noise.get(t)
    sn = (t - t[0]) / H
    m = max(1, math.ceil(sn[-1] - 1e-9))
    j = np.clip(np.floor(sn).astype(int), 0, m - 1)
    a = (sn - j)[:, None, None]
    J = None
    for _ in range(iters):
        Y = nodes(s, m, H, k)
        X = interp(Y, H, sn)
        P = X @ g.R + g.foot
        P = P - P / np.sqrt((P * P).sum(1))[:, None] * CAN_R
        iz = 1 / P[:, 2]
        x, y = P[:, 0] * iz, P[:, 1] * iz
        r = np.concatenate([(g.fx * x + g.ppx - u) / SIG_UV, (g.fy * y + g.ppy - v) / SIG_UV, W @ (fB * iz - d)])
        if J is None:  # 傾きは、初めの物を使い続ける（gn と同じ）
            Pxv = sens(Y, H, k)
            dk = (interp(nodes(s, m, H, k + 0.02), H, sn) - X) / 0.02
            Jx = np.concatenate([np.broadcast_to(np.eye(3), (n, 3, 3)), (1 - a) * Pxv[j] + a * Pxv[j + 1], dk[:, :, None]], 2)
            Jc = g.R.T @ Jx  # カメラの座標で
            J = np.concatenate([(g.fx * iz / SIG_UV)[:, None] * (Jc[:, 0] - x[:, None] * Jc[:, 2]),
                                (g.fy * iz / SIG_UV)[:, None] * (Jc[:, 1] - y[:, None] * Jc[:, 2]),
                                W @ (-(fB * iz * iz)[:, None] * Jc[:, 2])])
        w = 1 / np.sqrt(1 + r * r)  # 画素の位置だけ、外れた点を弱める
        w[2 * n:] = 1.0
        A, b = J.T @ (J * w[:, None]) + 1e-9 * np.eye(7), J.T @ (w * r)
        A[6, 6] += 1 / K_SD ** 2
        b[6] += (k - K0) / K_SD ** 2
        cov = np.linalg.inv(A)
        q = cov @ b
        s, k = s - q[:6], min(K_MAX, max(0.0, k - float(q[6])))
        if not np.isfinite(s).all() or np.abs(s[3:]).max() > 50:
            return None
    return s, k, cov, float(np.median((d / fB - iz)[-7:]))


def spread(s, t_s, k, cov, rim, b=None):
    """fit の共分散 cov（7×7。曲がり b も求めたときは 10×10）から、高さ rim を通る所の不確かさ（2×2、m²）。"""
    tc, L = cross(s, t_s, rim, k=k, b=b)
    if L is None:
        return None
    T = tc - t_s
    m = max(1, math.ceil(T / H - 1e-9))
    Y = nodes(s, m, T / m, k, b)
    vz = max(0.5, -Y[-1, 5])
    D = np.hstack([np.eye(3), sens(Y, T / m, k)[-1]])  # 縁を通る時刻での位置の、初めの位置と速さへの傾き（抵抗も入れる。抜くと、広がりが 1.6 倍に出る）
    J = np.zeros((2, len(cov)))
    J[:, :6] = D[:2] + np.outer(Y[-1, 3:5] / vz, D[2])
    if len(cov) == 10:
        J[:, 7:] = 0.5 * T * T * np.array([[1, 0, Y[-1, 3] / vz], [0, 1, Y[-1, 4] / vz]])
    q = cross(s, t_s, rim, k=k + 0.03, b=b)[1]
    if q is not None:
        J[:, 6] = (q[:2] - L[:2]) / 0.03
    return J @ cov @ J.T


def state_at(s, t_s, t, k=None, b=None):
    """時刻 t_s の位置と速さ s から、時刻 t（前でも後でも）の位置と速さ。"""
    dt = t - t_s
    if abs(dt) < 1e-9:
        return np.asarray(s, float)
    n = max(1, math.ceil(abs(dt) / H - 1e-9))
    return nodes(s, n, dt / n, k, b)[-1]


def cross(s, t_s, rim, t_max=3.0, k=None, b=None):
    """下りで高さ rim を通る時刻と位置。"""
    k, ac = K_DRAG if k is None else k, acc(b)
    y = tuple(float(q) for q in s)
    t = t_s
    for _ in range(int(t_max / H)):
        yn = rk4(*y, k, H, *ac)
        if yn[5] < 0 and yn[2] < rim <= y[2]:
            a = (y[2] - rim) / (y[2] - yn[2])
            for _ in range(3):
                t2, t3 = a * a, a * a * a
                z = (2 * t3 - 3 * t2 + 1) * y[2] + (t3 - 2 * t2 + a) * H * y[5] + (-2 * t3 + 3 * t2) * yn[2] + (t3 - t2) * H * yn[5]
                dz = (6 * t2 - 6 * a) * y[2] + (3 * t2 - 4 * a + 1) * H * y[5] + (-6 * t2 + 6 * a) * yn[2] + (3 * t2 - 2 * a) * H * yn[5]
                a -= (z - rim) / dz
            t2, t3 = a * a, a * a * a
            c = (2 * t3 - 3 * t2 + 1, (t3 - 2 * t2 + a) * H, -2 * t3 + 3 * t2, (t3 - t2) * H)
            return t + a * H, np.array([c[0] * y[i] + c[1] * y[i + 3] + c[2] * yn[i] + c[3] * yn[i + 3] for i in range(3)])
        y, t = yn, t + H
    return None, None


# ---- つなぐ・缶を決める・予測する ----
class Tracker:
    GATE = 0.10  # つなぐときに許すずれ（m）。抜けた枚 1 枚ごとに 0.03 足す（track.py と同じ）
    # 枚の数で決めている値は 60 枚/秒のとき。__init__ で、いまの枚/秒に合わせて伸ばす（FRAMES）
    MAX_MISS = 3
    N_SEL = 5  # 缶かどうかを確かめる点の数（60 枚/秒で 67ms ぶん。4 点だと、記録の 2 か所で体のかけらを拾った）
    N_SEL_90 = 5  # 90 枚/秒のとき（44ms ぶん。体の記録と投げの記録を、置き場を変えて 255 通り流しても、体のかけらを拾わなかった。2026-12-29）
    PRE = 2  # 探しているあいだ、見込みのある列の点を 1 枚につきこれだけ先に出し直しておく（決めた枚の計算を短くする。Pi で 1 点 1.5ms）
    SEL_RMS = 1.5  # 白くした残差の RMS がこれ以下なら、落ちる物の軌跡に合う（缶は 0.3〜1.2）
    SEL_V = 1.5  # 速さ（m/s）がこれ以上（缶は 2.3〜3.4）
    # 次の 3 つは、家から離れたゴミ箱自身（背景と違って見える。高さは縁の辺り）を缶と間違えて追いかけたため（2026-12-28）
    SEL_UP = 0.25  # 列のいちばん高い点が、縁よりこれ以上高い（m。缶は 1.2 以上、間違いは 0.15 以下だった）
    SEL_MOVE = 1.0  # 列の始めと終わりの点から出した、実際に動いた速さ（m/s。缶は 2.2 以上。頂点の近くで見つけると横の速さだけになる）
    SEL_MM = 0.12  # 列の始めと終わりの点が、これより離れている（m）
    SEL_LEFT = 0.1  # 縁を通るまでの残り（s）。これより短いと、見つけても間に合わない
    # 次の 4 つは、投げる人の腕や体の一部を缶と間違えないため（決めたあと、点を出し直してから見る。2026-12-28 の画で、背景をいろいろに変えて決めた）
    SEL_SIZE = (55, 900)  # 大きさ（size の中央値。缶は 220〜500、端から見えるときや一部が欠けたときは 86〜140、直径 5cm の玉は 55 以上。腕のかけらは 50〜210 で、ほかの条件で外れる）
    SEL_VH = 1.1  # 横の速さ（m/s）がこれ以上。高くほぼ真上に投げた缶は 0.3〜1.0 しかないので（2026-12-28 の 1 投）、
    SEL_CLEAR = 0.05  # まわりの割合（下の SEL_RING）がこれ以下で、縁より SEL_HIGH（m）以上高い所を通っていれば、遅くてもよい
    SEL_HIGH = 0.9
    SEL_TOP, SEL_VZ = 40, 1.2  # 画の上の端から SEL_TOP 画素以内で見つけた列は、縦の速さ（m/s）が SEL_VZ 以上のときだけ缶とみる（天井のちらつきは動かない。2026-12-29）
    SEL_RMS2 = 1.2  # 出し直した点の、白くした残差の RMS（缶は 0.3〜0.8）
    SEL_WAIT = 1  # 確かめてだめだった列は、これだけ枚がたってから確かめ直す（3 にしていたときより、合図が最大 67ms 早い投げがある）
    SEL_FAIL = 1  # 出し直せなかった点の数
    SEL_TAIL = 8  # 列全体が軌跡に合わないとき、最後のこれだけの点でも確かめる（列の始めに、手を離す前の動きが混ざると、全体ではいつまでも合わない）
    SEL_RING = 0.12  # 缶のまわり 5〜13cm に、缶と同じ距離（±0.3m）の物が写っている割合（点の中央値）。飛んでいる缶は 0〜0.04、
    # 歩く人・しゃがむ頭・払う腕は、体が続いているので 0.21 以上だった（2026-12-28 の画）
    REACH = 1.2  # 落ちる所がゴミ箱からこれ以内（m）。受けられる ±0.7m に、6 点の予測の誤差を足した幅
    BACK = 8  # 缶と決めたとき、最初の点より何枚前まで探すか
    BACK_MISS = 2  # 前へ探すとき、続けてこれだけ見つからなければやめる
    RING = 20  # 取っておく最近の画の枚数
    GATE_CAN = 11.34  # 缶を決めたあと、予想からのずれ（下の _dist2）がこれ以下の点を足す（χ² 3 自由度の 99%）
    DRIFT = 0.03  # 予想のずれ（m、1σ）に DRIFT × 飛んだ時間² を足す（回りながら飛ぶ物は、軌跡が式から少し外れる）
    SIG0 = 0.01  # 予想のずれの下限（m、1σ）。少ない点で当てはめた直後の予想の不確かさ
    COV_K = 4.0  # 当てはめの不確かさを何倍に見るか（分散で）
    GATE_A = 1.7  # 追うとき、奥行きのばらつきを NOISE_A の何倍とみるか（続く枚でそろうずれが、ゆっくり変わる分）
    GATE_BACK = 25.0  # 前へ探すとき（ずれは足さない）。数点の軌跡を前へ延ばした分の誤差を見込んで広く
    LOST = 6  # 缶の点がこれだけ続けて無ければ、別の缶も探し始める（前の予想は残す）
    HOLD = 45  # 缶の点がこれだけ続けて無ければ終わり。飛んでいる缶は、Depth が 10 枚ほど続けて抜けることがある（2026-12-28 は 29 投のうち 6 投）。
    # 6 枚で終わりにしていたときは、同じ缶を別の缶として見つけ直し、当たらない初めの予測へ機体が振られた

    FRAMES = ("MAX_MISS", "SEL_WAIT", "SEL_TAIL", "BACK", "BACK_MISS", "RING", "LOST", "HOLD")

    def __init__(self, geom, det, rim, bin_xy, fps=60):
        """bin_xy: ゴミ箱（移動体）の床の上の位置 (r, f)。fps: カメラの枚/秒。"""
        self.k_fps = fps / 60
        if fps > 75:
            self.N_SEL = self.N_SEL_90
            for k in self.FRAMES:
                setattr(self, k, round(getattr(self, k) * self.k_fps))
        self.g, self.det, self.rim, self.bin = geom, det, rim, np.asarray(bin_xy, float)
        self.ring = []  # 最近の枚: (枚, 時刻, 画)
        self.mode = None
        self.t_got = None  # 前の枚の時刻
        self.tracks = []  # 缶を決める前の列: dict(p=[(枚, 時刻, X, u, v, z, 窓)], a=予想の位置, b=速さ, t=最後の時刻, f=最後の枚)
        self.can = None  # 缶の列: dict(p=点, s=時刻 t_s の位置と速さ, t_s, k=空気抵抗, sel=(決めた枚, 時刻, 残差))
        self.done = []  # 終わった缶の列
        self.pred = None  # 最新の予測 (最後の点の時刻, 縁を通る時刻, 位置)

    def update(self, fi, t, frame):
        """1 枚ぶん。戻り値は最新の予測 (最後の点の時刻, 縁を通る時刻, 位置) か None。self.mode は、この枚で何をしたか。"""
        if t == self.t_got:  # 前の枚と同じ時刻の画（カメラが同じ画を 2 回渡した）は、点を足さない
            return self.pred if self.can is not None else None
        self.t_got = t
        if self.can is None:  # 探す: 画面全体の候補をつなぎ、缶を決める
            cands = self.det.candidates(frame)
            self._keep(fi, t, frame)
            self._link(fi, t, cands)
            self._select(fi, t)
            self.mode = "select" if self.can is not None else "search"
            if self.can is None:
                self._premeasure(fi)
        else:  # 追う: 予想した所の周りだけを探す
            self._keep(fi, t, frame)
            self._follow(fi, t, frame)
            self.mode = "follow"
            if self.can is not None and fi - self.can["p"][-1][0] > self.LOST:
                self._other(fi, t, frame)
        return self.pred if self.can is not None else None

    def _other(self, fi, t, frame):
        """缶の点がしばらく無いとき、予想した所で待ちながら、画面全体で別の缶も探す。見つかれば、そちらに替える。"""
        old, pred = self.can, self.pred
        self._link(fi, t, self.det.candidates(frame))
        self._select(fi, t)
        if self.can is None:  # 確かめてだめだった
            self.can, self.pred = old, pred
        elif self.can is not old:
            self.done.append(old)

    def _keep(self, fi, t, frame):
        self.ring.append((fi, t, frame))
        if len(self.ring) > self.RING:
            self.ring.pop(0)

    # 缶を決める前: 直前 5 点からの予想でつなぐ（数が少ないので、numpy を使わずに計算するほうが Pi では速い）
    def _link(self, fi, t, cands):
        live = [tr for tr in self.tracks if 0 < fi - tr["f"] <= self.MAX_MISS]
        live.sort(key=lambda tr: len(tr["p"]), reverse=True)
        C = [c[0].tolist() for c in cands]
        used = set()
        for tr in live:
            gapf = fi - tr["f"]
            dt = t - tr["t"]
            a, b = tr["a"], tr["b"]
            if b is not None:
                a = (a[0] + b[0] * dt, a[1] + b[1] * dt, a[2] + b[2] * dt - 0.5 * G * dt * dt)
                g = self.GATE + 0.03 * gapf / self.k_fps
            else:
                g = 0.25
            best, jb = g * g, -1
            for j, x in enumerate(C):
                if j not in used:
                    d = (x[0] - a[0]) ** 2 + (x[1] - a[1]) ** 2 + (x[2] - a[2]) ** 2
                    if d < best:
                        best, jb = d, j
            if jb >= 0:
                used.add(jb)
                self._add(tr, fi, t, cands[jb], C[jb])
        self.tracks = [tr for tr in self.tracks if fi - tr["f"] <= self.MAX_MISS]
        for j, c in enumerate(cands):
            if j not in used:
                tr = {"p": [], "l": [], "m": {}, "a": None, "b": None}
                self._add(tr, fi, t, c, C[j])
                self.tracks.append(tr)

    def _add(self, tr, fi, t, c, x):
        """列に点を足し、直前 5 点から、いまの位置 a と速さ b を出す（落ちる加速は引いてから、直線を当てはめる）。x は c[0] を list にしたもの。"""
        tr["p"].append((fi, t) + tuple(c))
        tr["t"], tr["f"] = t, fi
        l5 = tr["l"]  # 直前 5 点の (時刻, 位置)
        l5.append((t, x))
        if len(l5) > 5:
            l5.pop(0)
        n = len(l5)
        if n < 2:
            tr["a"] = x
            return
        tk = [p[0] - t for p in l5]
        tm = sum(tk) / n
        sxx = sum((q - tm) ** 2 for q in tk)
        if sxx < 1e-6:  # 点の時刻がほとんど同じ（カメラが同じ時刻の画を 2 回渡した。2026-12-29 の床で、ここの割り算で落ちた）。速さは前のまま
            tr["a"] = x
            return
        a, b = [0.0] * 3, [0.0] * 3
        for i in range(3):
            y = [p[1][i] for p in l5]
            if i == 2:
                y = [yy + 0.5 * G * q * q for yy, q in zip(y, tk)]
            m = sum(y) / n
            b[i] = sum((q - tm) * yy for q, yy in zip(tk, y)) / sxx
            a[i] = m - b[i] * tm
        tr["a"], tr["b"] = a, b

    def _remeasure(self, tr, p, frame):
        """列の点 p を、取っておいた画で出し直す（細かい飛び出しを消し、いちばん大きな塊）。戻り値: (点, まわりの割合, 大きさ) か None。1 度だけ計算する。"""
        if p[0] not in tr["m"]:
            q = self.det.measure(frame, p[6])
            tr["m"][p[0]] = None if q is None else (q, self.det.around(frame, *q[1:]), self.det.size(frame, *q[1:]))
        return tr["m"][p[0]]

    def _premeasure(self, fi):
        """缶と決めそうな列（_hopeful）の点を、決める前に少しずつ出し直しておく。"""
        n, frames = self.PRE, None
        for tr in self._hopeful(fi):
            P = tr["p"]
            frames = frames or {r[0]: r[2] for r in self.ring}
            for p in P[:-self.N_SEL - 1:-1]:  # 新しいほうから
                if p[0] not in tr["m"] and p[0] in frames:
                    self._remeasure(tr, p, frames[p[0]])
                    n -= 1
                    if n <= 0:
                        return

    def _hopeful(self, fi):
        """缶と決めそうな列: 3 点以上で、動いていて、高い。まだ確かめていない列が先（一度だめだった列は、たいてい腕や体）。"""
        return sorted((tr for tr in self.tracks if len(tr["p"]) >= 3 and tr["f"] == fi and self._moving(tr["p"])), key=lambda tr: ("wait" in tr, len(tr["p"])))

    def _moving(self, P):
        """列の始めと終わりの点が、缶の速さで離れていて、縁より高い所を通ったか。"""
        a, b = P[0][2].tolist(), P[-1][2].tolist()
        return math.dist(a, b) >= self.SEL_MOVE * (P[-1][1] - P[0][1]) and max(p[2][2] for p in P) >= self.rim + self.SEL_UP

    # 点のそろった列が、落ちる物の軌跡に合い、落ちる所がゴミ箱の近くか
    def _select(self, fi, t):
        for tr in sorted(self.tracks, key=lambda tr: len(tr["p"]), reverse=True):
            if len(tr["p"]) < self.N_SEL or tr["f"] != fi or fi < tr.get("wait", 0):
                continue
            ok, long = False, len(tr["p"]) > self.SEL_TAIL
            if not (long and "wait" in tr):  # 出し直して一度だめだった長い列は、終わりのほうだけを見る
                ok = self._try(tr, tr["p"], fi, t)
            if not ok and long and fi >= tr.get("wait", 0):
                ok = self._try(tr, tr["p"][-self.SEL_TAIL:], fi, t)
            if ok:
                self.tracks = []
                return

    def _try(self, tr, P, fi, t):
        """列 tr のうちの点 P が缶なら、self.can に入れて True。"""
        if math.dist(P[-1][2].tolist(), P[0][2].tolist()) < self.SEL_MM or not self._moving(P):
            return False  # 止まっている、遅い、低い
        tt, X, M = self._arrays(P)
        s, e, cov = gn(init_ballistic(tt, X), tt, X, M, 3)
        rms = float(np.sqrt((e ** 2).mean()))
        if not rms <= self.SEL_RMS or np.linalg.norm(state_at(s, tt[0], tt[-1])[3:]) < self.SEL_V:  # rms が nan（計算があふれた列）も外す
            return False
        tc, L = cross(s, tt[0], self.rim)
        if L is None or tc - t < self.SEL_LEFT or np.linalg.norm(L[:2] - self.bin) > self.REACH:
            return False  # 縁の高さを下りで通らない（ゴミ箱の縁の揺れなど）、ゴミ箱から遠すぎる（人の体のかけらなど）
        # 缶と決めた。点を出し直し、前へ探してから予測を出す（後回しにすると、最初の予測の点が手と混ざって悪くなる）
        self.can = {"p": [], "s": s, "t_s": tt[0], "k": K_DRAG, "noise": None, "dz": 0.0, "sel": (fi, t, rms), "cov": cov, "n_refine_fail": 0, "n_back": 0, "n_drop": 0, "rs": {}, "tr": tr}
        frames = {r[0]: r[2] for r in self.ring}
        for p in P:  # 点を出し直したものに替える。画がもう無い点は使わない
            if p[0] not in frames and p[0] not in tr["m"]:
                continue
            q = self._remeasure(tr, p, frames.get(p[0]))
            if q is None:
                self.can["n_refine_fail"] += 1
            else:
                self.can["p"].append((p[0], p[1]) + q[0])
                self.can["rs"][p[0]] = q[1:]
        tr["wait"] = fi + self.SEL_WAIT  # だめだったとき、毎枚は確かめ直さない（1 回に Pi で 10〜20ms かかる）
        if len(self.can["p"]) < 3 or self.can["n_refine_fail"] > self.SEL_FAIL or \
                float(np.median([q[0] for q in self.can["rs"].values()])) > self.SEL_RING:  # まわりに体が続いている（下の _check と同じ条件を、前へ探す前に）
            self.can = None
            return False
        self._fit(3)
        self._drop_outliers()  # 出し直しで、範囲の中の別の塊を拾った点（缶の Depth が抜けた枚など）
        base = list(self.can["p"])
        fast = self._no_back()
        if fast and self._check(t):
            return self._start()
        self._backfill()
        if len(self.can["p"]) > len(base):
            self._fit(2)
        if self._check(t):
            return self._start()
        if len(self.can["p"]) > len(base) and not fast:  # 前へ探して、まだ手の中にある点まで拾うと、軌跡に合わなくなる。足す前の点でも確かめる
            self.can["p"], self.can["n_back"] = base, 0
            self._fit(2)
            if self._check(t):
                return self._start()
        self.can, self.pred = None, None  # 出し直したら、缶らしくなくなった（投げる前の腕の振りなど）
        return False

    def _no_back(self):
        """前へ探すのを後回しにして、先に確かめるか（缶と決める条件は同じ。irpt.py は、見つけたあとに赤外線で前へさかのぼるので、待たずに走り出す）。"""
        return False

    def _start(self):
        """見つけた。ここからは、空気抵抗も投げごとに求める当てはめ（fit）に替える。"""
        self.can["noise"] = Noise()
        self._fit(6)
        return True

    def _check(self, t):
        """出し直した点でも、缶と決める条件（高さ、縁までの残り、落ちる所、当てはまり、動いた速さ）を満たすか。"""
        P = self.can["p"]
        if self.can["n_refine_fail"] > self.SEL_FAIL or len(P) < self.N_SEL - 1:  # 3 点だけ残った列は、天井の端のちらつきだった（2026-12-28 の画）
            return False
        if self.pred is None or self.pred[1] - t < self.SEL_LEFT or np.linalg.norm(self.pred[2][:2] - self.bin) > self.REACH:
            return False
        if max(p[2][2] for p in P) < self.rim + self.SEL_UP or \
                np.linalg.norm(P[-1][2] - P[0][2]) < self.SEL_MOVE * (P[-1][1] - P[0][1]):
            return False
        if float(np.median([p[4] for p in P])) < self.SEL_TOP and abs(self.can["s"][5]) < self.SEL_VZ:
            return False
        tt, X, M = self._arrays(P)
        sn = (tt - tt[0]) / H
        e = np.einsum("nij,nj->ni", M, interp(nodes(self.can["s"], max(1, math.ceil(sn[-1] - 1e-9)), H), H, sn) - X)
        if float(np.sqrt((e ** 2).mean())) > self.SEL_RMS2:
            return False
        fr, rs = {r[0]: r[2] for r in self.ring}, self.can["rs"]
        rs = [rs.get(p[0]) or (self.det.around(fr[p[0]], *p[3:6]), self.det.size(fr[p[0]], *p[3:6])) for p in P if p[0] in rs or p[0] in fr]
        ring, size = np.median(np.array(rs), axis=0)
        if np.hypot(*self.can["s"][3:5]) < self.SEL_VH and not (ring <= self.SEL_CLEAR and max(p[2][2] for p in P) >= self.rim + self.SEL_HIGH):
            return False
        return ring <= self.SEL_RING and self.SEL_SIZE[0] <= size <= self.SEL_SIZE[1]  # まわりに体が続いていない、缶の大きさ

    def _drop_outliers(self):
        """当てはめた軌跡からのずれ（白くした距離の 2 乗）が GATE_CAN を超える点を外して、当てはめ直す。"""
        cp = self.can["p"]
        tt, X, M = self._arrays(cp)
        sn = (tt - tt[0]) / H
        Y = nodes(self.can["s"], max(1, math.ceil(sn[-1] - 1e-9)), H)
        e = np.einsum("nij,nj->ni", M, interp(Y, H, sn) - X)
        keep = (e ** 2).sum(1) <= self.GATE_CAN
        if keep.all() or keep.sum() < 3:
            return
        self.can["p"] = [p for p, k in zip(cp, keep) if k]
        self.can["n_drop"] = int((~keep).sum())
        self._fit(2)

    def _arrays(self, P):
        tt = np.array([p[1] for p in P])
        X = np.array([p[2] for p in P])
        M = self.g.white(np.array([p[3] for p in P]), np.array([p[4] for p in P]), np.array([p[5] for p in P]))
        return tt, X, M

    def _dist2(self, q, x, drift=0.0, P=None, a=1.0):
        """点 q と予想 x のずれを、点のばらつき（B と同じ。奥行きだけ a 倍）に予想のずれ drift（m、1σ）と予想の不確かさ P（3×3）を足した広がりで割った距離の 2 乗。"""
        M = self.g.white1(q[1], q[2], q[3])
        if a != 1.0:
            M = M * np.array([[1 / a], [1.0], [1.0]])
        e, D = M @ (q[0] - x), drift ** 2 * np.eye(3)
        return float(e @ np.linalg.solve(np.eye(3) + M @ (D if P is None else D + P) @ M.T, e))

    def _pred_cov(self, t):
        """時刻 t の予想の位置の不確かさ（3×3）。当てはめた点が少なく短いうちは、速さがあいまいなので大きい。"""
        dt, v = t - self.can["t_s"], self.can["s"][3:]
        F = np.hstack([np.eye(3), dt * np.eye(3), (-0.5 * dt * dt * float(np.linalg.norm(v)) * v)[:, None]])
        return self.COV_K * F @ self.can["cov"] @ F.T

    def _backfill(self):
        """最初の点より前の枚（BACK 枚まで。2 枚続けて見つからなければ止める）と、列の中で抜けた枚を、軌跡から予想した所の周りで探す。"""
        cp = self.can["p"]
        have = {p[0] for p in cp}
        f_first = cp[0][0]
        ring = {r[0]: r for r in self.ring}
        for fi in sorted(ring):  # 列の中で抜けた枚
            if f_first < fi < cp[-1][0] and fi not in have:
                self._try_near(ring[fi])
        miss = 0
        for fi in range(f_first - 1, f_first - 1 - self.BACK, -1):  # 前へ。缶の Depth が抜けた枚は 1 枚まで飛び越える
            if fi in ring and self._try_near(ring[fi]):
                miss = 0
            else:
                miss += 1
                if miss >= self.BACK_MISS:
                    break
        cp.sort(key=lambda p: p[0])

    def _try_near(self, r):
        fi, t, frame = r
        x = state_at(self.can["s"], self.can["t_s"], t)[:3]
        q = self.det.near(frame, x)
        if q is None or self._dist2(q, x) > self.GATE_BACK:
            return False
        self.can["p"].append((fi, t) + q)
        self.can["n_back"] += 1
        return True

    def _fit(self, iters):
        c, P = self.can, self.can["p"]
        t0 = P[0][1]
        if abs(t0 - c["t_s"]) > 1e-9:
            c["s"], c["t_s"] = state_at(c["s"], c["t_s"], t0, c["k"]), t0
        if c["noise"] is None:  # 缶かどうかを確かめているあいだ
            tt, X, M = self._arrays(P)
            c["s"], _, c["cov"] = gn(c["s"], tt, X, M, iters)
        else:
            tt, u, v, z = np.array([(p[1], p[3], p[4], p[5]) for p in P]).T
            q = fit(self.g, c["s"], c["k"], c["noise"], tt, u, v, z, iters)
            if q is not None:
                c["s"], c["k"], c["cov"], c["dz"] = q
        tr, L = cross(c["s"], t0, self.rim, k=c["k"])
        self.pred = (P[-1][1], tr, L) if tr is not None else None

    def _seen_at(self, x):
        """軌跡の上の点 x が、いまの Depth のずれ方で測られそうな所。"""
        u, v, z = self.g.project(x)
        return self.g.to_floor(u, v, 1.0 / max(0.1, 1.0 / z + self.can["dz"]))

    # 缶を決めたあと: 予想した所の周りを探して足す（画面全体の候補は探さない）
    def _follow(self, fi, t, frame):
        cp = self.can["p"]
        x = state_at(self.can["s"], self.can["t_s"], t, self.can["k"])
        q = self.det.near(frame, x[:3])
        if q is not None and self._dist2(q, self._seen_at(x[:3]), math.hypot(self.SIG0, self.DRIFT * (t - cp[0][1]) ** 2), self._pred_cov(t), self.GATE_A) <= self.GATE_CAN:
            cp.append((fi, t) + q)
            self._fit(2)
        if fi - cp[-1][0] > self.HOLD or (x[2] < self.rim - 0.1 and x[5] < 0):
            self.done.append(self.can)
            self.can = None

# ---- 記録を流す（Pi で時間を測る）----
RECV_MS = 6.0  # カメラから 1 枚受け取り、画を写す時間（段 F: カメラから受け取りながら毎枚処理すると、1 周が処理より 6ms ほど長かった）


def setup(rec, floor, rim, cell, bin_xy):
    """記録 rec（フォルダ）を読み、写した時刻（秒）、画、Tracker を返す。背景は track.py と同じく記録全体から作る。"""
    import json
    meta = json.loads((rec / "meta.json").read_text(encoding="utf-8"))
    ts = np.array(meta["frames"]["timestamp_ms"], float)
    mm = np.load(rec / "depth.npy", mmap_mode="r")
    bg = np.percentile(np.asarray(mm[::8]), 90, axis=0)
    frames = np.array(mm)
    geom = Geom(floor[:3], floor[3], meta["intrinsics"])
    det = Detector(bg, meta["depth_scale"], geom, cell=cell)
    return (ts - ts[0]) / 1000, frames, Tracker(geom, det, rim, bin_xy)


def play(tk, t, frames, scale=None, recv_ms=RECV_MS):
    """記録の枚を、カメラから届いたつもりで順に流す。
    scale を渡すと、実際に動かすときのように流す: 1 枚の処理に「計った時間 × scale[mode] + recv_ms」かかるとし、
    処理が終わる前に次の枚が届いていたら古い枚は捨てる（受け取りは最新の 1 枚だけ取っておく）。
    Pi で流すなら scale は 1、開発PC で Pi を見積もるなら段 F の比を入れる。scale が無ければ全部の枚を処理し、時間は数えない。
    戻り値: 処理した枚ごとに (枚, 写した時刻, 処理が終わった時刻, mode, 計った時間 ms, 予測を出した缶の列か None, 予測)。"""
    out, free, n = [], -math.inf, len(t)
    for i in range(n):
        if scale is not None and i + 1 < n and t[i + 1] <= free:
            continue
        a = time.perf_counter()
        p = tk.update(i, t[i], frames[i])
        ms = (time.perf_counter() - a) * 1000
        end = t[i]
        if scale is not None:
            end = free = max(free, t[i]) + (ms * scale[tk.mode] + recv_ms) / 1000
        out.append((i, float(t[i]), float(end), tk.mode, ms, tk.can if p is not None else None, p))
    return out


def summary(tk, out):
    """play の結果を JSON にできる形にする（Pi で流した結果を開発PC の analysis/rt.py で採点するため）。"""
    cans = tk.done + ([tk.can] if tk.can is not None else [])
    idx = {id(c): k for k, c in enumerate(cans)}
    return {"frames": [[i, ti, end, mode, ms] for i, ti, end, mode, ms, _, _ in out],
            "preds": [[i, ti, end, idx[id(c)], float(p[1]), p[2].tolist()] for i, ti, end, _, _, c, p in out if p is not None],
            "cans": [{"p": [[q[0], float(q[1])] + q[2].tolist() for q in c["p"]], "s": c["s"].tolist(), "t_s": float(c["t_s"]),
                      "sel": [c["sel"][0], float(c["sel"][1]), float(c["sel"][2])], "n_back": c["n_back"],
                      "n_refine_fail": c["n_refine_fail"]} for c in cans]}


def replay(path, floor, rim, cell, bin_xy, sim, out_path):
    import json
    from pathlib import Path
    rec = Path(path)
    t, frames, tk = setup(rec, floor, rim, cell, bin_xy)
    res = play(tk, t, frames, scale={"search": 1.0, "select": 1.0, "follow": 1.0} if sim else None)
    print(f"{rec.name}: {len(t)} 枚、ます目 {cell}" + (f"、処理した枚 {len(res)}（落とした枚 {len(t) - len(res)}）" if sim else ""))
    for k, lab in (("search", "探す"), ("select", "缶と決めた枚"), ("follow", "追う")):
        v = np.array([r[4] for r in res if r[3] == k])
        if len(v):
            print(f"  {lab}（{len(v)} 枚）: 中央 {np.median(v):.2f}ms  95% {np.percentile(v, 95):.2f}ms  最大 {v.max():.2f}ms")
    for cn in tk.done + ([tk.can] if tk.can else []):
        P = cn["p"]
        print(f"  缶の列: {len(P)} 点、枚 {P[0][0]}〜{P[-1][0]}、決めた枚 {cn['sel'][0]}（白くした残差 {cn['sel'][2]:.2f}、前へ探して足した点 {cn['n_back']}）")
    if out_path:
        r = summary(tk, res)
        r.update(name=rec.name, sim=sim, recv_ms=RECV_MS if sim else 0.0, scale=1.0)
        Path(out_path).write_text(json.dumps(r), encoding="utf-8")


def arg(name, default=None):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "replay":
        replay(sys.argv[2], [float(x) for x in arg("--floor").split(",")], float(arg("--rim", 0.37)), int(arg("--cell", 4)),
               [float(x) for x in arg("--bin").split(",")], "--sim" in sys.argv, arg("--out"))
    else:
        print(__doc__)
