"""飛んでいるゴミの位置と距離を、左右の赤外線の画から細かく測り、落ちる所を予測する（numpy だけ。2026-12-29）。

なぜ: Depth の点は、画の位置が 2 画素、視差が 0.27 画素ほど揺れる。同じ瞬間の左右の赤外線の画から自分で測ると、位置は 0.3 画素（と、回るせいのゆっくりした
揺れ 0.8 画素）、視差は 0.03〜0.06 画素になった（12 投の記録）。

- 見つけるのは今までどおり Depth（detect.Tracker）。体のかけらを拾わない決まりも、そのまま使う。
- 見つけたあとは、予想した所の小さな窓で、背景との差から物の形を取り（左の画）、同じ形を右の画で探して視差を出す（measure）。
  背景は、その物がまだ・もういない少し前の枚から作るので、部屋の明るさが変わっても、人が動いても使える。
- 右の画は左と縦に 0.4〜1.1 画素ずれている（カメラの組み立てのずれ）。vert_map で測って直す。横のずれは、床で測った dq（rim.depth_fix）と同じ物なので、
  FixGeom がそのまま直す（床の値と、重力を物差しに 12 投から出した値が、3 つの数とも同じだった）。
- 軌跡は、位置・速さ・空気抵抗に、投げごとの一定の曲がり（回りながら飛ぶ物。3 つ）を足して当てはめる（fit）。
- 赤外線で測れなかった枚は、Depth の点を使う。赤外線の画が来なければ、detect.Tracker とまったく同じに動く。
- 測る・当てはめる・落ちる所を出す計算は、同じ計算の C（ircalc.c）を使う（Pi で 1 枚 12ms → 2ms ほど）。初めて動かしたとき、gcc で自分でビルドする
  （ネットは要らない）。できなければ numpy のまま動く（開発PC の Windows も numpy）。

python irpt.py bench <記録>   1 枚の計算の時間（Pi で）
python irpt.py check <記録>   C と numpy が同じ答えになるか（Pi で。どちらかを直したら流す）
"""
import ctypes
import math
import os
import subprocess
import sys
from collections import deque
from pathlib import Path

import numpy as np

import keep

import detect
from detect import BASE, CAN_R, H, K0, K_MAX, K_SD, interp, nodes, runs, sens

THR, LOW = 8.0, 2.2  # 背景との差（画の明るさ）: 物の芯とみる濃さ、ならした差がこれを超えればつながった所まで広げる（ちらつきは 0.8、ならすと 0.27）
RAD = 14  # 予想した所からこれだけ（画素）の中に芯があること
AREA = (25, 2600)  # 画素の数
QUAL = 0.45  # 左右の画の合い方（差の平均 ÷ 濃さ）がこれより悪ければ使わない（ふつうは 0.05〜0.2）
# 点の揺れ（1σ）: (1 枚ごと、ゆっくりした揺れ、その続く時間 s)。画素の位置と、視差。Depth の点は 1 枚ごとの揺れが大きい
UV, DD, TAU = (0.25, 0.8), (0.03, 0.06), 0.08
UV_DEPTH, DD_DEPTH, DD_ALL = 2.0, 0.30, 0.05
B_SD = 0.12  # 曲がりの大きさの見当（m/s²、1σ）。12 投で 0.15〜0.25 だが、小さめにとるほうがよく当たった
VC0 = np.array([-0.70, -0.05, 0.34])  # 右の画の縦のずれ（vert_map が使えないとき）。2026-12-29 のカメラ
GATE_UV, GATE_D = (10.0, 5.0), (0.8, 0.45)  # 予想から外れてよい量（点が少ないとき、そろってから）。画素と視差
BACK_UV, BACK_D = 4.0, 0.35  # 前へ（手を離した時刻へ）さかのぼるとき


# ---------------- C の版（ircalc.c） ----------------
_D, _D3 = ctypes.c_double, ctypes.c_double * 3


class _Par(ctypes.Structure):
    _fields_ = [(q, _D) for q in ('thr', 'low', 'rad', 'qual')] + [('area0', ctypes.c_int), ('area1', ctypes.c_int)]


class _Bin(ctypes.Structure):
    _fields_ = [('R', _D * 9), ('foot', _D3)] + [(q, _D) for q in ('fx', 'fy', 'ppx', 'ppy', 'h', 'rim', 'bin_h', 'r_top', 'r_bot', 'base_r')]


class _Fit(ctypes.Structure):
    _fields_ = [('R', _D * 9), ('foot', _D3)] + [(q, _D) for q in ('fx', 'fy', 'ppx', 'ppy', 'fB', 'can_r', 'uv0', 'uv1', 'uv_depth', 'dd0', 'dd1', 'dd_depth',
                                                                 'dd_all', 'tau', 'b_sd', 'k_sd', 'k0', 'k_max', 'h', 'g')]


def _p(a):
    return a.ctypes.data


def load_c():
    """ircalc.c をビルドして読む（ソースより新しい .so があれば、それを使う）。できなければ None。"""
    src = Path(__file__).with_name('ircalc.c')
    lib = src.with_suffix('.so')
    if sys.platform != 'linux':
        return None

    def build():
        tmp = lib.with_name(f'ircalc-{os.getpid()}.tmp')
        subprocess.run(['gcc', '-O3', '-march=native', '-fno-math-errno', '-fno-trapping-math', '-shared', '-fPIC', '-o', str(tmp), str(src), '-lm'], check=True, capture_output=True, timeout=60)
        with open(tmp, 'rb+') as f:  # カードへ書き切ってから名前を付ける
            os.fsync(f.fileno())
        os.replace(tmp, lib)

    def whole():
        """途中で切れていないか。切れた物を読むと、例外ではなく、プログラムごと落ちる（Bus error）。ELF の終わりにある表まで、ファイルが届いているかを見る。"""
        b = lib.read_bytes()
        return len(b) >= 64 and b[:4] == b'\x7fELF' and len(b) >= int.from_bytes(b[40:48], 'little') + int.from_bytes(b[58:60], 'little') * int.from_bytes(b[60:62], 'little')

    try:
        if not lib.exists() or src.exists() and lib.stat().st_mtime < src.stat().st_mtime or not whole():
            build()
        try:
            c = ctypes.CDLL(str(lib))
        except OSError:  # それでも読めない（壊れた物が残った）
            build()
            c = ctypes.CDLL(str(lib))
        P, N = ctypes.c_void_p, ctypes.c_int
        c.ir_measure.argtypes = [P, P, P, P, N, N, _D, _D, _D, P, P, P]
        c.ir_fit.argtypes = [N] + [P] * 10 + [N, P, P]
        c.ir_state.argtypes, c.ir_state.restype = [P, _D, _D, P, _D, P], None
        c.ir_cross.argtypes = [P, _D, P, _D, _D, _D, P]
        c.ir_spread.argtypes = [P, _D, P, P, _D, _D, _D, P]
        c.bin_fit.argtypes = [P, N, P, N, N, N, N, N, N, N, P, _D, _D, _D, P, _D, P, _D, P]  # spot.py が使う
        return c
    except (OSError, subprocess.SubprocessError, AttributeError) as e:
        keep.print_safe(f'ircalc.c を使えないので、numpy で計算する（遅い）: {e}', flush=True)
        return None


LIB = load_c()


# ---------------- 測る ----------------
def _fill(m):
    """行と列の、端から端までをうめる（中の、背景と同じ明るさの所をうめる）。"""
    a = np.maximum.accumulate(m, 1) & np.maximum.accumulate(m[:, ::-1], 1)[:, ::-1]
    return a | (np.maximum.accumulate(m, 0) & np.maximum.accumulate(m[::-1], 0)[::-1])


def shape(diff, c, border):
    """差の画 diff から、c（x, y）に近い物の形（真偽の画）を取る。窓の縁に触れる塊（人の体、画の外へはみ出す物）は使わない。"""
    ab = np.abs(diff)
    p = np.zeros((diff.shape[0] + 2, diff.shape[1] + 2), np.float32)
    p[1:-1, 1:-1] = diff
    r = p[:-2] + p[1:-1] + p[2:]
    m = (np.abs(r[:, :-2] + r[:, 1:-1] + r[:, 2:]) > 9 * LOW) & (ab > LOW / 2) | (ab > THR)
    q = np.zeros(p.shape, np.uint8)
    q[1:-1, 1:-1] = m
    m = q[:-2, 1:-1] + q[2:, 1:-1] + q[1:-1, :-2] + q[1:-1, 2:] + q[1:-1, 1:-1] >= 3  # 細い線と、ばらばらの点を消す
    q[1:-1, 1:-1] = m
    m = m | (q[:-2, 1:-1] & q[2:, 1:-1] | q[1:-1, :-2] & q[1:-1, 2:]).astype(bool)
    rl, a0, a1, root = runs(m)
    if not root:
        return None
    core = np.zeros((m.shape[0], m.shape[1] + 1), np.int32)
    yy, xx = np.ogrid[:m.shape[0], :m.shape[1]]
    np.cumsum((ab > THR) & ((xx - c[0]) ** 2 + (yy - c[1]) ** 2 <= RAD * RAD), 1, out=core[:, 1:])
    st, (h, w) = {}, m.shape
    for i, a in enumerate(root):
        y, x0, x1 = rl[i], a0[i], a1[i]
        b = st.setdefault(a, [0, 0, False])
        b[0] += int(core[y, x1] - core[y, x0])
        b[1] += x1 - x0
        b[2] = b[2] or y == 0 or y == h - 1 or x0 == 0 or x1 == w
    for a in sorted(st, key=lambda a: -st[a][0]):
        n_core, n, edge = st[a]
        if n_core < 10:
            return None
        if not edge and AREA[0] <= n <= AREA[1]:
            out = np.zeros(m.shape, bool)
            for i, q in enumerate(root):
                if q == a:
                    out[rl[i], a0[i]:a1[i]] = True
            return out
        border.append(edge)
    return None


def _cubic(f):
    """割合 f（0〜1）の点を、前後 4 点から出す重み（Catmull-Rom）。"""
    f2, f3 = f * f, f * f * f
    return np.array([-f + 2 * f2 - f3, 2 - 5 * f2 + 3 * f3, f + 4 * f2 - 3 * f3, f3 - f2], np.float32) / 2


def _slope(f):
    f2 = f * f
    return np.array([-1 + 4 * f - 3 * f2, -10 * f + 9 * f2, 1 + 8 * f - 9 * f2, 3 * f2 - 2 * f], np.float32) / 2


def match(L, R, m, y0, x0, s0, dv, search=3):
    """左の窓 L（左上が (y0, x0)）の形 m と同じ物を、右の画 R の同じ行（dv だけ下）で探す。戻り値: (視差 = 左の x − 右の x, 合い方) か None。"""
    h, w = m.shape
    kv = math.floor(dv)
    a, pad = _cubic(dv - kv), int(s0) + search + 5
    y1, x1 = y0 + kv - 1, x0 - pad
    if y1 < 0 or y1 + h + 3 > R.shape[0] or x1 < 0 or x0 + w + 4 > R.shape[1]:
        ys, xs = np.clip(np.arange(y1, y1 + h + 3), 0, R.shape[0] - 1), np.clip(np.arange(x1, x0 + w + 4), 0, R.shape[1] - 1)
        S = R[ys[:, None], xs].astype(np.float32)
    else:
        S = R[y1:y1 + h + 3, x1:x0 + w + 4].astype(np.float32)
    S = a[0] * S[:-3] + a[1] * S[1:-2] + a[2] * S[2:-1] + a[3] * S[3:]
    q = np.zeros((h + 2, w + 2), bool)
    q[1:-1, 1:-1] = m
    q = q[1:-1, 1:-1] | q[:-2, 1:-1] | q[2:, 1:-1] | q[1:-1, :-2] | q[1:-1, 2:]  # 1 画素太らせる（輪郭も使う）
    q[:, 0] = q[:, -1] = False
    yy, xx = np.nonzero(q)
    if len(yy) > 450:
        n = math.ceil(len(yy) / 450)
        yy, xx = yy[::n], xx[::n]
    lv, W = L[yy, xx], S.shape[1]
    S, at = S.ravel(), yy * W + xx + pad
    gl = (L[yy, xx + 1] - L[yy, xx - 1]) / 2
    c0 = int(round(s0))
    cost = [float(np.abs(lv - S[at - c0 - i]).sum()) for i in range(-search, search + 1)]
    i = int(np.argmin(cost))
    s = float(c0 + i - search)
    if 0 < i < 2 * search:  # 3 点から、だいたいの底
        d = cost[i - 1] + cost[i + 1] - 2 * cost[i]
        s += 0.5 * (cost[i - 1] - cost[i + 1]) / d if d > 0 else 0.0
    for _ in range(8):
        k = math.ceil(s)
        f = k - s  # 右の画の x − s は、整数の点 x − k から f だけ先
        T = S[(at - k)[:, None] + np.arange(-1, 3)]
        e = lv - T @ _cubic(f)
        g = -(T @ _slope(f) + gl) / 2
        wt = 1 / np.sqrt(1 + (e / 8) ** 2)
        den = float((wt * g * g).sum())
        if den < 1:
            return None
        ds = max(-0.5, min(0.5, float((wt * g * e).sum()) / den))
        s += ds
        if abs(ds) < 0.01:
            break
    if abs(s - s0) > search + 1.5:
        return None
    return s, float(np.abs(e).mean() / (np.abs(lv - np.median(L)).mean() + 1))


def measure(ir, bgs, u, v, s0, vc):
    """赤外線の画 ir（左・右）で、(u, v) の近くの物を測る。bgs: その物が写っていない枚（1〜3 枚）。s0: 見込みの視差。vc: vert_map。
    戻り値: (u, v, 視差) か None。"""
    if LIB is None:
        return measure_np(ir, bgs, u, v, s0, vc)
    b, out = [_p(q) for q in bgs[:3]] if len(bgs) >= 3 else [_p(bgs[0]), None, None], _D3()
    par = _Par(THR, LOW, RAD, QUAL, *AREA)
    ok = LIB.ir_measure(_p(ir), *b, *ir.shape[1:], float(u), float(v), float(s0), _D3(*vc), ctypes.byref(par), out)
    return tuple(out) if ok else None


def measure_np(ir, bgs, u, v, s0, vc):
    """measure の、もとの式。"""
    hh, ww = ir.shape[1:]
    if not (0 <= u < ww and 0 <= v < hh):
        return None
    for W in (int(min(44, max(26, 18 + 2.0 * s0))), 52):
        y0, y1, x0, x1 = max(0, int(v) - W), min(hh, int(v) + W), max(0, int(u) - W), min(ww, int(u) + W)
        L, B, bd = ir[0, y0:y1, x0:x1], [b[0, y0:y1, x0:x1] for b in bgs], []
        if L.shape[0] < 12 or L.shape[1] < 12:
            return None
        if len(B) >= 3:
            lo, hi = np.minimum(B[0], B[1]), np.maximum(B[0], B[1])
            b = np.maximum(lo, np.minimum(hi, B[2])).astype(np.float32)
        else:
            b = B[0].astype(np.float32)
        L = L.astype(np.float32)
        m = shape(L - b, (u - x0, v - y0), bd)
        if m is not None or not any(bd):
            break
    if m is None:
        return None
    y, x = np.nonzero(_fill(m))
    cu, cv = x0 + float(x.mean()), y0 + float(y.mean())
    d = match(L, ir[1], m, y0, x0, s0, vc[0] + vc[1] * (cu - 423) / 400 + vc[2] * (cv - 240) / 200)
    if d is None or d[1] > QUAL:
        return None
    return cu, cv, d[0]


def vert_map(L, R, disp=None):
    """動かない場面の左右の画（数枚の平均）から、右の画の縦のずれを、画の上の 1 次式で出す: a + b·(u − 423)/400 + c·(v − 240)/200。
    disp: 見込みの視差の画（Depth から。0 は無し）。あれば、そのまわりだけを探す（Pi で 5.6 秒 → 1 秒）。
    戻り値: (係数 3 つ、残りの 1σ、使った窓の数) か None。"""
    L, R, out = np.asarray(L, float), np.asarray(R, float), []
    h, w, m = 36, 60, 3
    for y in range(8, L.shape[0] - h - 8, 40):
        for x in range(70, L.shape[1] - w - 8, 60):
            P = L[y:y + h, x:x + w]
            P = P - P.mean()
            if P.std() < 1.0:
                continue
            best, s0 = (0, None), 0 if disp is None else float(np.median(disp[y:y + h, x:x + w]))
            if disp is not None and not 2 < s0 < 60:
                continue
            for s in range(1, 60) if disp is None else range(max(1, int(s0) - 2), int(s0) + 4):  # 粗く: 縦 0・−1 で横を探す
                if x - s < 2:
                    break
                for dv in (-1, 0):
                    Q = R[y + dv:y + dv + h, x - s:x - s + w]
                    c = float((P * (Q - Q.mean())).sum() / (P.std() * Q.std() * P.size + 1e-9))
                    if c > best[0]:
                        best = (c, (s, dv))
            if best[0] < 0.75:
                continue
            (s, dv), S = best[1], R[y - m - 2:y + h + m + 3]
            s, dv = float(s), float(dv)
            for _ in range(10):
                kv, kx = math.floor(dv), math.ceil(s)
                av, ax = _cubic(dv - kv), _cubic(kx - s)
                y1, x1 = m + 2 + kv - 1, x - kx - 1
                if y1 < 0 or y1 + h + 3 > S.shape[0] or x1 < 0 or x1 + w + 3 > S.shape[1]:
                    break
                Q = S[y1:y1 + h + 3, x1:x1 + w + 3]
                Q = av[0] * Q[:-3] + av[1] * Q[1:-2] + av[2] * Q[2:-1] + av[3] * Q[3:]
                Q = ax[0] * Q[:, :-3] + ax[1] * Q[:, 1:-2] + ax[2] * Q[:, 2:-1] + ax[3] * Q[:, 3:]
                Q = Q - Q.mean()
                Q = Q * ((P * Q).sum() / (Q * Q).sum())
                gy, gx = np.gradient(Q)
                J = np.stack([-gx.ravel(), gy.ravel()], 1)
                d = np.linalg.lstsq(J, (P - Q).ravel(), rcond=None)[0]
                s, dv = s + float(np.clip(d[0], -0.4, 0.4)), dv + float(np.clip(d[1], -0.4, 0.4))
                if np.abs(d).max() < 0.005:
                    c = float((P * Q).sum() / (P.std() * Q.std() * P.size + 1e-9))
                    if c > 0.85 and abs(dv) < 2.5:
                        out.append((x + w / 2, y + h / 2, dv))
                    break
    if len(out) < 12:
        return None
    a = np.array(out)
    A, k = np.stack([np.ones(len(a)), (a[:, 0] - 423) / 400, (a[:, 1] - 240) / 200], 1), np.ones(len(a), bool)
    for _ in range(6):
        c = np.linalg.lstsq(A[k], a[k, 2], rcond=None)[0]
        e = np.abs(a[:, 2] - A @ c)
        k = e < 3 * 1.4826 * np.median(e[k]) + 0.02
    return c, float(np.std(a[k, 2] - A[k] @ c)), int(k.sum())


# ---------------- 当てはめ ----------------
def whiten(t, ir, fast, fast_depth, slow, const=0.0):
    """ゆっくりした揺れ slow（続く時間 TAU）と、点ごとの揺れ（赤外線の点 fast、Depth の点 fast_depth）を、ばらばらの 1σ に直す行列。"""
    C = slow ** 2 * np.exp(-np.abs(t[:, None] - t) / TAU) + const ** 2
    C[np.diag_indices(len(t))] += np.where(ir, fast, fast_depth) ** 2
    return np.linalg.inv(np.linalg.cholesky(C))


def fit(g, s, k, b, bm, t, u, v, z, ir, iters):
    """下の fit_np を、C があれば C で。"""
    n = len(t)
    if LIB is None or n > 60:
        return fit_np(g, s, k, b, bm, t, u, v, z, ir, iters)
    q = _Fit((_D * 9)(*np.ravel(g.R)), _D3(*g.foot), g.fx, g.fy, g.ppx, g.ppy, g.fx * BASE, CAN_R, *UV, UV_DEPTH, *DD, DD_DEPTH, DD_ALL, TAU, B_SD, K_SD, K0, K_MAX, H, detect.G)
    a = [np.ascontiguousarray(x, float) for x in (t, u, v, g.fx * BASE / g.fix(u, v, z))]
    s, b, bm, k, ir = np.array(s, float), np.array(b, float), np.array(bm, float), _D(k), np.ascontiguousarray(ir, np.uint8)
    cov, res = np.empty((10, 10)), np.empty((n, 3))
    ok = LIB.ir_fit(n, *map(_p, a), _p(ir), _p(s), ctypes.addressof(k), _p(b), _p(bm), ctypes.addressof(q), iters, _p(cov), _p(res))
    return (s, k.value, b, cov, res) if ok > 0 else None


def state_at(s, t_s, t, k, b):
    if LIB is None:
        return detect.state_at(s, t_s, t, k, b)
    s, out = np.asarray(s, float), np.empty(6)
    LIB.ir_state(_p(s), t - t_s, k, _D3(*detect.acc(b)), H, _p(out))
    return out


def cross(s, t_s, rim, k, b):
    if LIB is None:
        return detect.cross(s, t_s, rim, k=k, b=b)
    s, out = np.asarray(s, float), np.empty(4)
    return (t_s + float(out[0]), out[1:]) if LIB.ir_cross(_p(s), k, _D3(*detect.acc(b)), rim, H, 3.0, _p(out)) else (None, None)


def spread(c, rim):
    """列 c（Tracker.can）の予測の、縁を通る所での不確かさ（2×2、m²）か None。"""
    if LIB is None or len(c['cov']) != 10:
        return detect.spread(c['s'], c['t_s'], c['k'], c['cov'], rim, c.get('b'))
    s, cov, out = np.asarray(c['s'], float), np.ascontiguousarray(c['cov'], float), np.empty((2, 2))
    return out if LIB.ir_spread(_p(s), c['k'], _D3(*detect.acc(c['b'])), _p(cov), rim, H, 3.0, _p(out)) else None


def fit_np(g, s, k, b, bm, t, u, v, z, ir, iters):
    """時刻 t[0] の位置と速さ s・空気抵抗 k・曲がり b を、最小二乗で求める。bm: 曲がりの見込み。ir: 赤外線の点か（真偽）。z は、ずれを直す前の Depth の値で。
    戻り値: (s, k, b, 10×10 の共分散, 余り（u, v, 視差）の画素) か None。"""
    fB, n = g.fx * BASE, len(t)
    d, tau = fB / g.fix(u, v, z), t - t[0]
    Wu, Wd = whiten(t, ir, UV[0], UV_DEPTH, UV[1]), whiten(t, ir, DD[0], DD_DEPTH, DD[1], DD_ALL)
    sn = tau / H
    m = max(1, math.ceil(sn[-1] - 1e-9))
    j = np.clip(np.floor(sn).astype(int), 0, m - 1)
    a, J = (sn - j)[:, None, None], None
    pr = np.r_[np.zeros(6), 1 / K_SD ** 2, np.full(3, 1 / B_SD ** 2)]
    for _ in range(iters):
        Y = nodes(s, m, H, k, b)
        X = interp(Y, H, sn)
        P = X @ g.R + g.foot
        P = P - P / np.sqrt((P * P).sum(1))[:, None] * CAN_R
        iz = 1 / P[:, 2]
        x, y = P[:, 0] * iz, P[:, 1] * iz
        e = (g.fx * x + g.ppx - u, g.fy * y + g.ppy - v, fB * iz - d)
        r = np.concatenate([Wu @ e[0], Wu @ e[1], Wd @ e[2]])
        if J is None:  # 傾きは、初めの物を使い続ける
            Pxv = sens(Y, H, k)
            dk = (interp(nodes(s, m, H, k + 0.02, b), H, sn) - X) / 0.02
            Jx = np.concatenate([np.broadcast_to(np.eye(3), (n, 3, 3)), (1 - a) * Pxv[j] + a * Pxv[j + 1], dk[:, :, None],
                                 np.eye(3) * (0.5 * tau * tau)[:, None, None]], 2)
            Jc = (Jx.transpose(0, 2, 1) @ g.R).transpose(0, 2, 1)  # カメラの座標で
            J = np.concatenate([Wu @ ((g.fx * iz)[:, None] * (Jc[:, 0] - x[:, None] * Jc[:, 2])),
                                Wu @ ((g.fy * iz)[:, None] * (Jc[:, 1] - y[:, None] * Jc[:, 2])),
                                Wd @ (-(fB * iz * iz)[:, None] * Jc[:, 2])])
            cov = np.linalg.inv(J.T @ J + np.diag(pr) + 1e-9 * np.eye(10))
        q = cov @ (J.T @ r + pr * np.r_[np.zeros(6), k - K0, b - bm])
        s, k, b = s - q[:6], min(K_MAX, max(0.0, k - float(q[6]))), b - q[7:]
        if not np.isfinite(s).all() or np.abs(s[3:]).max() > 50 or np.abs(b).max() > 5:
            return None
    return s, k, b, cov, np.stack(e, 1)


# ---------------- 追う ----------------
class IrTracker(detect.Tracker):
    """detect.Tracker に、赤外線で測る点を足した物。geom は見つけるまで（今までどおり）、geom_ir は見つけたあとに使う（dq を 3 つとも直す）。"""
    KEEP = 0.5  # 取っておく枚（秒）
    MORE = 4  # 1 枚につき、さかのぼって測り直す枚の数
    FIRST = 4  # 見つけた枚で、すぐ測り直す枚の数（決める前に測っておいた枚は数えない）。残りは次の枚から。12 にしていたときは、そのぶん走り出しが遅れた（2026-12-29）
    PRE_IR = 2  # 探しているあいだ、見込みのある列の点を、1 枚につきこれだけ先に赤外線で測っておく
    AWAY = 1.3  # 背景に使う枚は、物がいまの所から、物の大きさの目安（下の _far）のこれ倍より離れていた枚
    N_FIT = 32  # 当てはめに使う点の数の目安（新しいほうの 8 点のほかに）
    N_B = 3.0  # 曲がりの見込み bm は、これまでの投げの平均。初めは 0 の投げがこれだけあったとみる

    def __init__(self, geom, det, rim, bin_xy, fps=60, geom_ir=None, vc=None, base=BASE):
        """vc: vert_map の係数。base: 左右のカメラの間（m。カメラの値）。"""
        super().__init__(geom, det, rim, bin_xy, fps)
        self.g2, self.vc, self.fB = geom_ir or geom, vc, (geom_ir or geom).fx * base
        self.ir, self.snap = {}, deque(maxlen=2)  # 枚 → (時刻, 左右の画)。ずっと前の枚（探しているあいだ 0.7 秒ごとに）
        self.bs, self.ms_ir = [], []

    def update(self, fi, t, frame, ir=None):
        if ir is not None and self.vc is not None and t != self.t_got:
            if self.can is None and (not self.snap or t - self.snap[-1][0] > 0.7):
                self.snap.append((t, ir))
            self.ir[fi] = (t, ir)
            for k in [k for k in self.ir if t - self.ir[k][0] > self.KEEP]:
                del self.ir[k]
        return super().update(fi, t, frame)

    # ---- 赤外線で 1 枚測る ----
    def _far(self, x):
        return 0.12 * self.g2.fx / max(0.5, x[2]) + 12  # 物の大きさの目安（画素）: 12cm と、すこしの余り

    def _bgs(self, fi, t, uv, far, where):
        """枚 fi（時刻 t）で uv = (u, v) にいる物が、写っていない枚を 3 枚まで。近い時刻のほうがよい（明るさも、人の姿も近い）。where(t): 時刻 t の物の位置。"""
        out = []

        def at(t):
            u, v, _ = self.g2.project(where(t))
            return math.hypot(u - uv[0], v - uv[1])

        n = max(3, math.ceil(far / max(1.0, at(t - 0.05)) * 0.05 * 60 * self.k_fps))  # 物が far 画素動くのに掛かる枚の数
        for d in (n, n + 4, 2 * n, 3 * n):
            for k in (fi - d, fi + d):
                k = next((q for q in (k, k - 1, k + 1) if q in self.ir), None)  # 間に合わずに捨てた枚があれば、となり
                if k is not None and len(out) < 3 and at(self.ir[k][0]) > far:
                    out.append(self.ir[k][1])
            if len(out) >= 2:
                break
        out += [q[1] for q in self.snap][:3 - len(out)]
        return out if len(out) != 2 else out[:1]

    def _ir_at(self, fi, gate_uv, gate_d):
        """枚 fi を、いまの軌跡から予想した所で測る。戻り値: detect の点と同じ (X, u, v, z) か None。"""
        c, (t, im) = self.can, self.ir[fi]

        def where(t):
            return state_at(c['s'], c['t_s'], t, c['k'], c.get('b'))[:3]
        x = where(t)
        P = self.g2.R.T @ x + self.g2.foot
        u, v, z = self.g2.project(x)  # z は直す前の Depth の値
        s0 = self.fB / z
        bg = self._bgs(fi, t, (u, v), self.AWAY * self._far(P), where)
        if not bg:
            return None
        q = measure(im, bg, u, v, s0, self.vc)
        if q is None or math.hypot(q[0] - u, q[1] - v) > gate_uv or abs(q[2] - s0) > gate_d:
            return None
        z = self.fB / q[2]
        return self.g2.to_floor(q[0], q[1], z), q[0], q[1], z

    # ---- 決める前に、赤外線で測っておく ----
    def _premeasure(self, fi):
        super()._premeasure(fi)
        if not self.ir:
            return
        n = self.PRE_IR
        for tr in self._hopeful(fi):
            for p in tr['p'][:-self.N_SEL - 1:-1]:  # 新しいほうから
                if p[0] not in tr.setdefault('i', {}) and p[0] in self.ir:
                    tr['i'][p[0]] = self._ir_pre(tr, p)
                    n -= 1
                    if n <= 0:
                        return

    def _ir_pre(self, tr, p):
        """まだゴミと決めていない列の点 p を、Depth の点の所で測る。戻り値は _ir_at と同じ。"""
        m = tr['m'].get(p[0])
        X, u, v, z = m[0] if m else p[2:6]
        a, b, t0 = np.asarray(tr['a']), np.asarray(tr['b']), tr['t']

        def where(t):
            d = t - t0
            return a + b * d - np.array([0, 0, 0.5 * detect.G * d * d])
        t, im = self.ir[p[0]]
        s0 = self.fB / z
        bg = self._bgs(p[0], t, (u, v), self.AWAY * self._far(self.g2.R.T @ np.asarray(X) + self.g2.foot), where)
        q = measure(im, bg, u, v, s0, self.vc) if bg else None
        if q is None or math.hypot(q[0] - u, q[1] - v) > GATE_UV[0] or abs(q[2] - s0) > GATE_D[0] + 3 * DD_DEPTH:
            return None
        z = self.fB / q[2]
        return self.g2.to_floor(q[0], q[1], z), q[0], q[1], z

    def _no_back(self):
        return bool(self.ir)

    # ---- detect.Tracker の置き換え ----
    def _start(self):
        """見つけた。ここから赤外線で測り直す。"""
        if not self.ir:
            return super()._start()
        c = self.can
        c['b'], c['isir'], c['noise'] = np.zeros(3), set(), 'ir'
        c['bm'] = np.sum(self.bs, axis=0) / (len(self.bs) + self.N_B) if self.bs else np.zeros(3)
        c['back'] = 0  # さかのぼって、続けて合わなかった枚の数
        pre = {k: q for k, q in c['tr'].get('i', {}).items() if q is not None}
        have = sorted((p[0] for p in c['p'] if p[0] in self.ir), reverse=True)
        for fi in have:
            if fi in pre:
                self._put(fi, pre[fi])
        self._fit(4)
        c['todo'] = [fi for fi in have if fi not in pre]
        self._redo(self.FIRST)
        return True

    def _other(self, fi, t, frame):
        """見失ったあとに別の列が見つかったら、前の列の点もつないでみる（画の上へ一度出て、戻ってきた物。前の点があるほうが、ずっとよく当たる）。"""
        old, n = self.can, len(self.done)
        super()._other(fi, t, frame)
        c = self.can
        if c is old or c is None or not c.get('isir') or not old.get('isir'):
            return
        keep = {k: c[k] for k in ('p', 's', 't_s', 'k', 'b', 'cov', 'res', 'isir')}
        a = [p for p in old['p'] if p[0] < c['p'][0][0]]
        c['p'], c['isir'] = a + c['p'], c['isir'] | {p[0] for p in a if p[0] in old['isir']}
        pred = self.pred
        self._fit(8)
        e = np.abs(c['res'])
        if len(a) >= 5 and np.median(e[:, 0]) < 3 and np.median(e[:, 1]) < 3 and np.median(e[:, 2]) < 0.2 and np.abs(c['b']).max() < 1:
            c['todo'], c['back'] = [], 9
            del self.done[n:]  # 1 つの投げとして数える
        else:
            c.update(keep)
            self.pred = pred

    def _put(self, fi, q):
        c = self.can
        c['p'] = sorted([p for p in c['p'] if p[0] != fi] + [(fi, self.ir[fi][0]) + q], key=lambda p: p[0])
        c['isir'].add(fi)

    def _redo(self, n):
        """見つける前の枚を、新しいほうから測り直す。列の点が終わったら、手を離した所まで前へさかのぼる。"""
        c, new = self.can, False
        for _ in range(n):
            if c['todo']:
                fi = c['todo'].pop(0)
                q = self._ir_at(fi, *(GATE_UV[0], GATE_D[0]) if len(c['isir']) < 8 else (GATE_UV[1], GATE_D[1])) if fi in self.ir else None
            elif c['back'] < 2 and len(c['isir']) >= 6:
                fi = c['first'] = c.get('first', c['p'][0][0]) - 1
                if fi not in self.ir:
                    if fi < min(self.ir):
                        c['back'] = 9
                    continue
                q = self._ir_at(fi, BACK_UV, BACK_D)
                c['back'] = 0 if q else c['back'] + 1
            else:
                break
            if q is not None:
                self._put(fi, q)
                new = True
        if new:
            self._fit(2)
        return new

    def _fit(self, iters):
        c = self.can
        if c['noise'] != 'ir' if isinstance(c['noise'], str) else True:
            return super()._fit(iters)
        P, t0 = c['p'], c['p'][0][1]
        if len(P) > self.N_FIT + 8:  # 隣どうしの点の揺れは似ているので、古い点は 1 つおき（多ければ 2 つおき…）で足りる
            P = P[:-8][::math.ceil((len(P) - 8) / self.N_FIT)] + P[-8:]
        if abs(t0 - c['t_s']) > 1e-9:
            c['s'], c['t_s'] = state_at(c['s'], c['t_s'], t0, c['k'], c['b']), t0
        tt, u, v, z = np.array([(p[1], p[3], p[4], p[5]) for p in P]).T
        q = fit(self.g2, c['s'], c['k'], c['b'], c['bm'], tt, u, v, z, np.array([p[0] in c['isir'] for p in P]), iters)
        if q is not None:
            c['s'], c['k'], c['b'], c['cov'], c['res'] = q
        tr, L = cross(c['s'], t0, self.rim, c['k'], c['b'])
        self.pred = (P[-1][1], tr, L) if tr is not None else None

    def _follow(self, fi, t, frame):
        c = self.can
        if c['noise'] != 'ir' if isinstance(c['noise'], str) else True:
            return super()._follow(fi, t, frame)
        cp = c['p']
        x = state_at(c['s'], c['t_s'], t, c['k'], c['b'])
        few = len(c['isir']) < 8 or fi - cp[-1][0] > 8
        q = self._ir_at(fi, GATE_UV[not few], GATE_D[not few]) if fi in self.ir else None
        if q is not None:
            self._put(fi, q)
        elif x[2] > self.rim:  # 赤外線で測れなかった: Depth の点
            q = self.det.near(frame, x[:3])
            if q is not None:
                u, v, z = self.g2.project(x[:3])
                if math.hypot(q[1] - u, q[2] - v) < 3 * UV_DEPTH + 2 and abs(self.g2.fx * BASE * (1 / q[3] - 1 / z)) < 3 * DD_DEPTH:
                    cp.append((fi, t) + q)
                else:
                    q = None
        if not self._redo(self.MORE) and q is not None:
            self._fit(1 if len(c['p']) > 20 else 2)
        if fi - c['p'][-1][0] > self.HOLD or (x[2] < self.rim - 0.1 and x[5] < 0):
            if len(c['isir']) >= 30 and t - c['t_s'] > 0.5:
                self.bs = (self.bs + [np.clip(c['b'], -0.6, 0.6)])[-12:]
            self.done.append(c)
            self.can = None

    def _pred_cov(self, t):
        if len(self.can['cov']) == 10:
            c = self.can
            dt, v = t - c['t_s'], c['s'][3:]
            F = np.hstack([np.eye(3), dt * np.eye(3), (-0.5 * dt * dt * float(np.linalg.norm(v)) * v)[:, None], 0.5 * dt * dt * np.eye(3)])
            return self.COV_K * F @ c['cov'] @ F.T
        return super()._pred_cov(t)


def check(tk, t, D, I):
    """記録を numpy の版で流しながら、同じ問いを C にも出して、答えと時間を比べる。"""
    import time
    if LIB is None:
        print('× C が無い')
        return 1
    M, ms, lib, G = {}, {}, LIB, globals()

    def pair(name, np_, c_):
        def f(*a):
            w = [time.perf_counter()]
            x = np_(*a)
            w.append(time.perf_counter())
            y = c_(*a)
            w.append(time.perf_counter())
            ms.setdefault(name, []).append((w[1] - w[0], w[2] - w[1]))
            flat = [None if q is None or q[0] is None else np.concatenate([np.ravel(np.asarray(e, float)) for e in q]) for q in (x, y)]
            bad = (flat[0] is None) != (flat[1] is None)
            M.setdefault(name, []).append((bad, 0.0 if bad or flat[0] is None else float(np.abs(flat[0] - flat[1]).max())))
            return x
        return f
    m, f, st, cr, sp = measure, fit, state_at, cross, spread

    def old(g):  # numpy の側（C を外して呼ぶ）
        def h(*a):
            G['LIB'] = None
            try:
                return g(*a)
            finally:
                G['LIB'] = lib
        return h
    G.update(measure=pair('measure', old(m), m), fit=pair('fit', old(f), f), state_at=pair('state_at', old(st), st), cross=pair('cross', old(cr), cr))
    sp = pair('spread', old(sp), sp)
    for i in range(len(t)):
        tk.update(i, float(t[i]), D[i], I[i])
        if tk.can is not None:
            sp(tk.can, tk.rim)
    ok = True
    for k, q in M.items():
        e, w = max(x[1] for x in q), 1000 * np.median(ms[k], 0)
        good = not any(x[0] for x in q) and e < (0.005 if k == 'measure' else 1e-6)
        ok &= good
        print(f"{'○' if good else '×'} {k}: {len(q)} 回、片方だけ {sum(x[0] for x in q)}、差の最大 {e:.1e}、numpy {w[0]:.2f}ms → C {w[1]:.2f}ms")
    return 0 if ok else 1


def main():
    import json
    import time

    import catch
    d = Path(sys.argv[2])
    m = json.loads((d / 'meta.json').read_text(encoding='utf-8'))
    D, I, t = np.load(d / 'depth.npy', mmap_mode='r'), np.load(d / 'ir.npy', mmap_mode='r'), np.array(m['frames']['timestamp_ms']) / 1000
    t = t - t[0]
    D, I = [np.array(x) for x in D], [np.array(x) for x in I]
    t0 = time.perf_counter()
    vc, sd, n = vert_map(*np.mean(I[:8], 0), m['intrinsics']['fx'] * m['base'] / np.maximum(np.median(D[:36:4], 0) * m['depth_scale'], 0.3))
    print(f'縦のずれ {np.round(vc, 3)}、残り {sd:.3f}、窓 {n}、{time.perf_counter() - t0:.2f} 秒')
    det, g2 = catch.make_session(None, m['intrinsics'], m['depth_scale'], np.array(D[:36:2]), m['floor'])[1], catch.FixGeom(m['floor'][:3], m['floor'][3], m['intrinsics'], m['floor'][4:7])
    tk, ms = IrTracker(catch.fly_geom(m['floor'], m['intrinsics']), det, 0.37, m['home'], 90, g2, vc, m['base']), {}
    if sys.argv[1] == 'check':
        return check(tk, t, D, I)
    for i in range(len(t)):
        a = time.perf_counter()
        tk.update(i, float(t[i]), D[i], I[i])
        ms.setdefault(tk.mode, []).append(1000 * (time.perf_counter() - a))
    for k, x in ms.items():
        print(k, len(x), '枚', '中央 %.1f、95%% %.1f、最大 %.1f ms' % (np.median(x), np.percentile(x, 95), max(x)))


if __name__ == '__main__':
    sys.exit(main())
