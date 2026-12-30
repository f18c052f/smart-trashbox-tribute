"""投げる段で、赤外線の画からゴミ箱の本当の位置を測り、座標合わせのずれを直す（numpy だけ。C があれば速い）。

なぜ: 機体は車輪の回り（オドメトリ）で自分の位置を知るので、すべりや向きのずれが、動くたびに足されていく。
2026-12-28 の床の試しでは、終わりに 27cm ずれていて、缶も「来て」も、そのぶん離れた所へ行っていた。

- 止まったとき（Spot）は、受けたあと（家から離れて止まっている所）と、家へ戻って止まった所で測る。赤外線の画を、座標合わせのときの「機体の無い明るさ」
  （calib-ir.npz）と比べて、暗くなった所にゴミ箱の輪郭を当てはめる。計算は別のプロセス（Pi で、C なら 0.1 秒ほど。numpy だけだと 1〜7 秒）。
- 走っているあいだ（Track、C があるとき）も、届いた画で続けて測り、輪の空回りで変わった向きと位置を、その場で直す（2026-12-29。床の 3 回目のやり直しでは、
  外れた 7 投のうち 3 投が、走り出しの空回りだった）。
- 画は、ふつうの画（点の照射あり）を使う。前は照射を 0.28 秒消して撮っていて、そのあいだに投げられた缶が見えず、3 投を外した（2026-12-29）。
  座標合わせのときに照射ありの明るさ（lit）が撮れていなければ、前の撮り方に戻る。
- 直すのは座標合わせ（rim.Calib の c0 と phi）。家は床の上の決まった点（Calib.home）なので、直すとオドメトリでの家の位置が変わり、機体は本当の家へ戻り直す。
- 画が合わないとき（人が前にいる、暗い）は直さない。5cm より大きい直しは、撮り直して 2 回同じになったときだけ。
- 輪が空回りすると、機体は 1 回の走りで 40° 近く向きを変えることがある（2026-12-29 の床の 3 回目。輪の数えでは 0° のまま）。
  離れた 2 か所の測りが、動いた長さで合えば、向きがどれだけ違っていても直す（前は 28° までで、12 投のうち 3 投を、20〜40cm ずれたまま受けに行った）。

python spot.py test            開発PC で: 動くたびにすべる機体のふりをして、直し続けられるかを見る
python spot.py check [記録]    C と numpy が同じ答えになるかと、時間（Pi で。どちらかを直したら流す）。記録: --look で残した投げのフォルダ
"""
import ctypes
import math
import threading
import time

import numpy as np

import irpt
import rim

IOU_OK = 0.85  # 重なりがこれ以上なら使う（2026-12-28 の部屋で 0.93〜0.96）
NEAR = 0.6  # 見込みからこれだけ（m）の範囲を探す
AGREE = 0.02  # 大きい直しのとき、2 回の測りがこれ以内（m）なら信じる
BIG = 0.05  # これより大きい直し（m）は 2 回測る
MOVE = 0.015  # これより大きくずれていたら（m）、家へ戻り直す
AGAIN = 0.03  # これより大きく直したら（m）、戻り直したあとでもう一度測る
TRY = 3  # 合わなかったとき、続けて撮る回数
TRY_SLOW = 3.0  # 大きなずれが見つかっていて、まだ直せていないときは、あきらめずにこの間隔（s）で撮り続ける
IOU_SURE = 0.93  # 2 か所の測りが 28° より大きな向きのずれを示すとき、両方の重なりがこれ以上なら信じる（床では 0.96 以上だった）
STILL = 0.25  # 止まってからこれだけ（s）待って撮る
MOVED = 50.0  # 前に測ってからこれだけ（mm）動いたら、次に止まったときに測る
SKIP = (7, 2, 1)  # 粗い・中・細かい で、画素を何個おきに見るか（全部見ると Pi で 1.7 秒かかる。2026-12-28 の画 7 枚で、違いは 0〜6mm）
PHI_L = 0.15  # 向きを直す強さ: 2 点の間 L（m）で L²/(L²+PHI_L²)
PHI_MIN = 0.15  # 2 点がこれより近ければ、向きは直さない


def outline(im, bright, geom, rim_h, near, k=1.0, search=0.06, skip=SKIP, at=(0, 0), size=None):
    """near（床の m）から search の範囲で、ゴミ箱の輪郭を当てはめる。im・bright: 赤外線の画（8bit）と、機体の無いときの明るさ（float32）の同じ窓。
    at: 窓の左上の画素 (u, v)、size: 画の全体 (高さ, 幅)。k: 部屋の明るさの比。戻り値: dict(c, iou=まわりだけの重なり, edge=探した範囲の端に当たったか、cut=画の外へ切れているか)。"""
    if irpt.LIB is None:
        return outline_np(im, bright, geom, rim_h, near, k, search, skip, at, size)
    (h, w), size = im.shape, size or im.shape
    g = irpt._Bin((ctypes.c_double * 9)(*geom.R.ravel()), (ctypes.c_double * 3)(*geom.foot), geom.fx, geom.fy, geom.ppx, geom.ppy, -float(geom.foot @ geom.n),
                  rim_h, rim.BIN_H, rim.BIN_R_TOP, rim.BIN_R_BOT, rim.BASE_R)
    out = (ctypes.c_double * 6)()
    ok = irpt.LIB.bin_fit(im.ctypes.data, im.strides[0], bright.ctypes.data, bright.strides[0] // 4, *at, w, h, size[1], size[0], ctypes.byref(g), k, 0.5, rim.IR_BLACK,
                          (ctypes.c_double * 2)(*near), search, (ctypes.c_int * 3)(*skip), 0.03, out)
    return dict(c=np.array(out[:2]), iou=out[2], edge=bool(out[4]), cut=bool(out[5])) if ok == 1 else dict(c=None, iou=0.0, edge=True, cut=True)


def outline_np(im, bright, geom, rim_h, near, k=1.0, search=0.06, skip=SKIP, at=(0, 0), size=None):
    """outline の、もとの式。"""
    mask = rim.dark_mask((np.asarray(im, float) - rim.IR_BLACK) / k + rim.IR_BLACK, bright)
    if any(at) or size and tuple(size) != im.shape:
        full = np.zeros(size, bool)
        full[at[1]:at[1] + im.shape[0], at[0]:at[0] + im.shape[1]] = mask
        mask = full
    s = rim.bin_silhouette(mask, geom, rim_h, near, search=search, skip=skip)
    if s['c'] is None:
        return dict(c=None, iou=0.0, edge=True, cut=True)
    return dict(c=s['c'], iou=float(near_iou(mask, geom, rim_h, s['c'])), edge=bool(np.max(np.abs(s['c'] - np.asarray(near, float))) > search), cut=s['cut'])


def usable(r, geom, rim_h, size):
    """outline の答え r を使ってよいか。下が画の外へ切れていても、口がまるごと写っていれば使う（床の 6 投目。切れ始めても、値は 2mm も跳ばなかった）。"""
    if r['c'] is None or r['edge']:
        return False
    if not r['cut']:
        return True
    a = np.arange(0, 2 * np.pi, np.pi / 4)
    P = np.stack([r['c'][0] + rim.BIN_R_TOP * np.cos(a), r['c'][1] + rim.BIN_R_TOP * np.sin(a), np.full(8, rim_h)], -1) @ geom.R + geom.foot
    u, v = geom.fx * P[:, 0] / P[:, 2] + geom.ppx, geom.fy * P[:, 1] / P[:, 2] + geom.ppy
    return bool(P[:, 2].min() > 0.3 and u.min() > 2 and v.min() > 2 and u.max() < size[1] - 3 and v.max() < size[0] - 3)


def light_ratio(im, bright):
    """撮ったときの部屋の明るさ ÷ 座標合わせのとき（画の下半分、間引いて見る）。暗すぎれば None。"""
    h = im.shape[0] // 2
    im, b = np.asarray(im[h::3, ::3], np.float32) - rim.IR_BLACK, np.asarray(bright[h::3, ::3], np.float32) - rim.IR_BLACK
    ok = (b > 5) & (im < 235)
    return float(np.median(im[ok] / b[ok])) if ok.sum() >= 5000 // 9 else None


def window(geom, rim_h, near, m, size):
    """near のまわり m（m）の床と、その上のゴミ箱が写る、画の窓 (u0, u1, v0, v1)。"""
    P = np.array([[near[0] + a, near[1] + b, z] for a in (-m, m) for b in (-m, m) for z in (0.0, rim_h)]) @ geom.R + geom.foot
    if P[:, 2].min() < 0.3:
        return None
    u, v = geom.fx * P[:, 0] / P[:, 2] + geom.ppx, geom.fy * P[:, 1] / P[:, 2] + geom.ppy
    q = int(max(0, u.min() - 1)), int(min(size[1], u.max() + 2)), int(max(0, v.min() - 1)), int(min(size[0], v.max() + 2))
    return q if q[1] - q[0] >= 10 and q[3] - q[2] >= 10 else None


def measure(im, bright, geom, rim_h, near):
    """赤外線の画 im から、見込み near（床の m）の近くのゴミ箱の中心を測る。bright: 機体の無いときの明るさ。
    戻り値: dict(c, iou, k=部屋の明るさの比) か dict(c=None, why)。"""
    im, bright = np.ascontiguousarray(im if im.dtype == np.uint8 else np.clip(np.round(im), 0, 255).astype(np.uint8)), np.ascontiguousarray(bright, np.float32)
    k = light_ratio(im, bright)
    if k is None:
        return dict(c=None, iou=0.0, why='暗すぎる')
    if not 0.15 < k < 6:
        return dict(c=None, iou=0.0, k=k, why='部屋の明るさが変わりすぎた')
    mask = rim.dark_mask((im - np.float32(rim.IR_BLACK)) / np.float32(k) + np.float32(rim.IR_BLACK), bright)
    near = np.asarray(near, float)

    def fit(c):
        for _ in range(3):
            s = outline(im, bright, geom, rim_h, c, k)
            if s['c'] is None or np.max(np.abs(s['c'] - c)) < 0.055:
                break
            c = s['c']  # 探した範囲の端に当たった。そこを真ん中にして、もう一度
        return dict(s, use=usable(s, geom, rim_h, im.shape))

    # 見込みの所を先に見て、はっきり合えばそれを使う。広く探すほうだけだと、立っている人が床の照り返しをさえぎった暗い所を、
    # ゴミ箱と間違えた（2026-12-30 14:10 の画。69cm ずれた所で重なり 0.87、本当の所は 0.96）。
    S = [fit(near)]
    if not (S[0]['use'] and S[0]['iou'] >= IOU_SURE):
        c = rim.bin_find(mask, geom, rim_h, r=(near[0] - NEAR, near[0] + NEAR), f=(max(0.8, near[1] - NEAR), near[1] + NEAR))
        if c is not None:
            S.append(fit(c))
        elif not S[0]['use'] or S[0]['iou'] < IOU_OK:
            return dict(c=None, iou=0.0, k=k, why='見つからない')
    s = max(S, key=lambda q: (q['use'], q['iou']))
    if not s['use']:
        return dict(c=None, iou=float(s['iou']), k=k, why='画の端')
    return dict(c=s['c'], iou=s['iou'], k=k)


def near_iou(mask, geom, rim_h, c, grow=0.03):
    """輪郭のすぐまわり（grow m 太らせた中）だけで見た重なり。離れた所の暗い物（人の足など）に左右されない。"""
    H, W = mask.shape
    P = np.array([[c[0] + a, c[1] + b, z] for a in (-0.3, 0.3) for b in (-0.3, 0.3) for z in (0.0, rim_h)]) @ geom.R + geom.foot
    u, v = geom.fx * P[:, 0] / P[:, 2] + geom.ppx, geom.fy * P[:, 1] / P[:, 2] + geom.ppy
    vv, uu = np.mgrid[int(max(0, v.min())):int(min(H, v.max() + 1)), int(max(0, u.min())):int(min(W, u.max() + 1))]
    rays = np.stack([(uu.ravel() - geom.ppx) / geom.fx, (vv.ravel() - geom.ppy) / geom.fy, np.ones(uu.size)], -1) @ geom.R.T
    h = -float(geom.foot @ geom.n)
    hit, base = rim._silhouette(rays, h, c, rim_h)
    wide, _ = rim._silhouette(rays, h, c, rim_h, grow)
    m = mask[vv.ravel(), uu.ravel()] & wide & ~base
    return np.sum(hit & m) / max(1, np.sum(hit | m))


def same_len(la, lb):
    """輪の数えで動いた長さ la と、測った長さ lb（m）が合うか。"""
    return abs(lb - la) < AGREE + 0.08 * la


def correct(cal, odo, q, prev=None, sure=False):
    """測った組（オドメトリ odo mm・床 q m）で cal をその場で直す。prev: 前に測った組。
    向きを 1 回に直すのは 0.35rad（20°）まで。sure（どちらの測りも確か）で、動いた長さも合うときは、いくらでも直す。
    戻り値: dict(err=直す前のずれ m, dphi=向きの直し rad)。"""
    odo, q = np.asarray(odo, float), np.asarray(q, float)
    err, dphi = q - cal.to_floor(odo), 0.0
    if prev is not None:
        a, b = cal.vec(odo - prev[0]), q - prev[1]
        la, lb = float(np.hypot(*a)), float(np.hypot(*b))
        if min(la, lb) > PHI_MIN and 0.8 < lb / la < 1.25:
            d = math.atan2(a[0] * b[1] - a[1] * b[0], a @ b)
            if abs(d) > 0.35 and sure and same_len(la, lb):
                dphi = d  # 空回りで回った。少しずつではなく、一度に直す
            else:
                dphi = max(-0.35, min(0.35, d)) * la * la / (la * la + PHI_L ** 2)
    phi = cal.phi + dphi
    c, s = math.cos(phi), math.sin(phi)
    cal.set(q - np.array([[c, -s], [s, c]]) @ odo * cal.scale / 1000.0, phi)
    return dict(err=err, dphi=dphi)


def _worker(conn, bright, geom, rim_h):
    try:
        conn.send(('ready', irpt.LIB is not None))
        while True:
            msg = conn.recv()
            if msg is None:
                break
            t0 = time.perf_counter()
            r = measure(*msg[1:2], bright, geom, rim_h, msg[2]) if msg[0] == 'spot' else follow(*msg[1:], bright, geom, rim_h)
            r['ms'] = 1000 * (time.perf_counter() - t0)
            conn.send((msg[0], r))
    except (EOFError, KeyboardInterrupt):
        pass


def follow(im, at, k, near, bright, geom, rim_h):
    """走っているあいだの 1 枚: 窓 im（左上 at）で、near の近くを測る。"""
    h, w = im.shape
    b, c = bright[at[1]:at[1] + h, at[0]:at[0] + w], np.asarray(near, float)
    for _ in range(2):
        r = outline(im, b, geom, rim_h, c, k, T_SEARCH, T_SKIP, at, bright.shape)
        if r['c'] is None or np.max(np.abs(r['c'] - c)) < T_SEARCH - 0.005:
            break
        c = r['c']  # 探した範囲の端に当たった。そこを真ん中にして、もう一度
    return r


class Proc:
    """measure（止まったとき）と follow（走っているあいだ）を別のプロセス（Pi の別のコア）で回す。缶を追う流れを遅らせない。
    fast: C が使えるか（使えなければ、走っているあいだは測らない）。"""

    def __init__(self, bright, geom, rim_h):
        from multiprocessing import get_context
        ctx = get_context('spawn')
        self.conn, child = ctx.Pipe()
        self.p = ctx.Process(target=_worker, args=(child, bright, geom, rim_h), daemon=True)
        self.p.start()
        r = self.conn.recv() if self.conn.poll(60.0) else (None,)
        if r[0] != 'ready':
            raise RuntimeError('位置を測り直すプロセスが始まらない')
        self.fast, self.got = r[1], {}

    def ask(self, im, near):
        self.conn.send(('spot', im, near))

    def ask_follow(self, im, at, k, near):
        self.conn.send(('follow', im, at, k, near))

    def poll(self, kind='spot'):
        while self.conn.poll():
            q, r = self.conn.recv()
            self.got[q] = r
        return self.got.pop(kind, None)

    def close(self):
        try:
            self.conn.send(None)
            self.p.join(3.0)
        except (OSError, EOFError):
            pass
        if self.p.is_alive():
            self.p.terminate()


class Inline:
    """Proc と同じ受け口で、その場で計算する（試し用）。"""

    fast = True

    def __init__(self, bright, geom, rim_h):
        self.a, self.got = (np.ascontiguousarray(bright, np.float32), geom, rim_h), {}

    def ask(self, im, near):
        self.got['spot'] = measure(im, *self.a, near)

    def ask_follow(self, im, at, k, near):
        self.got['follow'] = follow(im, at, k, near, *self.a)

    def poll(self, kind='spot'):
        return self.got.pop(kind, None)

    def close(self):
        pass


class Spot:
    """いつ撮り、どう直すか。do_run の 1 周ごとに step を呼ぶ。
    shooter: request()（撮り始める）と take()（撮れていれば画、まだなら None）を持つもの（LiveCam・FakeSpot）。"""

    def __init__(self, cal, shooter, proc, ev, on_fix, save=None):
        self.cal, self.sh, self.proc, self.ev, self.on_fix, self.save = cal, shooter, proc, ev, on_fix, save
        self.prev = None  # 前に測った組 (odo, 床, 重なり)
        self.last = None  # 最後に測った（あきらめた）ときの odo。None なら、止まりしだい測る
        self.state = 'idle'  # idle → shot（撮っている）→ calc（計算を待つ）→ idle
        self.pos, self.t_still = None, 0.0
        self.odo = None
        self.first = None  # 大きい直しの 1 回目 (odo, 床, 重なり)。同じ所か、次に止まった所の測りと合えば、両方を信じる
        self.n_bad, self.t_next = 0, 0.0
        self.at_bad = None  # 合わなかった所の odo。ほかの所で撮るときは、数え直す
        self.n_ok = self.n_ng = 0
        self.where = ''

    @property
    def settled(self):
        """いま止まっている所の測りが済んでいるか。"""
        return self.state == 'idle' and self.last is not None and self.pos is not None and np.hypot(*(self.pos - self.last)) < MOVED

    def step(self, odo, ok, where, now=None):
        """odo: 機体の様子の (x, y) mm か None。ok: いま撮ってよいか（缶を追っていない）。where: 'home' か 'after'（記録用）。"""
        now = time.monotonic() if now is None else now
        if odo is None:
            return
        p = np.asarray(odo, float)
        if self.pos is None or np.hypot(*(p - self.pos)) > 2.0:  # 動いている
            self.pos, self.t_still = p, now
        if self.state == 'shot':
            im = self.sh.take()
            if im is not None:
                if np.hypot(*(p - self.odo)) > 3.0:  # 撮っているあいだに動いた
                    self.state = 'idle'
                else:
                    self.proc.ask(im, self.cal.to_floor(self.odo))
                    self.state = 'calc'
            elif now - self.t_shot > 3.0:
                self.state = 'idle'
                self.t_next = now + 1.5
        elif self.state == 'calc':
            r = self.proc.poll()
            if r is not None:
                self.state = 'idle'
                self._result(r, now)
        elif ok and now - self.t_still >= STILL and now >= self.t_next and (self.last is None or np.hypot(*(p - self.last)) > MOVED):
            self.odo, self.where, self.t_shot = p, where, now
            if self.at_bad is not None and np.hypot(*(p - self.at_bad)) > MOVED:
                self.n_bad, self.at_bad = 0, None
            self.sh.request()
            self.state = 'shot'

    def _agree(self, a, b):
        """2 つの測り (odo, 床) が互いに合うか。同じ所なら床の位置が、離れた所なら動いた長さが合うこと（向きは、ずれていてよい）。"""
        d, e = self.cal.vec(b[0] - a[0]), b[1] - a[1]
        la, lb = float(np.hypot(*d)), float(np.hypot(*e))
        if la < PHI_MIN:
            return float(np.hypot(*(e - d))) < AGREE
        turn = math.acos(max(-1.0, min(1.0, float(d @ e) / (la * lb + 1e-9))))
        return same_len(la, lb) and (turn < 0.5 or min(a[2], b[2]) >= IOU_SURE)

    def _result(self, r, now):
        if r['c'] is None or r['iou'] < IOU_OK:
            self.n_bad += 1
            self.n_ng += 1
            self.at_bad = self.odo
            self.t_next = now + (1.5 if self.n_bad < TRY else TRY_SLOW)
            self.ev('spot', ok=False, where=self.where, odo=self.odo, **{k: v for k, v in r.items()})
            if self.n_bad == TRY:
                self.on_fix(None, self.where, self.odo)
            if self.n_bad >= TRY and self.first is None:  # ここではあきらめる（次に動いて止まったら、また測る）
                self.last, self.n_bad = self.odo, 0
            return
        q = np.asarray(r['c'], float)
        err = q - self.cal.to_floor(self.odo)
        big = float(np.hypot(*err))
        self.n_bad = 0
        pair = self.first is not None and self._agree(self.first, (self.odo, q, r['iou']))
        if big > BIG and not pair:
            self.ev('spot', ok=True, where=self.where, odo=self.odo, q=q, err=err, iou=r['iou'], k=r['k'], ms=r.get('ms'), blind=getattr(self.sh, 'blind_ms', None), used=False)
            self.first, self.last = (self.odo, q, r['iou']), None  # すぐもう一度撮る。その前に動いたら、次に止まった所で（前に測った家のそばでも）必ず測る
            return
        ref = self.prev  # 向きを出す相手。直前の測りとの組のほうが、いまの向きに近い（同じ所の 2 回目なら向きは出ないので、その前の組を使う）
        if pair and np.hypot(*self.cal.vec(self.odo - self.first[0])) > PHI_MIN:
            ref = self.first
        f = correct(self.cal, self.odo, q, ref, ref is not None and min(ref[2], r['iou']) >= IOU_SURE)
        self.first = None
        self.prev, self.last = (self.odo, q, r['iou']), self.odo
        self.n_ok += 1
        self.ev('spot', ok=True, where=self.where, odo=self.odo, q=q, err=err, iou=r['iou'], k=r['k'], ms=r.get('ms'), blind=getattr(self.sh, 'blind_ms', None), used=True,
                dphi=f['dphi'], c0=self.cal.c0, phi=self.cal.phi)
        if self.save:
            self.save()
        if big > AGAIN:
            self.last = None  # 戻り直したあとで、もう一度測る
        if self.on_fix(dict(err=err, big=big, q=q, dphi=f['dphi']), self.where, self.odo) is False:
            self.last = self.odo  # もう戻り直さないので、測り直しもしない

    def rebase(self, fn):
        """機体がオドメトリの原点を取り直した（catch.Rezero）。覚えている位置を、fn（前の座標 mm → 新しい座標 mm）で移す。"""
        self.pos, self.last, self.odo, self.at_bad = (None if o is None else fn(o) for o in (self.pos, self.last, self.odo, self.at_bad))
        self.prev, self.first = (None if m is None else (fn(m[0]), *m[1:]) for m in (self.prev, self.first))

    def close(self):
        self.proc.close()


T_SEARCH, T_SKIP = 0.08, (9, 3, 2)  # 走っているあいだ: 探す範囲（m）と、3 段で画素を何個おきに見るか（細かさは 1mm ほどで足りる）
T_IOU = 0.80  # 重なりがこれ以上なら使う（2026-12-29 の床の、走っているあいだの 572 枚では、99% が 0.85 以上）
T_WIN = 0.30  # 向きを出すのに使う、直近の動き（s）
T_SD, T_PHI = 5.0, math.radians(8.0)  # 測りの揺れ（mm）と、T_WIN のあいだに変わりうる向き（1σ）。動きが短いときは、向きを前の値に寄せる
T_LATE = 0.005  # 画の時刻の機体の位置は、様子を受けた時刻でみて、これだけ（s）あとの値と合う（床の 11 投の画と様子を比べた）
T_JUMP = 0.06  # 見込みからこれより離れていたら（m）、次の測りと合うまで使わない


class Track:
    """走っているあいだ、届いた画でゴミ箱の本当の位置を続けて測り、座標合わせ（cal）の位置と向きをその場で直す。
    輪が空回りすると、機体は数えないまま向きを変え、進みも短くなる。飛んでいるゴミへ走る 0.3〜0.7 秒のうちに直せば、行き先を直せる。
    odo_at(t): 画の時刻 t（s）の、オドメトリの位置（mm）。まだ分からなければ None。"""

    def __init__(self, cal, proc, geom, rim_h, bright, odo_at):
        self.cal, self.proc, self.geom, self.rim_h, self.bright, self.odo_at = cal, proc, geom, rim_h, np.ascontiguousarray(bright, np.float32), odo_at
        self.wait = None  # 答えを待っている画の時刻
        self.k = None  # 部屋の明るさの比
        self.P = []  # 使った測り (時刻, 床 r・f mm, オドメトリ x・y mm)
        self.phi = []  # そのときの向き (時刻, rad)
        self.path = []  # 測った位置 (時刻, r, f)。投げの結果を本当の位置で出すため
        self.odd = None  # 見込みから離れていた測り (時刻, ずれ m)
        self.n = self.n_bad = 0
        self.ms = []

    def step(self, t, im, moving, now=None):
        """画 1 枚ごとに呼ぶ。t: 画の時刻（s）、im: 左の赤外線の画、moving: 機体が動いているか。戻り値: 座標合わせを直したら True。"""
        fixed = False
        r = self.proc.poll('follow')
        if r is not None and self.wait is not None:
            fixed, self.wait = self._result(self.wait, r), None
        if not moving:
            if self.P and t - self.P[-1][0] > 0.5:
                self.P, self.phi, self.odd = [], [], None
            return fixed
        if self.wait is not None and t - self.wait < 1.0 or im is None:
            return fixed
        odo = self.odo_at(t + T_LATE)
        if odo is None:
            return fixed
        if self.k is None or not self.P:
            self.k = light_ratio(im, self.bright) or 1.0
        near = self.cal.to_floor(odo)
        w = window(self.geom, self.rim_h, near, T_SEARCH * 2 + 0.25, im.shape)
        if w is not None:
            self.proc.ask_follow(im[w[2]:w[3], w[0]:w[1]].copy(), (w[0], w[2]), self.k, near)
            self.wait = t
        return fixed

    def _result(self, t, r):
        self.ms.append(r.get('ms', 0.0))
        odo = self.odo_at(t + T_LATE)
        if r['iou'] < T_IOU or odo is None or not usable(r, self.geom, self.rim_h, self.bright.shape):
            self.n_bad += 1
            return False
        err = r['c'] - self.cal.to_floor(odo)
        if float(np.hypot(*err)) > T_JUMP and not (self.odd is not None and t - self.odd[0] < 0.4 and float(np.hypot(*(err - self.odd[1]))) < T_JUMP / 2):
            self.odd = (t, err)
            return False
        self.odd = None
        self.n += 1
        self.path = [q for q in self.path if t - q[0] < 5.0] + [(t, *map(float, r['c']))]
        self.P = [q for q in self.P if t - q[0] < T_WIN] + [(t, *(1000 * r['c']), *odo)]
        # 向き: T_WIN 前の向きを見込みに、そのあいだの動きが合うように回す（同じ測りを 2 度使わない）
        if not self.phi:
            self.phi = [(t - T_WIN, self.cal.phi)]  # 走り出す前の向き
        while len(self.phi) > 1 and t - self.phi[1][0] >= T_WIN - 0.02:
            self.phi.pop(0)
        phi0 = self.phi[0][1]
        W, m = np.array(self.P), self.cal.scale
        a, b = m * (W[:, 3:] - W[:, 3:].mean(0)), W[:, 1:3] - W[:, 1:3].mean(0)
        c, s = math.cos(phi0), math.sin(phi0)
        a = a @ np.array([[c, s], [-s, c]])
        phi = phi0 + math.atan2(float((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum()), float((a * b).sum()) + (T_SD / T_PHI) ** 2)
        self.phi.append((t, phi))
        L = W[-3:]
        c, s = math.cos(phi), math.sin(phi)
        self.cal.set((L[:, 1:3].mean(0) - np.array([[c, -s], [s, c]]) @ L[:, 3:].mean(0) * m) / 1000.0, phi)
        return True

    def rebase(self):
        """機体がオドメトリの原点を取り直した: 前の座標で覚えた動きを捨てる（次に動き出したら、また集める）。"""
        self.P, self.phi, self.odd = [], [], None

    def at(self, t):
        """時刻 t の、測った本当の位置（m）。前後 0.15 秒以内に測りが無ければ None。"""
        q = np.array(self.path)
        if len(q) < 2 or not (q[0, 0] <= t <= q[-1, 0]):
            return None
        i = int(np.searchsorted(q[:, 0], t))
        a, b = q[max(0, i - 1)], q[min(len(q) - 1, i)]
        return None if b[0] - a[0] > 0.15 else np.array([np.interp(t, q[:, 0], q[:, 1]), np.interp(t, q[:, 0], q[:, 2])])


class Slipper:
    """開発PC の試し: 機体の本当の位置が、オドメトリから少しずつずれていくふり（向きが 1m あたり deg 度ずつ、長さが scale 倍）。"""

    def __init__(self, cal, deg_per_m, scale=None, odo=(0.0, 0.0)):
        self.p, self.q = np.array(odo, float), cal.to_floor(odo)
        self.phi, self.k, self.scale = cal.phi, math.radians(deg_per_m) / 1000.0, cal.scale if scale is None else scale
        self.lock, self.seq = threading.Lock(), None

    def move(self, odo, seq=None):
        """seq: オドメトリの原点の番号。変わったら、数え始めが移っただけで、機体は動いていない。"""
        with self.lock:
            if seq != self.seq and self.seq is not None:
                self.p = np.array(odo, float)
            self.seq = seq
            d = np.asarray(odo, float) - self.p
            n = float(np.hypot(*d))
            if n < 0.5:
                return
            self.phi += self.k * n
            c, s = math.cos(self.phi), math.sin(self.phi)
            self.q = self.q + np.array([[c, -s], [s, c]]) @ d * self.scale / 1000.0
            self.p = np.asarray(odo, float).copy()


def _test():
    """すべる機体のふり: 投げるたびに受けに行って戻る。直さないときと、直すときの、家の本当のずれと受けた所のずれを比べる。
    ずれ方（1m 走るごとに 5°）は、直さないと 12 回で床の実際（27cm）ほどになるように決めた。
    「急ぐ」は、受けた所で 1 回しか測れずに家へ戻るとき（投げる段の実際。2026-12-29 の床で、大きいずれが残り続けた）。1m ごとに 9° ずれる。"""
    import detect
    intr = dict(width=848, height=480, fx=425.6, fy=425.6, ppx=423.0, ppy=240.6)
    t, ro, h = math.radians(10.5), math.radians(-0.9), 1.11
    g = detect.Geom([math.sin(ro), -math.cos(t) * math.cos(ro), -math.sin(t) * math.cos(ro)], h, intr)
    v, u = np.mgrid[0:480, 0:848]
    ray = np.stack([(u.ravel() - 423.0) / 425.6, (v.ravel() - 240.6) / 425.6, np.ones(u.size)], -1) @ g.R.T
    rng = np.random.default_rng(2)
    bright = 37.0 + rng.normal(0, 0.3, (480, 848))

    def shoot(q, light, person):
        hit, base = rim._silhouette(ray, h, q, 0.37)
        im = np.where(hit, 17.0, np.where(base & (rng.random(u.size) < 0.4), 70.0, 16 + 21.0 * light)).reshape(480, 848)
        if person:  # 人の足が前に立つ
            P = np.array([q[0] + 0.05, q[1] - 0.3, 0.3]) @ g.R + g.foot
            x = int(g.fx * P[0] / P[2] + g.ppx)
            im[150:, x - 35:x + 35] = 18.0
        return im + rng.normal(0, 1, im.shape)

    class Sh:
        def request(self):
            pass

        def take(self):
            return shoot(self.q, self.light, self.person)
    bad, plain = 0, {}
    for fix, hurry, spin in ((False, False, False), (True, False, False), (True, True, False), (True, False, True), (True, True, True)):
        cal = rim.Calib((-0.1, 2.1), 0.05)
        sl = Slipper(rim.Calib(cal.c0 + (0.03, -0.02), cal.phi + 0.03), 9.0 if hurry else 5.0, 0.99)
        sh, n_fix, clock = Sh(), [], [0.0]
        seen = []
        sp = Spot(cal, sh, Inline(bright, g, 0.37), lambda *a, **k: seen.append(k), lambda r, w, o: n_fix.append(r))
        miss, home, where_to = [], [], np.random.default_rng(2)  # 落ちる所は、撮った回数によらず同じにする（直し方どうしを比べられるように）

        def settle(where, light=1.0, person=False):
            sh.q, sh.light, sh.person = sl.q, light, person
            for _ in range(400 if fix else 0):
                clock[0] += 0.05
                n, m = len(n_fix), len(seen)
                sp.step(sl.p, True, where, clock[0])
                if where == 'home' and len(n_fix) > n and n_fix[-1] and n_fix[-1]['big'] > MOVE:
                    sl.move(cal.to_odo(cal.home))
                    sh.q = sl.q
                if sp.settled or (hurry and where == 'after' and len(seen) > m):
                    break
        settle('home')
        for i in range(12):
            L = cal.home + where_to.uniform(-0.45, 0.45, 2)
            q0, slip = sl.q, spin and i in (2, 6)  # 走り出しで輪2 が空回りして、数えないまま 37° 回り、進みも 2 割短い回（2026-12-29 の 9 投目）
            if slip:  # 空回りしたのは、遠くへ強く走った回
                L = cal.home + 0.4 * (L - cal.home) / np.hypot(*(L - cal.home))
            sl.phi -= 0.65 * slip
            sl.move(cal.to_odo(L))
            sl.q = sl.q - 0.2 * slip * (sl.q - q0)
            miss.append(1000 * float(np.hypot(*(sl.q - L))))
            settle('after', light=0.7 if i > 5 else 1.0, person=i in (3, 8))
            sl.move(cal.to_odo(cal.home))
            settle('home', light=0.7 if i > 5 else 1.0, person=i == 9)
            home.append(1000 * float(np.hypot(*(sl.q - cal.home))))
        print((('急いで直す' if hurry else '直す  ') if fix else '直さない') + ('・3 と 7 回目で空回り' if spin else ''), '受ける所のずれ mm:', ' '.join(f'{x:.0f}' for x in miss), '／ 家のずれ mm:', ' '.join(f'{x:.0f}' for x in home),
              f'／ 使った {sp.n_ok}・合わない {sp.n_ng}')
        if spin:  # 空回りした回そのものは外れる。ほかの回が、空回りの無いときと同じほどに戻っていればよい
            bad |= int(max(m - m0 for i, (m, m0) in enumerate(zip(miss, plain[hurry])) if i not in (2, 6)) > 30 or max(home) > 40)
        elif fix:
            plain[hurry] = miss
            bad |= int(float(np.median(miss[1:])) > (50 if hurry else 30) or max(miss[1:]) > (100 if hurry else 60) or max(home) > (40 if hurry else 25))  # 人が前にいて測れなかった次の回は、大きめに残る
    print('○ 直し続けられる' if not bad else '× ずれが残る')
    return bad


def _check(rec=None):
    """同じ画を C と numpy で測って、答えと時間を比べる。rec: --look で残した投げ（ir.npy と meta.json）。無ければ、描いた画。"""
    import json
    from pathlib import Path

    import detect
    if irpt.LIB is None:
        print('× C が無い')
        return 1
    rng, ims = np.random.default_rng(1), []
    if rec:
        m = json.loads((Path(rec) / 'meta.json').read_text(encoding='utf-8'))
        a = np.array(np.load(Path(rec) / 'ir.npy', mmap_mode='r'))
        g, home = detect.Geom(m['floor'][:3], m['floor'][3], m['intrinsics']), np.array(m['calib']['home'])
        bright = np.percentile(a, 88, axis=0).astype(np.float32)  # 機体の無い明るさの代わり（短い記録なので、機体が居続けた所は暗いまま）
        ims = [(a[i], home) for i in range(0, len(a), 3)]
    else:
        intr = dict(width=848, height=480, fx=425.6, fy=425.6, ppx=423.0, ppy=240.6)
        t, ro = math.radians(10.5), math.radians(-0.9)
        g = detect.Geom([math.sin(ro), -math.cos(t) * math.cos(ro), -math.sin(t) * math.cos(ro)], 1.11, intr)
        v, u = np.mgrid[0:480, 0:848]
        ray = np.stack([(u.ravel() - 423.0) / 425.6, (v.ravel() - 240.6) / 425.6, np.ones(u.size)], -1) @ g.R.T
        bright = (45.0 + rng.normal(0, 8, (480, 848))).astype(np.float32)
        for _ in range(12):
            q = np.array([rng.uniform(-0.9, 0.9), rng.uniform(1.5, 2.8)])
            hit, base = rim._silhouette(ray, 1.11, q, 0.37)
            im = np.where(hit, 18.0, np.where(base & (rng.random(u.size) < 0.4), 70.0, 16 + 0.9 * (bright.ravel() - 16)))
            ims.append(((im + rng.normal(0, 1.5, im.shape)).reshape(480, 848).clip(0, 255).astype(np.uint8), q))
    bad, ms, worst = 0, {}, 0.0
    for im, q in ims:
        im, k = np.ascontiguousarray(im), light_ratio(im, bright) or 1.0
        near = q + rng.uniform(-0.04, 0.04, 2)
        w = window(g, 0.37, near, 0.41, im.shape)
        for name, a in (('止まったとき', (im, bright, g, 0.37, near, k)),
                        ('走っているあいだ', (im[w[2]:w[3], w[0]:w[1]].copy(), bright[w[2]:w[3], w[0]:w[1]], g, 0.37, near, k, T_SEARCH, T_SKIP, (w[0], w[2]), im.shape))):
            t = [time.perf_counter()]
            x = outline_np(*a)
            t.append(time.perf_counter())
            y = outline(*a)
            t.append(time.perf_counter())
            ms.setdefault(name, []).append((1000 * (t[1] - t[0]), 1000 * (t[2] - t[1])))
            if (x['c'] is None) != (y['c'] is None) or (x['edge'], x['cut']) != (y['edge'], y['cut']):
                bad += 1
            elif x['c'] is not None:
                worst = max(worst, 1000 * float(np.abs(x['c'] - y['c']).max()), 100 * abs(x['iou'] - y['iou']))
        t0 = time.perf_counter()
        measure(im, bright, g, 0.37, near)
        ms.setdefault('探すところから', []).append((0.0, 1000 * (time.perf_counter() - t0)))
    good = not bad and worst < 0.5
    print(f"{'○' if good else '×'} 輪郭の当てはめ: {len(ims)} 枚、片方だけ {bad}、差の最大 {worst:.3f}（位置 mm か、重なり %）。"
          + '、'.join(f'{q}: numpy {np.median(x, 0)[0]:.0f}ms → C {np.median(x, 0)[1]:.1f}ms' for q, x in ms.items()))
    return 0 if good else 1


if __name__ == '__main__':
    import sys
    if sys.argv[1:] == ['test']:
        import catch  # noqa: F401
        sys.exit(_test())
    if sys.argv[1:2] == ['check']:
        sys.exit(_check(*sys.argv[2:3]))
    print(__doc__)
