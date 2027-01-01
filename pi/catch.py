"""Pi で動かすプログラムの本体。カメラ → 投げた物の検出と予測（detect.py・irpt.py）→ 床の座標を機体の座標に直す → 中継へ 1 秒に 60 回送る。

Pi では ~/trashbox/ に、このフォルダの中身を置く（../deploy.sh）。
使うのは numpy・pyrealsense2（カメラを使うときだけ）と、あれば pyserial（Linux で無ければ proto.py が termios で開く）。
動いているあいだは状態のページ（ui.py）を出す: 同じネットワークのスマホで http://<Pi の IP アドレス>:8081/ 、Pi につないだ画面で http://localhost:8081/ 。
操作（始める・次へ、この段を終える、止める）は、ページのボタン・Pi につないだキーボード・中継の BOOT のどれでもできる（ctl.py の表）。

python3 catch.py session [--plan basic|day3|demo] [--from place|floor|calib|follow|run|gesture] [--dir ~/trashbox]
  始めから終わりまでのひと続き。--plan で段の並びを選ぶ（下の PLANS）:
    basic: 機体を待つ → 床 → 座標合わせ → ついてくる → 投げる
    day3:  置く → 機体を待つ → 床 → 座標合わせ → 投げる（入った・外れた を数える）→ 呼ぶ・離れて
    demo:  置く → 機体を待つ → 床 → 座標合わせ → 投げる・呼ぶ。終えると「もう一度」か「Pi を切る」を選ぶ。ふだんの形。電源を入れたら autostart/ が自分で流す
  床・座標合わせは --dir に floor.json・calib.json・calib-ir.npz（機体の無いときの赤外線の画）として残し、--from で途中から始めるときに使う。

python3 catch.py floor --out floor.json [--sec 5]
  カメラの前に人や物を置かずに流す。背景（5 秒の中央値）に床の平面を当てはめ、カメラの高さと下向きを出す。カメラを置き直したら流し直す。

python3 catch.py calib --floor floor.json --out calib.json [--home r,f] [--heading 90] [--points 0,0:0,300:300,0:0,0]
  座標合わせ。機体の原点（オドメトリを 0 にした所）と向きを、床の座標で求める。点ごとに:
    「始める・次へ」→ 機体が次の点へゆっくり動いて止まる（始めたのを Pi が解く）→ 缶をゴミ箱の真上から真ん中へ落とす。
  落ちた缶が縁の高さを通った所（投げた缶と同じ追い方）を、その点のゴミ箱の中心とする。Depth でゴミ箱の壁を当てはめた中心も、比べるために残す。
  --home を与えなければ、初めの 1 回はどこに落ちても受け、2 回目からはそこから見込む。

python3 catch.py follow --floor floor.json --calib calib.json [--level 0] [--reach 0.4]
  座標合わせの確かめ。缶の上のほうを持ってゴミ箱の上で動かすと、機体が缶の真下へついてくる。缶と機体の中心のずれを 1 秒ごとに出す
  （縁より 5〜80cm 上で、背景より手前にある物のいちばん低い所を、缶の底とみる）。

python3 catch.py run --floor floor.json --calib calib.json [--level 1] [--reach 0.6] [--log-dir ~/trashbox/log] [--shutdown]
  投げた物を受ける。「始める・次へ」で機体が始め、家（オドメトリの原点）で待つ。缶を予測したら、縁の高さを通る所へ機体を向かわせ、
  通ったあと 1.5 秒待ってから、ゆっくり家へ戻る。機体が止まるたびに、赤外線の画で本当の位置を測って座標合わせを直す（spot.py。
  calib.json のそばに calib-ir.npz があるとき）。「この段を終える」で、機体を止めてから終わる（--shutdown なら Pi を切る）。

python catch.py replay <投げた記録 ...> --place -0.689,1.826,90 --port socket://localhost:5770 [--level 2]
  開発PC で、投げた記録（Depth）をカメラから届いたつもりで流し、sim.py の機体を動かして、縁を通る時刻に機体がどこにいたかを出す。
"""
import argparse
import gc
import json
import math
import os
import shlex
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

for _k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS'):  # numpy の行列の計算が、Pi の 4 つのコアを全部使って、ゴミを追う流れを遅らせないように
    os.environ.setdefault(_k, '1')

import numpy as np

import ctl
import free
import gesture
import proto
import rim
from proto import K_GOTO, S_CAN

HERE = Path(__file__).resolve().parent
RIM_H = 0.37  # 機体に載せたゴミ箱の縁の高さ（m）
HIT_M, MISS_M = 0.07, 0.11  # 縁を通る瞬間のゴミと機体の中心のずれ（m）が、これまでなら入る・これより大きければ外れる（2026-12-29 の床の 29 投に合わせた）
FLOOR_04 = [-0.015574, -0.983049, -0.182678, 1.108253]  # 投げた記録の床（記録を流すときだけ使う）
DEFAULT_BIN = (0.0, 2.0)  # 機体の位置の見込みが無いときに Tracker に渡す所（カメラの 2m 前）


import detect  # noqa: E402
import keep  # noqa: E402
import irpt  # noqa: E402
import place  # noqa: E402  detect.py を使う
import spot  # noqa: E402  irpt.py を使う

# ---------------- 画面と状態のページ ----------------

UI_ = None  # 状態のページ（ui.UI）。無ければ画面に出すだけ


OUT = None  # 画面への文（ファイルへ流していることもある）。書き込みを待たない（proto.Later）


def say(*a):
    global OUT
    s = ' '.join(str(x) for x in a)
    if OUT is None or OUT.f is not sys.stdout:
        OUT = proto.Later(sys.stdout, own=False)
    OUT.write(s + '\n')
    if UI_:
        UI_.log(s)


CTL = ctl.Ctl(say)  # 使う人の操作（ページのボタン・キーボード・BOOT）
PRESS, END = '「始める・次へ」を押す', '「この段を終える」を押す'  # どれで押しても同じなので、押し方はページのボタンの下に出す


class Quit(Exception):
    """段の途中で「この段を終える」が押され、残りの段をやめる。"""


class CamLost(Exception):
    """カメラの画が届かなくなった（USB が抜けた、など）。"""


class NoFloor(Exception):
    """床の平面が見えない。"""


LINK = None  # 機体への送り口（目で見る LED の色を頼む）
LED_OF = dict(press=proto.LED_WAIT, end=proto.LED_WAIT, done=proto.LED_WAIT, wait=proto.LED_PREP, act=proto.LED_WAIT, warn=proto.LED_FAULT)


def ui_do(kind, text, detail=''):
    """いますることを、画面と状態のページ、機体の LED に出す。kind は ui.py の do（press・end・act・wait・warn・done）。
    投げる段の LED は、do_run が機体の動きから決める（緑を出すのはそこだけ）。"""
    say(f'【{text}】{detail}')
    if LINK and not LINK.led_own:
        LINK.led = LED_OF[kind]
    if UI_:
        UI_.do(kind, text, detail)


def ui_detail(text):
    if UI_:
        UI_.detail(text)


def ui_result(text, warn=False):
    say(('⚠ ' if warn else '') + text)
    if UI_:
        UI_.result(text, warn)


def ui_step(i):
    if UI_:
        UI_.step(i)


def start_ui(a, steps):
    """状態のページとキーボードを始める（機体やカメラより先に。中継役が無くても、終える・切るができるように）。"""
    global UI_
    ctl.Keys(CTL.press, say, dev=getattr(a, 'key_dev', None)).start()
    port = getattr(a, 'ui_port', 0)
    if not port:
        return None
    import ui as uimod
    u = uimod.UI(port)
    u.set_steps(steps)
    u.ver = keep.version()
    say(f'版: {u.ver or "（名前なし。deploy.sh で入れていない）"}')
    u.press = CTL.press
    if u.start():
        UI_ = u
        say(f'状態のページ: http://<Pi>:{port}/ （Pi の上なら http://localhost:{port}/ ）')
    return UI_


def end_ui(text, detail='', sec=2.0):
    """終わりを出し、ページが読み取れるように少し待つ（プログラムが終わるとページは「つながっていない」に変わる）。"""
    ui_do('done', text, detail)
    if UI_:
        time.sleep(sec)
        UI_.stop()


# ---------------- 画の出どころ ----------------

def stop_pipe(pipe):
    try:
        pipe.stop()
    except RuntimeError as e:  # USB が抜けたあとなど
        say(f'カメラを閉じるときに: {e}')


class LiveCam:
    """D435 から FPS 枚/秒で受け取り、いちばん新しい 1 枚（番号, 時刻, Depth, 左右の赤外線）だけ取っておく（処理が遅れたら古い枚は捨てる。detect.play と同じ考え）。
    左右の赤外線は、飛ぶゴミを細かく測るのに使う（irpt.py。Depth と同じ瞬間の画）。
    request・take: 位置を測る（spot.py）ための、左の赤外線の画を 1 枚渡す。lit（座標合わせのときに、照射ありの明るさも撮れている）なら、届いている画をそのまま
    渡すので、見えない時間は無い。lit でなければ、照射を 0.28 秒消して撮る（そのあいだ Depth は届かず、投げられた缶を見逃した。2026-12-29）。"""

    FPS = fps = 90  # 60 から上げた（2026-12-29。Pi で抜け 0、ばらつきも同じだった）
    GAIN, BRIGHT = 96, 70  # 投げる段の感度と、画の明るさ（明るいほうから 10% の値）の上限
    IR_EXP, IR_SKIP, IR_N = 9000, 7, 6  # 赤外線の画を撮るときの露光（µs。1 枚の間隔 11ms より長いと、画が届かない）、切り替えたあとに捨てる枚数、平均する枚数

    def __init__(self, exposure=2000):
        import pyrealsense2 as rs
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, self.FPS)
        for i in (1, 2):
            cfg.enable_stream(rs.stream.infrared, i, 848, 480, rs.format.y8, self.FPS)
        prof = self.pipe.start(cfg)
        try:
            self._setup(prof, exposure)
        except Exception:
            self.pipe.stop()  # 開きかけで残すと、次に開けない
            raise

    def _setup(self, prof, exposure):
        rs = self.rs
        s = self.s = prof.get_device().first_depth_sensor()
        self.exposure, self.gain, self.ir_gain, self.ir_req, self.ir_im = float(exposure), 16.0, 16, False, None
        self.lit, self.want, self.blind_ms = False, 0, 0
        s.set_option(rs.option.enable_auto_exposure, 0)
        s.set_option(rs.option.exposure, float(exposure))
        s.set_option(rs.option.gain, self.gain)  # 座標合わせ（IrCam）が上げた感度を残さない
        s.set_option(rs.option.emitter_enabled, 1)
        s.set_option(rs.option.laser_power, float(s.get_option_range(rs.option.laser_power).max))
        i = prof.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
        self.intr = dict(width=i.width, height=i.height, fx=i.fx, fy=i.fy, ppx=i.ppx, ppy=i.ppy)
        self.scale = s.get_depth_scale()
        l, r = (prof.get_stream(rs.stream.infrared, k).as_video_stream_profile() for k in (1, 2))
        self.base = float(r.get_extrinsics_to(l).translation[0])  # 左右のカメラの間（m）
        for _ in range(15):
            self.pipe.wait_for_frames(5000)
        self.cond = threading.Condition()
        self.slot = None  # (番号, 時刻 s, Depth, 左右の赤外線か None)
        self.n = self.skipped = self.lost = self.same = 0
        self.last_fn = self.last_ts = None
        self.run_ev = threading.Event()
        self.run_ev.set()
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()
        self.got = -1

    def _loop(self):
        while self.run_ev.is_set():
            try:
                if self.ir_req:
                    self._shoot()
                    self.last_fn = None  # 撮っていたあいだの枚は、落とした枚に数えない
                fs = self.pipe.wait_for_frames(2000)
            except RuntimeError:
                continue
            d, l, r = fs.get_depth_frame(), fs.get_infrared_frame(1), fs.get_infrared_frame(2)
            fn = d.get_frame_number()
            if fn == self.last_fn or d.get_timestamp() == self.last_ts:  # 同じ画がもう一度来た（2026-12-29 の床で 1 回。検出が 0 で割って落ちた）
                self.same += 1
                continue
            if self.last_fn is not None and fn > self.last_fn + 1:
                self.lost += fn - self.last_fn - 1
            self.last_fn, self.last_ts = fn, d.get_timestamp()
            img, ir = np.array(d.get_data(), copy=True), None
            if l and r and l.get_timestamp() == r.get_timestamp() == d.get_timestamp():  # 同じ瞬間の 3 枚だけ
                ir = np.stack([l.get_data(), r.get_data()])
            with self.cond:
                if self.slot is not None and self.slot[0] != self.got:
                    self.skipped += 1
                self.n += 1
                self.slot = (self.n, d.get_timestamp() / 1000.0, img, ir)
                self.cond.notify_all()

    def _shoot(self):
        rs, s, self.ir_req, t0 = self.rs, self.s, False, time.monotonic()
        try:
            s.set_option(rs.option.emitter_enabled, 0)
            s.set_option(rs.option.gain, float(self.ir_gain))
            s.set_option(rs.option.exposure, float(self.IR_EXP))
            fs = []
            for i in range(self.IR_SKIP + self.IR_N):
                f = self.pipe.wait_for_frames(1000)
                if i >= self.IR_SKIP:
                    fs.append(np.array(f.get_infrared_frame(1).get_data(), copy=True))
            im = np.mean(np.array(fs), axis=0).round().astype(np.uint8)
        finally:
            s.set_option(rs.option.exposure, self.exposure)
            s.set_option(rs.option.gain, self.gain)
            s.set_option(rs.option.emitter_enabled, 1)
        for _ in range(self.IR_SKIP):
            self.pipe.wait_for_frames(1000)
        self.blind_ms = round(1000 * (time.monotonic() - t0))  # Depth が届かなかった時間
        self.ir_im = im

    def light(self):
        """飛ぶゴミを赤外線で測るため、感度を上げる（投げる段の初めに 1 回）。夜の部屋では 96 まで上げても Depth は変わらなかった（2026-12-29）。
        日が入って明るければ、白く飛ばないように、そのぶん下げる。"""
        for _ in range(2):
            self.gain = float(self.GAIN) if _ == 0 else self.dimmer(self.gain, x)
            self.s.set_option(self.rs.option.gain, self.gain)
            end, f = time.monotonic() + 0.3, None
            while time.monotonic() < end:
                f = self.get(1.0) or f
            if f is None or f[3] is None:
                return
            x = max(1.0, float(np.percentile(f[3][0][::4, ::4], 90)) - rim.IR_BLACK)
            if x <= self.BRIGHT:
                break
        say(f'赤外線の感度 {self.gain:.0f}（画の明るさ {x:.0f}）')

    @classmethod
    def dimmer(cls, gain, x):
        """画の明るさが x（BRIGHT より明るい）だったときに、下げた感度。"""
        return max(16.0, gain * cls.BRIGHT / x)

    def request(self):
        if self.lit:
            self.want = self.n
        else:
            self.ir_im, self.ir_req = None, True

    def take(self):
        if self.lit:
            s = self.slot
            return s[3][0] if s is not None and s[0] > self.want and s[3] is not None else None
        im, self.ir_im = self.ir_im, None
        return im

    def get(self, timeout=1.0):
        with self.cond:
            end = time.monotonic() + timeout
            while self.slot is None or self.slot[0] == self.got:
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(left)
            self.got = self.slot[0]
            return self.slot

    def now(self):
        return time.time()  # 時刻はカメラの global time（ホストの時計に合わせてある）

    def stop(self):
        self.run_ev.clear()
        self.th.join(3)
        stop_pipe(self.pipe)


class RecCam:
    """投げた記録を、カメラから届いたつもりで流す（写した時刻 + 受け取りの 6ms に渡す。処理が遅れたら古い枚は捨てる）。"""

    RECV = 0.006

    def __init__(self, rec):
        meta = json.loads((rec / 'meta.json').read_text(encoding='utf-8'))
        ts = np.array(meta['frames']['timestamp_ms'], float)
        self.t = (ts - ts[0]) / 1000
        self.fps = 90 if np.median(np.diff(self.t)) < 0.0135 else 60
        self.frames = np.array(np.load(rec / 'depth.npy', mmap_mode='r'))
        self.ir = np.array(np.load(rec / 'ir.npy', mmap_mode='r')) if (rec / 'ir.npy').exists() else None  # 左右の赤外線（2026-12-29 の記録から）
        self.base = meta.get('base', detect.BASE)
        self.intr, self.scale = meta['intrinsics'], meta['depth_scale']
        self.t0 = None
        self.i = -1
        self.skipped = self.lost = 0

    def start(self):
        self.t0 = time.perf_counter()

    def now(self):
        return time.perf_counter() - self.t0

    def get(self, timeout=1.0):
        if self.t0 is None:
            self.start()
        el = self.now()
        n = len(self.t)
        j = int(np.searchsorted(self.t + self.RECV, el, side='right')) - 1
        if j <= self.i:  # 次の枚が届くまで待つ
            if self.i + 1 >= n:
                return None
            time.sleep(max(0.0, self.t[self.i + 1] + self.RECV - el))
            j = self.i + 1
        self.skipped += max(0, j - self.i - 1)
        self.i = j
        return (j, float(self.t[j]), self.frames[j], None if self.ir is None else self.ir[j])

    def stop(self):
        pass


class LoopRec:
    """開発PC で calib・run・floor を試すための作り物のカメラ: 投げた記録を順に、時刻をつないで回し続ける。"""

    def __init__(self, recs):
        self.cams = [RecCam(Path(os.path.expanduser(r))) for r in recs]
        self.intr, self.scale, self.fps, self.base = self.cams[0].intr, self.cams[0].scale, self.cams[0].fps, self.cams[0].base
        self.k = 0
        self.t_off = 0.0
        self.n_off = 0
        self.t0 = time.perf_counter()
        self.cams[0].t0 = self.t0
        self.skipped = self.lost = 0

    def now(self):
        return time.perf_counter() - self.t0

    def get(self, timeout=1.0):
        while True:
            c = self.cams[self.k]
            f = c.get()
            if f is not None:
                return (self.n_off + f[0], self.t_off + f[1], *f[2:])
            self.t_off += float(c.t[-1]) + 1 / self.fps
            self.n_off += len(c.t)
            self.k = (self.k + 1) % len(self.cams)
            n = self.cams[self.k]
            n.i = -1
            n.t0 = self.t0 + self.t_off

    def stop(self):
        pass


def open_cam(a):
    if getattr(a, 'fake_seq', None):  # 開くたびに、次の作り物を使う（終わりの 1 つは使い続ける）
        k, _, v = a.fake_seq[0].partition(':')
        a.fake_seq = a.fake_seq[1:] or a.fake_seq
        a.fake_person, a.fake_cam = (v, None) if k == 'person' else (None, v.replace('+', ','))
    if getattr(a, 'fake_person', None):
        import gsim  # 開発PC だけ（人の形を描いた作り物のカメラ）
        say(f'作り物のカメラ（人の形を描く）: {a.fake_person}')
        return gsim.PersonCam(a.fake_person)
    if getattr(a, 'fake_cam', None):
        say(f'作り物のカメラ（記録を回す）: {a.fake_cam}')
        return LoopRec(a.fake_cam.split(','))
    return LiveCam(a.exposure)


def open_retry(fn):
    """カメラを開く。見つからなければ、挿し直してもらって開けるまで試す。"""
    while True:
        try:
            return fn()
        except RuntimeError as e:  # pyrealsense2 は、つながっていない・開けないをこれで知らせる
            say(f'カメラを開けない: {e}')
            ui_do('warn', 'カメラの USB を挿し直す', 'カメラが見つからない。Pi の青い口（USB3）に挿す。見つかるまで探し続ける')
            if CTL.end.wait(2.0):
                raise Quit('カメラが見つからない')


class IrCam:
    """D435 の左の赤外線の画（Depth と同じ座標）と Depth。座標合わせ（shot。機体が止まっているので長く露光する）と、置く段（peek。exposure=None で自動）で使う。"""

    EXP = 15000  # 座標合わせのときの露光（µs）

    def __init__(self, exposure=EXP):
        import pyrealsense2 as rs
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 60)
        cfg.enable_stream(rs.stream.infrared, 1, 848, 480, rs.format.y8, 60)
        prof = self.pipe.start(cfg)
        self.s = prof.get_device().first_depth_sensor()
        self.s.set_option(rs.option.enable_auto_exposure, 0 if exposure else 1)
        if exposure:
            self.s.set_option(rs.option.exposure, float(exposure))
        else:
            self.s.set_option(rs.option.emitter_enabled, 1)
        i = prof.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
        self.intr = dict(width=i.width, height=i.height, fx=i.fx, fy=i.fy, ppx=i.ppx, ppy=i.ppy)
        self.scale = self.s.get_depth_scale()
        self.gain = None  # 赤外線の画の感度。初めの shot で、部屋の明るさに合わせて決め、あとは変えない
        self.level = 0.0  # そのときの床の明るさ（真っ暗な所との差）
        self.lit_exp, self.lit_gain = 2000, None  # 投げる段と同じ撮り方の画（_lit）の、露光（µs。--exposure）と感度

    def _pick_gain(self):
        """画の下半分（床）の明るさが、真っ暗な所より 35 上になる感度にする（暗い部屋でも、床とゴミ箱を見分けられるように）。"""
        im = np.array(self.pipe.wait_for_frames(2000).get_infrared_frame(1).get_data(), copy=True)
        x = max(0.5, float(np.mean(im[im.shape[0] // 2:])) - rim.IR_BLACK)
        self.gain = int(min(128, max(16, round(16 * 35 / x))))
        self.level = x * self.gain / 16
        say(f'赤外線の画: 床の明るさ {x:.1f}、感度 {self.gain}')

    def shot(self, n=20):
        """戻り値: (赤外線の画の平均（点の照射なし）, Depth の中央値 m（照射あり）, 投げる段と同じ撮り方の赤外線の画の平均（照射あり。1 か所 0.4 秒増える）)。"""
        out = []
        for em in (0, 1):
            self.s.set_option(self.rs.option.emitter_enabled, em)
            self.s.set_option(self.rs.option.gain, 16 if em or not self.gain else self.gain)
            if not em and not self.gain:
                for _ in range(20):
                    self.pipe.wait_for_frames(2000)
                self._pick_gain()
                self.s.set_option(self.rs.option.gain, self.gain)
            for _ in range(20):  # 照射の切り替えが画に効くまで
                self.pipe.wait_for_frames(2000)
            fs = []
            for _ in range(n):
                f = self.pipe.wait_for_frames(2000)
                f = f.get_depth_frame() if em else f.get_infrared_frame(1)
                fs.append(np.array(f.get_data(), copy=True))
            out.append(np.median(np.array(fs), axis=0) * self.scale if em else np.mean(np.array(fs), axis=0))
        return out[0].astype(np.float32), out[1].astype(np.float32), self._lit()

    def _lit(self, n=8, skip=12):
        """投げる段（LiveCam）と同じ露光・感度・照射の強さで撮る。投げる段では、照射を消さずに、この明るさと比べて機体の位置を測る（spot.py）。"""
        rs, s = self.rs, self.s
        laser = s.get_option(rs.option.laser_power)

        def take(k):
            fs = [np.array(self.pipe.wait_for_frames(2000).get_infrared_frame(1).get_data(), copy=True) for _ in range(skip + k)]
            return np.mean(np.array(fs[skip:]), axis=0)
        try:
            s.set_option(rs.option.laser_power, float(s.get_option_range(rs.option.laser_power).max))
            s.set_option(rs.option.exposure, float(self.lit_exp))
            if self.lit_gain is None:  # 初めの所で決めて、あとは変えない
                self.lit_gain = float(LiveCam.GAIN)
                s.set_option(rs.option.gain, self.lit_gain)
                x = max(1.0, float(np.percentile(take(1)[::4, ::4], 90)) - rim.IR_BLACK)
                if x > LiveCam.BRIGHT:
                    self.lit_gain = LiveCam.dimmer(self.lit_gain, x)
            s.set_option(rs.option.gain, self.lit_gain)
            return take(n).astype(np.float32)
        finally:
            s.set_option(rs.option.exposure, float(self.EXP))
            s.set_option(rs.option.laser_power, laser)

    def peek(self):
        """いまの 1 枚: (赤外線の画 8bit, Depth の生の値)。"""
        try:
            fs = self.pipe.wait_for_frames(3000)
        except RuntimeError as e:
            raise CamLost(str(e))
        return np.array(fs.get_infrared_frame(1).get_data(), copy=True), np.array(fs.get_depth_frame().get_data(), copy=True)

    def stop(self):
        stop_pipe(self.pipe)


class FakePeek:
    """開発PC で置く段を試すとき: 作り物のカメラの Depth だけで peek をする。"""

    def __init__(self, cam):
        self.cam, self.intr, self.scale = cam, cam.intr, cam.scale

    def peek(self):
        d = self.cam.get(1.0)[2]
        return place.gray_of_depth(d * self.scale), d

    def stop(self):
        self.cam.stop()


class FakeIr:
    """開発PC で試すとき（--fake-ir 下向き°,傾き°,高さ m,原点 r,原点 f,前の向き°,Depth の倍率）: 機体の様子の位置にゴミ箱を描いた画。"""

    DQ = (0.0, 0.0, 0.0)  # 作り物の Depth に、距離のずれは無い

    def __init__(self, spec, link, room=None):
        """room: 'r0,r1,f0,f1'（床の m。四方の壁）と、';hide=1,2'（その回に撮る画では、ゴミ箱が人に隠れる）。"""
        room, _, hide = (room or '').partition(';hide=')
        self.room, self.hide, self.n_shot = [float(x) for x in room.split(',')] if room else None, {int(x) for x in hide.split(',') if x}, 0
        t, ro, self.h, r, f, hd, self.ratio = [float(x) for x in spec.split(',')]
        t, ro = math.radians(t), math.radians(ro)
        self.link, self.cal, self.scale = link, rim.Calib.from_place(r, f, hd), 0.001
        self.cal.scale = rim.SCALE  # 本物と同じく、オドメトリの長さは本当より短い
        self.intr = dict(width=848, height=480, fx=425.6, fy=425.6, ppx=423.0, ppy=240.6)
        self.geom = detect.Geom([math.sin(ro), -math.cos(t) * math.cos(ro), -math.sin(t) * math.cos(ro)], self.h, self.intr)
        self.rng = np.random.default_rng(1)
        self.truth = None  # spot.Slipper: オドメトリからずれていく本当の位置（--fake-slip）
        self.im = None
        self.job, self.snap = None, None
        v, u = np.mgrid[0:480, 0:848]
        self.ray = np.stack([(u.ravel() - 423.0) / 425.6, (v.ravel() - 240.6) / 425.6, np.ones(u.size)], -1) @ self.geom.R.T

    def request(self):
        """LiveCam と同じ受け口（spot.py）。"""
        self.im = None
        threading.Thread(target=lambda: setattr(self, 'im', self.shot()[0].clip(0, 255).round().astype(np.uint8)), daemon=True).start()

    def take(self):
        im, self.im = self.im, None
        return im

    def live(self, t):
        """走っているあいだの画（spot.Track）: 前に頼んだ画ができていれば (その時刻, 画)、まだなら (t, None)。できていれば、いま（t）の機体の画を次に頼む。"""
        if self.job is not None and self.job.is_alive():
            return t, None
        out, c = self.snap or (t, None), self._here()
        self.job = threading.Thread(target=lambda: setattr(self, 'snap', (t, self._draw(c).clip(0, 255).round().astype(np.uint8).reshape(480, 848))), daemon=True)
        self.job.start()
        return out

    def _here(self):
        return np.array(self.truth.q if self.truth else self.cal.to_floor((self.link.st.x, self.link.st.y)))

    def _draw(self, c):
        hit, base = rim._silhouette(self.ray, self.h, c, RIM_H)
        n = len(self.ray)
        im = np.where(hit, 16.0, np.where(base & (self.rng.random(n) < 0.4), 90.0, 37.0)) + self.rng.normal(0, 1, n)
        if self.link.led != proto.LED_DARK:  # 機体の LED の光（底の縁の、カメラから見て左。本物の画 2026-12-30 と同じ所）
            p = np.array([[c[0] + 0.095 * math.cos(t), c[1] + 0.095 * math.sin(t), RIM_H - rim.BIN_H + z] for t in np.arange(3.0, 4.55, 0.02) for z in np.arange(-0.02, 0.025, 0.004)])
            q = p @ self.geom.R + self.geom.foot
            u, v = (np.round(self.intr[f] * q[:, k] / q[:, 2] + self.intr[o]).astype(int) for f, k, o in (('fx', 0, 'ppx'), ('fy', 1, 'ppy')))
            ok = (u >= 0) & (u < 848) & (v >= 0) & (v < 480)
            im[v[ok] * 848 + u[ok]] = 250.0
        return im

    def shot(self, n=20):
        im, dz = self._draw(self._here()), self.ray[:, 2]
        z = np.where(dz < -1e-3, -self.h / np.minimum(dz, -1e-3), 0)
        if self.room:
            for k, (w0, w1) in enumerate((self.room[:2], self.room[2:])):
                t = np.where(self.ray[:, k] > 0, w1, w0) / np.where(np.abs(self.ray[:, k]) < 1e-6, 1e-6, self.ray[:, k])  # カメラは床の原点の真上
                z = np.where((t > 0.3) & (self.h + t * dz < 1.5) & ((z <= 0) | (t < z)), t, z)
        z = z * self.ratio * self.rng.normal(1, 0.01, dz.size)
        time.sleep(0.3)
        if self.n_shot in self.hide:  # ゴミ箱の前に、灰色の服の人が立ったふり
            c = self._here()
            p = np.array([[c[0] + x, c[1], h] for x in (-0.3, 0.3) for h in (0.0, 0.6)]) @ self.geom.R + self.geom.foot
            u, v = (np.round(self.intr[f] * p[:, k] / p[:, 2] + self.intr[o]).astype(int) for f, k, o in (('fx', 0, 'ppx'), ('fy', 1, 'ppy')))
            im.reshape(480, 848)[max(0, v.min()):max(0, v.max()), max(0, u.min()):max(0, u.max())] = 60.0
        self.n_shot += 1
        im = im.reshape(480, 848).astype(np.float32)
        return im, z.reshape(480, 848).astype(np.float32), im

    def stop(self):
        pass


# ---------------- 床と背景 ----------------

def per60(src, n):
    """60 枚/秒で n 枚おき（n 枚ぶん）のものを、いまのカメラの枚/秒に直す。"""
    return max(1, round(n * getattr(src, 'fps', 60) / 60))


def grab(src, sec, step=2):
    """sec 秒ぶんの画。step は 60 枚/秒のときの間引き（枚/秒が上がっても、枚数は同じ）。"""
    out, end, k, step = [], time.monotonic() + sec, 0, per60(src, step)
    while time.monotonic() < end:
        f = src.get(1.0)
        if f is None:
            break
        if k % step == 0:
            out.append(f[2])
        k += 1
    return np.array(out)


def background(stack, q=90):
    """背景: 画素ごとに奥のほうから 10%。"""
    return np.percentile(stack, q, axis=0).astype(np.int32)


BG_SIGMA = 4.0  # 背景より、背景のばらつき（1σ）のこの倍だけ手前なら「出た」とする（少なくとも detect.THR の 0.25m）


def noisy_background(p50, p84, scale):
    """detect.Detector に渡す背景。Detector は「背景 − 0.25m」より手前を出た物とみるので、ばらつきの大きい画素では、そのぶん手前へずらす。
    3m より先の壁やベッドは 1σ が 10〜20cm あり、奥のほうから 10% − 0.25m では、ちらつきが缶に見え、本物の缶も人の塊とつながった
    。ばらつきは 8×8 画素ごとの大きいほうから 25% で、ならして使う。"""
    b = 8
    H, W = p50.shape
    sd = (p84 - p50)[:H // b * b, :W // b * b].reshape(H // b, b, W // b, b).transpose(0, 2, 1, 3).reshape(H // b, W // b, -1)
    q = np.percentile(sd, 75, axis=-1)
    s = np.full((H, W), float(q.max()))
    s[:H // b * b, :W // b * b] = np.repeat(np.repeat(q, b, 0), b, 1)
    thr = detect.THR / scale
    out = p50 + thr - np.maximum(thr, BG_SIGMA * s)
    return np.where(p50 == 0, 0, np.maximum(out, 1)).astype(np.int32)


def fit_floor(z, intr, rng, iters=1500):
    """床の平面。z は m の画。戻り値: 法線 n、距離 d、床に乗った点の割合。"""
    h, w = z.shape
    vs, us = np.mgrid[h // 3:h:4, 0:w:4]
    zz = z[vs, us]
    m = (zz > 0.3) & (zz < 6.0)
    zz, u, v = zz[m], us[m], vs[m]
    P = np.stack([(u - intr['ppx']) / intr['fx'] * zz, (v - intr['ppy']) / intr['fy'] * zz, zz], 1)
    if len(P) < 500:
        raise NoFloor('床が見えない')
    tol = 0.01 + 0.004 * zz * zz
    best = None
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n = n / nn
        d = -n @ a
        if d < 0:
            n, d = -n, -d
        if n[1] > -0.80:  # カメラの下向きと傾きを合わせて 37° まで。0.87（29°）までだったので、30° ほど下を向くと床を見失った（2026-12-30 夜）
            continue
        cnt = int((np.abs(P @ n + d) < tol).sum())
        if best is None or cnt > best[0]:
            best = (cnt, n, d)
    if best is None or best[0] < 0.1 * len(P):
        raise NoFloor('床が見えない')
    _, n, d = best
    for k in (1.0, 0.5, 0.5):
        inl = P[np.abs(P @ n + d) < tol * k]
        c0 = inl.mean(0)
        n = np.linalg.svd(inl - c0, full_matrices=False)[2][2]
        d = -n @ c0
        if d < 0:
            n, d = -n, -d
    return n, float(d), best[0] / len(P)


def floor_desc(n, d):
    tilt = math.degrees(math.asin(-n[2]))  # カメラの向き（z）が床から下がっている角度
    roll = math.degrees(math.asin(n[0]))
    return f'カメラの高さ {d:.3f}m、下向き {tilt:.2f}°、傾き {roll:.2f}°'


def measure_floor(cam, sec):
    """sec 秒の背景（中央値）に床の平面を当てはめる。種を変えて 7 回当てはめ、中央値を取る。"""
    st = grab(cam, sec, step=3)
    if len(st) < 5:
        raise CamLost('床を測るあいだに、画が届かなかった')
    med = np.median(st, axis=0)
    z = med * cam.scale
    res = []
    for seed in range(7):
        n, d, frac = fit_floor(z, cam.intr, np.random.default_rng(seed))
        res.append((n, d, frac))
        say(f'  {seed}: {floor_desc(n, d)}、床に乗った点 {100 * frac:.0f}%')
    n = np.median(np.array([r[0] for r in res]), 0)
    n = n / np.linalg.norm(n)
    return n, float(np.median([r[1] for r in res])), med.astype(np.uint16)  # 背景はジェスチャーが人を取り出すのに使う


def last_dq(path):
    """floor.json にある、いちばん新しい「Depth の距離のずれ」（座標合わせで求めた dq、床を測り直しただけなら前の dq_last）。無ければ 0。"""
    try:
        d = json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        d = {}
    return tuple(d.get('dq') or d.get('dq_last') or (0.0, 0.0, 0.0))


def save_floor(path, n, d, cam):
    dq = last_dq(path)  # 座標合わせの前に止まっても、次の「置く」で使えるように残す
    Path(path).write_text(json.dumps(dict(n=n.tolist(), d=d, intr=cam.intr, scale=cam.scale, **(dict(dq_last=dq) if any(dq) else {}),
                                          created=time.strftime('%Y-%m-%dT%H:%M:%S')), indent=1), encoding='utf-8')


def floor_check(n, d, intr):
    """置き方で直したほうがよい所（目安。止めはしない）。ゴミ箱を置ける所（place.zone）が画に十分あるかで見る。"""
    tilt, roll = place.tilt_roll(n)
    return place.advice(tilt, roll, d, place.zone(detect.Geom(n, d, intr), intr))


def cmd_floor(a):
    cam = open_cam(a)
    try:
        say(f'{a.sec:.0f} 秒、背景を取る（カメラの前に人や物を置かない）')
        n, d, bg = measure_floor(cam, a.sec)
    finally:
        cam.stop()
    save_floor(a.out, n, d, cam)
    np.save(gesture.bg_path(a.out), bg)
    say(f'書いた: {a.out}（{floor_desc(n, d)}。7 回の中央値）')
    for b in floor_check(n, d, cam.intr):
        say('⚠ ' + b)
    return 0


def load_floor(path):
    if path is None:
        return FLOOR_04
    d = json.loads(Path(path).read_text(encoding='utf-8'))
    return list(d['n']) + [d['d']] + list(d.get('dq', [0.0, 0.0, 0.0]))  # n（3 つ）・d・Depth の直し方 dq（3 つ）


class FixGeom(detect.Geom):
    """Depth の距離のずれ（floor.json の dq、rim.depth_fix）を直してから床の座標にする detect.Geom。外とやり取りする z は、直す前の Depth のまま。"""

    def __init__(self, n, d, intr, dq=(0.0, 0.0, 0.0)):
        super().__init__(n, d, intr)
        self.dq = tuple(dq)

    def fix(self, u, v, z):
        return 1.0 / np.maximum(1.0 / np.asarray(z, float) - rim.inv_shift(self.dq, u, v), 0.05)

    def to_floor(self, u, v, z):
        return super().to_floor(u, v, float(self.fix(u, v, z)))

    def to_floor_many(self, u, v, z):
        return super().to_floor_many(u, v, self.fix(u, v, z))

    def project(self, X):
        u, v, z = super().project(X)
        return u, v, float(1.0 / (1.0 / z + rim.inv_shift(self.dq, u, v)))

    def white(self, u, v, z):
        return super().white(u, v, self.fix(u, v, z))

    def white1(self, u, v, z):
        return super().white1(u, v, float(self.fix(u, v, z)))


def in_view(geom, x, rim_h, edge=12):
    """軌跡の上の点 x（位置と速さ）が、画の中（端から edge 画素より内）で、縁より上にあるか。点が無いのが、画の外へ出たからではないことを見る。"""
    if x[2] < rim_h + 0.05:
        return False
    u, v, z = geom.project(x[:3])
    return z > 0.3 and edge <= u < 848 - edge and edge <= v < 480 - edge


# ---------------- 送るのと、機体の見張り ----------------

class Robot:
    """Link を開き、機体の様子を見張る（起動し直した・止めた理由が変わったを記録に残す）。

    「始める・次へ」で機体へ「始める」を送るのは、start_robot で待っているあいだと、follow・run の最中（止まったあと始め直す）だけ（want_arm）。
    ほかのとき（缶を落とすのを待つあいだなど）に押しても、機体は始めない。
    BOOT は 1 つで、動いているときに短く押すと「止める」、止まっているときに短く押すと「始める・次へ」、3 秒長押しで「この段を終える」。"""

    BOOT_GUARD = 1.5  # 機体が自分で止まった直後のこの秒数は、BOOT の短押しを受けない（止めようとして押したのに、始め直さないように）

    def __init__(self, a, log_path, ev, retry=False):
        global LINK
        self.ev = ev
        while True:
            self.ser, rs = proto.open_relay(a.port, say, wait=getattr(a, 'find_wait', 0.0))
            if self.ser or not retry:
                break
            ui_do('warn', '中継役が見つからない', 'relay を書いた ESP32 を Pi の USB に挿す（探し続けている）')
            if CTL.end.wait(2.0):
                raise Quit('中継役が見つからない')
        if not self.ser:
            raise SystemExit('relay が見つからない')
        self.sim = a.port.startswith('socket://') and not getattr(a, 'manual', False)  # sim では、ボタンの代わりに Pi から始める
        self.keep_calib = bool(getattr(a, 'keep_calib', False))
        self.long_pressed, self.short_pressed = CTL.end, CTL.next
        self.want_arm = False  # 「始める・次へ」で、機体へ「始める」を送るか
        self.t_stopped = -9.0  # 機体が（Pi から頼んでいないのに）止まった時刻
        self.was_armed = self.quiet = False
        port = a.port

        def reopen():  # 中継役が切れたとき（抜き挿しで名前が変わることがあるので、auto なら探し直す）
            return proto.open_relay(port, lambda m: None)[0]

        self.link = proto.Link(self.ser, hz=60, log_path=log_path, on_long=lambda: CTL.press('end', 'BOOT'), on_short=self._boot_short,
                               on_status=self._st, arm_by_button=False, log=say, reopen=reopen,
                               on_broken=self._broken, on_fixed=self._fixed)
        self.boot = None
        self.stop_seen = 0
        self.cal = None  # 使っている座標合わせ（起動し直したら知らせる）
        self.split_sec, self.split_t, self.split_said = 0.0, None, 0  # 座標合わせのあと、動いているあいだにエンコーダの信号が途切れた時間の合計
        self.one_seen, self.one_t = 0, {}  # 残りの 1 本で数えている輪（様子の bit3〜5）と、始まった時刻
        self.split_hit = ''  # 座標合わせで動いているあいだに、信号が途切れた輪
        self.lost = None  # 途切れて、位置が分からなくなった理由（座標合わせからやり直す）
        self.statuses = deque(maxlen=60 * 20)  # (Link の時刻 µs, x, y): 縁を通る時刻の機体の位置を出すため（20 秒ぶん）
        self.rezero = False  # 原点を取り直しているところ（Rezero。0.1 秒ほど、始めたのを解いている）
        self.t_stop = -9.0  # 「止める」が押された時刻
        CTL.on_next, CTL.on_stop = self._next, self._stop
        LINK = self.link
        LINK.led = proto.LED_PREP
        self.link.start()
        if UI_:
            UI_.robot_fn, UI_.armed_fn = self.ui_text, self.armed

    def _next(self):
        if self.want_arm:
            self.link.press_arm()

    def _stop(self):
        self.t_stop = time.monotonic()
        self.link.stop()

    def armed(self):
        """始めているか。原点を取り直すあいだも、始めているとみる（そのあいだに押されたら「止める」）。"""
        return self.rezero or self.link.armed()

    def _boot_short(self):
        if self.armed():
            CTL.press('stop', 'BOOT')
        elif time.monotonic() - self.t_stopped < self.BOOT_GUARD:
            say('BOOT: 機体が止まったところだったので、受け付けなかった。もう一度押すと始める')
        else:
            CTL.press('next', 'BOOT')

    def _st(self, st, t):
        armed = bool(st.flags & proto.S_ARMED)
        if self.was_armed and not armed and not self.quiet:
            self.t_stopped = time.monotonic()
        self.was_armed = armed
        if self.boot is None:
            self.boot = st.boot
        elif st.boot != self.boot:
            self.ev('boot_change', old=self.boot, new=st.boot)
            self.boot = st.boot
            if self.cal is not None and not self.calib_ok(self.cal):
                self.lost = '機体が起動し直した'  # 今の段を抜けて、座標合わせからやり直す
            else:
                say('機体が起動し直した（起動 ID が変わった）')
        self._watch_split(st, t)
        if st.stop != self.stop_seen:
            self.stop_seen = st.stop
            if st.stop and st.flags & proto.S_ARMED:  # ロック保護: 機体は始めたまま 1 秒休んで、自分で再開する（続けて 3 回まで）
                self.ev('robot_rest', why=proto.STOP_NAME.get(st.stop, st.stop))
                say(f'機体が休んでいる: {proto.STOP_JA.get(st.stop, st.stop)}。1 秒後に自分で再開する')
            elif st.stop and not self.rezero:
                self.ev('robot_stop', why=proto.STOP_NAME.get(st.stop, st.stop))
                say(f'機体が止めた: {proto.STOP_JA.get(st.stop, st.stop)}')
        self.statuses.append((t, st.x, st.y))

    SPLIT_LOST = 0.25  # 途切れの合計がこれを超えたら、座標合わせからやり直す（s）

    def _watch_split(self, st, t):
        """エンコーダの信号が途切れた輪（様子の split の bit0〜2）を見張る。途切れたあいだは、輪が回っても位置に入らない。
        2026-12-28 は 0.28 秒の途切れで向きが 20° ずれた。長く途切れると、機体は 0.6 秒で休む（止めた理由 11）。
        bit3〜5 は、信号が 1 本変わらなくても残りの 1 本で数えている輪。位置は続いているので、残すだけで止めない。"""
        dt, self.split_t = (t - self.split_t) / 1e6 if self.split_t else 0.0, t
        one = st.split >> 3 & 7
        for k in range(3):
            if (one ^ self.one_seen) >> k & 1:
                if one >> k & 1:
                    self.one_t[k] = t
                else:  # 終わり。機体は、終わりの印を 0.1 秒長く残す
                    ms, line = max(0, (t - self.one_t.pop(k, t)) // 1000 - 100), ('不明', '黄', '緑', '両方')[st.split >> 6]
                    self.ev('one_line', wheel=k, ms=ms, line=line)
                    say(f'輪{k}のエンコーダの信号が 1 本（{line}）、{ms} ms 変わらなかった。残りの 1 本で数えたので、位置は続いている')
        self.one_seen = one
        split = st.split & 7
        if split and st.flags & proto.S_ARMED and not self.split_hit:
            self.split_hit = '・'.join(f'輪{k}' for k in range(3) if split >> k & 1)
        if self.cal is None or self.lost or not (st.flags & proto.S_ARMED):
            return
        if split and 0 < dt < 0.5:
            self.split_sec += dt
        wh = '・'.join(f'輪{k}' for k in range(3) if split >> k & 1)
        if st.stop == 11 or self.split_sec > self.SPLIT_LOST:
            self.lost = f'{wh or "車輪"}のエンコーダの信号が途切れて、機体の位置が分からなくなった'
            self.ev('odo_lost', split=split, sec=self.split_sec, stop=st.stop)
        elif split and time.monotonic() - self.split_said > 5:
            self.split_said = time.monotonic()
            self.ev('split', split=split)
            ui_result(f'{wh}のエンコーダの信号が一瞬途切れた。機体の位置が少しずれたかもしれない', warn=True)

    def use_calib(self, cal):
        """この座標合わせを使い始める（途切れの数え直しもする）。"""
        self.cal, self.lost, self.split_sec = cal, None, 0.0

    def _broken(self, why):
        self.ev('relay_broken', why=why)
        if UI_:
            UI_.interrupt('warn', '中継役の USB を抜いて、挿し直す',
                          f'中継役と切れた（{why}）。Pi に挿した中継役の USB を抜き、2 秒おいて挿し直す。'
                          'つながると、前の指示に戻る（機体は見張りで止まっている。走っていたら始め直しを頼む）')

    def _fixed(self):
        self.ev('relay_fixed', n=self.link.n_reopen)
        if UI_:
            UI_.release()

    def ui_text(self):
        L = self.link
        if L.broken:
            return f'中継役と切れている（{L.broken}）。中継役の USB を抜いて挿し直す'
        if L.st is None:
            return '機体の様子はまだ届いていない（機体の電源と、中継役が Pi に挿さっているか）'
        s = L.describe()
        if not L.fresh(0.5):
            s = f'返りが途切れている（{(proto.now_us() - L.st_t) / 1e6:.0f} 秒前の様子）: ' + s
        return s

    def calib_ok(self, cal):
        return cal.boot is None or cal.boot == self.boot or self.keep_calib

    def ask_press(self, detail):
        """「始める・次へ」で機体が始める（「始める」を送る）ように頼む。"""
        self.want_arm = True
        ui_do('press', PRESS, detail)
        if self.sim:  # sim のときだけ、ボタンの代わりに Pi から始める
            time.sleep(0.5)
            self.link.press_arm()

    def start_robot(self, detail, sec=None):
        """「始める・次へ」を押してもらい、機体が始めるのを待つ。「この段を終える」・時間切れなら False。押す前に目標を決めておく（始めるとすぐ向かう）。"""
        self.ask_press(detail)
        end = None if sec is None else time.monotonic() + sec
        said = False
        try:
            while not self.long_pressed.is_set() and (end is None or time.monotonic() < end):
                if self.link.armed():
                    return True
                st = self.link.st
                if st and not st.flags & S_CAN and not said:
                    ui_detail(detail + '（いまは機体が出せない状態: 12V が来ていない、または電池が少ない。SW1 を見る）')
                    said = True
                time.sleep(0.05)
            return False
        finally:
            self.want_arm = False

    def wait_short(self, detail, title=PRESS):
        """「始める・次へ」を待つ（機体は始めない）。「この段を終える」なら False。"""
        self.want_arm = False
        self.short_pressed.clear()
        ui_do('press', title, detail)
        t0 = time.monotonic()
        while not self.short_pressed.is_set():
            if self.long_pressed.is_set():
                return False
            if self.sim and time.monotonic() - t0 > 0.5:
                break
            time.sleep(0.05)
        return True

    def disarm(self):
        """始めたのを解く（「止める」を送り、解けたのを見る）。"""
        if self.link.armed():
            self.quiet = True
            self.link.stop()
            end = time.monotonic() + 1.0
            while self.link.armed() and time.monotonic() < end:
                time.sleep(0.02)
            self.quiet = False

    def wait_auto(self, sec=40):
        st = proto.wait_auto(self.link, sec, say)
        if st is None:
            raise SystemExit('機体が返さない（robot を書き込んだか、電源が入っているか）')
        if st.mode != 2:
            raise SystemExit('機体はデバッグになっている（DualSense がつながった）。DualSense を切って機体の電源を入れ直す')
        say('機体: ' + self.link.describe())
        return st

    def close(self):
        self.link.hold()
        time.sleep(0.2)
        self.link.close()
        try:
            self.link.ser.close()
        except Exception:
            pass
        L = self.link
        say(f'送った {L.n_sent}、返り {L.n_back}。送る間隔の最長 {L.gap_max * 1000:.0f}ms、0.1 秒より長くあいた {L.n_gap} 回'
            f'（250ms を超えると機体の見張りが止める）' + (f'。中継役につなぎ直した {L.n_reopen} 回' if L.n_reopen else ''))


def wait_robot(robot):
    """機体が自動になって返すまで待つ（session。ページに案内を出す）。「この段を終える」なら False。"""
    ui_do('act', '機体の電源を入れる', 'DualSense は切っておく。SW1 を切る → XT60 を挿す → SW1 を入れる。'
                                     '青い LED が 15 秒ゆっくり点滅してから、2 秒に 1 回になる')
    said = None
    while not robot.long_pressed.is_set():
        st = robot.link.st
        if st is not None and robot.link.fresh(0.5):
            if st.mode == 2 and st.flags & S_CAN:
                say('機体: ' + robot.link.describe())
                return True
            now = 'can' if st.mode == 2 else ('debug' if st.mode == 1 else 'boot')
            if now != said:
                said = now
                if now == 'can':
                    ui_do('warn', '機体が出せない', '自動になったが、12V が来ていない、または電池が少ない。SW1 と電池を見る')
                elif now == 'debug':
                    ui_do('warn', 'DualSense がつながった', '機体がデバッグ（手で走らせる）になった。DualSense を切って、機体の電源を入れ直す')
                else:
                    ui_do('wait', '15 秒待つ', '機体は起動の 15 秒（DualSense を待っている）。そのあと自動になる')
        time.sleep(0.1)
    return False


def _jsonable(o):
    """出来事の記録に numpy の値（入れ子の配列・数）が入っても書けるように。"""
    if isinstance(o, (np.ndarray, np.generic)):
        return o.tolist()
    raise TypeError(type(o).__name__)


class Events:
    def __init__(self, path):
        self.f = proto.Later(open(str(path), 'w', encoding='utf-8')) if path else None
        self.lock = threading.Lock()

    def __call__(self, ev, **kw):
        if not self.f:
            return
        with self.lock:
            self.f.write(json.dumps(dict(ev=ev, t_wall=time.time(), perf_us=proto.now_us(), **kw), ensure_ascii=False,
                                    default=_jsonable) + '\n')
            self.f.flush()

    def close(self):
        if self.f:
            self.f.close()


def open_log(a, kind):
    log_dir = Path(os.path.expanduser(a.log_dir))
    log_dir.mkdir(parents=True, exist_ok=True)
    name = time.strftime('%Y%m%d-%H%M%S')
    while list(log_dir.glob(f'{name}-*')):  # Wi-Fi が無いと Pi の時計は止まっていた分だけ遅れ、同じ時刻がもう一度来ることがある。前の記録を消さない
        name += 'b'
    return log_dir, name, Events(log_dir / f'{name}-{kind}-events.jsonl'), log_dir / f'{name}-{kind}-link.csv'


# ---------------- 受けに行く（run）と記録を流す（replay） ----------------

class Catcher:
    """缶の予測から機体の目標を出す。状態: idle（家で待つ）→ track（缶を追って目標を出す）→ after（通ったあと止まって待つ）→ home（家へ戻る）。"""

    AFTER_SEC = 2.0  # 通ったあと待つ時間。速く通り抜けると、落ちた所へ戻って止まるまで 1 秒ほどかかり、そのあと位置を測る（0.6 秒）
    HOME_LEVEL = 0
    REST_SEC, REST_MM = 0.4, 5.0  # 家で REST_SEC 動かず、目標まで REST_MM より残っていたら、目標をいまいる所に置き直す
    # 飛んでいる途中の予測の扱い（2026-12-28 の投げ 12 本を robot の走りのモデルに流して決めた）
    AIM = 0.0  # 縁を通るまでの残り 1 秒あたり、これだけ奥を狙う（m）。0.15 にしていたのは、落ちる所の計算が 10cm 奥へずれていたせいの間違い（2026-12-29）
    # 通り抜ける走り（2026-12-28）: 落ちる所で止まろうとすると、手前から遅くなって間に合わない。縁を通る時刻にちょうどそこを通る速さで走り、
    # 通ったあとで止まる。走りのモデルで比べて決めた
    GUIDE = 0.2  # 足りない速さを、これだけの秒数で足せる分ずつ足す（s）
    PASS_ACC, PASS_DEC = tuple(float(v[1]) for v in proto.LEVELS), tuple(float(v[2]) for v in proto.LEVELS)  # ファームの、段ごとの加速と減速（mm/s²）
    PASS_KPOS = 6.0  # 同じく KPOS（1/s）。望む速さになる目標の置き場所を、ファームの速さの決め方から逆算する
    PASS_END = 0.06  # 縁を通るまでの残りがこれより短ければ、落ちる所そのものを目標にする（s。もう速さは変わらない）
    PASS_BOX = 950.0  # 止まる所は、家からこれ以内（mm）。壁や物があれば、その手前まで（free.Free）。800 から広げた（2026-12-29。--reach も 0.95 に）
    WALL_LATE = 0.06  # 壁や物の手前で止まるとき、いまの速さ × これ（s）だけ手前を目標にする（モデルの行き過ぎの最大: 無いと 7cm・滑る床で 13cm、有れば 0cm・5cm。余裕は 8cm）
    EARLY = 0.95  # 縁を通るまでの残りを、これだけ短くみて走る（少し早く着く。モデルでは 0.85〜1 で入る割合は変わらない）
    EARLY_END = 0.25  # 残りがこれ（s）より短くなったら、早めた分を少しずつ戻し、落ちる時刻に合わせる
    # 床の滑りやすさに合わせる: 受けたあとに測った「車輪の回りからの見込みと、本当の位置のずれ」の、続く SLIP_N 回の平均が SLIP_MAX（m）を超えたら、
    # 受けに行く段を SAFE_LEVEL に下げる。走りながら画で位置を直せる（spot.Track）ときは、下げない（モデルでは、滑る床でも段 3 のままのほうがよく入る。
    # 直せないときは、下げたほうがよい）
    SLIP_N, SLIP_MAX, SAFE_LEVEL = 3, 0.04, 2
    # 手前へ急に走り出すと輪2 が空回りして回る（2026-12-29 の床の 3 回目）ので、そのときは段 2 に下げていた。やり直しでは、下げても 3 投が空回りした。
    # 機体（robot の accFor）が、向きごとに輪の空回りしない加速で走るようにして、ここで段を下げるのはやめた
    # 投げた物だと思ったのに、画に写っているはずの所に UNSEEN（s）続けて点が無ければ、間違いとみて止まる（また見つかれば走る）。
    # 人を投げた物と間違えて、点が途切れたあとも 43cm 走った（2026-12-30）。高く投げて画の外へ出ているあいだは数えない
    UNSEEN = 0.10
    HOME_SD, SPREAD_K = 0.35, 1.0  # 落ちる所は家から 35cm（1σ）ほどに散るとみて、予測が不確かなうちは家寄りに置く。予測の不確かさは計算の何倍（分散）とみるか

    def __init__(self, robot, calib, geom, det, level, reach, ev, kpos=0, fps=60, ir=None):
        """ir: 飛ぶゴミを赤外線で測るとき、IrTracker に渡す物（geom_ir・vc・base）。None なら Depth だけ。"""
        self.rb, self.cal, self.ev = robot, calib, ev
        self.slips = []
        self.kpos = kpos  # 缶を受けに行くときだけ使う（0 ならファームの値）
        self.level, self.reach = level, reach
        self.free = None  # 家からの向きごとの、進んでよい距離（free.Free。無ければ、どの向きも reach と PASS_BOX まで）
        self.home_floor = calib.home
        self.aim = self.AIM if any(getattr(geom, 'dq', (0.0,))) else 0.0  # 癖は、Depth のずれを直したときの値
        self.tk = irpt.IrTracker(geom, det, RIM_H, self.home_floor, fps, **ir) if ir else detect.Tracker(geom, det, RIM_H, self.home_floor, fps)
        self.state = 'idle'
        self.until = 0.0
        self.last = None  # 最後の予測 (t_cross, L, 目標 odo)
        self.n_done = 0
        self.still = None  # 家で止まってからの (x, y, 時刻)
        self.n_fix = 0  # 家で位置を測り直して、続けて戻り直した回数（缶を追ったら 0 に戻す）
        self.blank, self.seen_at = 0.0, None  # 写っているはずなのに点が無い時間、それを数えた所（最後の点の枚、時刻）
        self.halted = False  # そのために止めたか
        self.clock = time.perf_counter
        self.paused = False  # 07: ジェスチャーで人の前にいるあいだと、よけている途中は、缶を受けに行かない
        self.way = None  # 家の外（よけた所など）から受けに行くとき: 行ってよい所を返す関数（gesture.Drive.way）。家にいるときは None で、何も計算しない
        self.results = []
        self.go_home()

    @property
    def home_odo(self):
        """家の、オドメトリでの位置（座標合わせを直すと変わる）。"""
        return self.cal.to_odo(self.home_floor)

    def goal(self, L, left):
        """予測 L（床の xy）と縁を通るまでの残り left（s）から、機体を置く所を決める。"""
        d = np.asarray(L, float) + (0.0, self.aim * max(0.0, left)) - self.home_floor
        S = self._spread()
        if S is not None and np.isfinite(S).all():
            d = self.HOME_SD ** 2 * np.linalg.solve(np.eye(2) * self.HOME_SD ** 2 + self.SPREAD_K * S, d)
        return self.home_floor + d

    def unseen(self, t):
        """いま追っている物が、画に写っているはずなのに、続けて点が無かった時間（s）。"""
        c = self.tk.can
        if c is None or not c['p']:
            self.blank, self.seen_at = 0.0, None
            return 0.0
        last = c['p'][-1][0]
        if self.seen_at is None or self.seen_at[0] != last:
            self.blank = 0.0
        elif in_view(getattr(self.tk, 'g2', self.tk.g), irpt.state_at(c['s'], c['t_s'], t, c['k'], c.get('b')), RIM_H):
            self.blank += t - self.seen_at[1]
        self.seen_at = (last, t)
        return self.blank

    def brake(self):
        """いまの速さから、なめらかに止まる目標（mm）。"""
        m = self.rb.link.motion()
        if m is None:
            st = self.rb.link.st
            return np.array([st.x, st.y]) if st is not None else self.home_odo
        p, v = np.array(m[:2]), np.array(m[2:])
        return self._short(p + v * float(np.hypot(*v)) / (2 * self.PASS_DEC[self.level]), v)

    def slipped(self, m):
        """受けたあとに測ったずれ m（m）を覚え、滑りやすい床なら加速の小さい段にする。戻り値: いま下げたか。"""
        if self.level <= self.SAFE_LEVEL:
            return False
        self.slips.append(m)
        if len(self.slips) < self.SLIP_N or np.mean(self.slips[-self.SLIP_N:]) <= self.SLIP_MAX:
            return False
        self.level = self.SAFE_LEVEL
        self.ev('level_down', slips=self.slips[-self.SLIP_N:], level=self.level)
        return True

    def _spread(self):
        """落ちる所の予測の不確かさ（計算の値、m²）。"""
        can = self.tk.can
        if can is None:
            return None
        return irpt.spread(can, RIM_H)

    def drive(self, odo, left):
        """縁を通るまでの残り left（s）で、odo（mm）をちょうど通り抜けるための目標（mm）。ファームは目標で止まるように速さを落とすので、
        望む速さから止まりきる所を目標にする。"""
        m = self.rb.link.motion() if self.GUIDE else None
        if m is None:
            return self._short(np.asarray(odo, float), np.zeros(2))
        if left <= self.PASS_END:
            return self._short(np.asarray(odo, float), np.array(m[2:]))
        left = left * self.EARLY if left > self.EARLY_END else max(left - self.EARLY_END * (1 - self.EARLY), left * self.EARLY)
        p, v, acc = np.array(m[:2]), np.array(m[2:]), self.PASS_ACC[self.level]
        e = np.asarray(odo, float) - (p + v * left)  # このままの速さだと外れる分
        n = float(np.hypot(*e))
        u = v + (min(2 * n / left, self.GUIDE * acc) * e / n if n > 0.1 else 0.0)
        s = float(np.hypot(*u))
        if s < 1.0:
            return self._short(np.asarray(odo, float), v)
        dec = min(self.PASS_DEC[self.level], proto.DEC_SAFE * proto.acc_for(-u[0], -u[1]))  # ファームが、この向きで止まれるとみる減速
        g = p + u / s * (max(s / (self.kpos or self.PASS_KPOS), s * s / (2 * dec)) + 4.0)
        return self._short(g, v)

    def _short(self, g, v):
        """目標 g（mm）を、家から PASS_BOX までと、壁や物の手前までに縮める。v: いまの速さ（mm/s）。"""
        d = g - self.home_odo
        r = float(np.hypot(*d))
        box = min(self.PASS_BOX, proto.AREA_MM_L[self.level])
        if self.free is not None and r >= 1.0:  # 壁や物の手前: 速いほど、止まるのが遅れる分だけ手前に
            box = min(box, max(0.0, 1000.0 * self.free.dist(*self.cal.vec(d)) - self.WALL_LATE * float(np.hypot(*v))))
        return self.home_odo + d * box / r if r > box else g

    def _send(self, want, left):
        """縁を通るまでの残り left（s）で、床の want（m）を通り抜けるように、目標を送る。戻り値: (want のオドメトリでの位置, 送った目標, 送ったか)。"""
        odo = self.cal.to_odo(want)
        tgt, ok = self.brake() if self.halted else self.drive(odo, left), self.rb.boot is not None and self.rb.calib_ok(self.cal)
        if ok:
            self.rb.link.set_kpos(self.kpos)
            self.rb.link.set_target(K_GOTO, tgt[0], tgt[1], self.level, left * 1000)
        return odo, tgt, ok

    def go_home(self):
        st = self.rb.link.st
        lv = self.HOME_LEVEL
        if st is not None and max(abs(st.x), abs(st.y), abs(st.x - self.home_odo[0]), abs(st.y - self.home_odo[1])) > proto.AREA_MM_L[lv] - 50:
            lv = proto.GESTURE_LEVEL  # 07: ジェスチャーで遠くへ出て止まったあと。段 0 の範囲の外なので、範囲の広い段（速さは同じ）で戻る
        self.rb.link.set_kpos(0)
        self.rb.link.set_target(K_GOTO, self.home_odo[0], self.home_odo[1], lv)

    def step(self, fi, t, frame, now, ir=None):
        """1 枚ぶん。now は画の出どころの今の時刻（t と同じ時計）。ir は同じ瞬間の左右の赤外線の画（無ければ Depth だけで追う）。"""
        x = () if ir is None or not isinstance(self.tk, irpt.IrTracker) else (ir,)
        if self.paused:
            self.tk.update(fi, t, frame, *x)  # 追うのは続ける（家へ戻ったときに古い列を持ち越さないように）
            return
        n_done = len(self.tk.done)
        t0 = self.clock()
        pred = self.tk.update(fi, t, frame, *x)
        now += self.clock() - t0  # 缶を探すのにかかった分（缶と決めた枚は 40ms ほど）
        halt = self.unseen(t) > self.UNSEEN if self.tk.can is not None else self.halted  # 追うのをやめた枚では、止めたままにする
        if halt != self.halted:
            self.halted = halt
            self.ev('unseen', fi=fi, t=t, halt=halt)
            if halt:
                say('写っているはずの所に物が無い。間違いとみて止まる')
        if pred is not None:
            t_last, t_cross, L = pred
            want = self.goal(L[:2], t_cross - t)
            d = want - self.home_floor
            dist = float(np.hypot(*d))
            reach = self.reach if self.free is None or dist < 0.01 else min(self.reach, self.free.dist(*d))
            if dist > reach:  # 家から reach より遠い所と、壁や物の向こうへは行かない（その手前で止まる）
                want = self.home_floor + d * reach / dist
            if self.way is not None:
                w = self.way(want, self.state != 'track')
                if w is None:  # 道に人がいる。行かない
                    self.ev('way_no', fi=fi, t=t, want=want)
                    return
                want = w
            odo, tgt, ok = self._send(want, t_cross - now)
            if self.state != 'track':
                self.ev('track', fi=fi, t=t)
                say(f'缶を見つけた（枚 {fi}）。縁を通るまで {1000 * (t_cross - now):.0f}ms、家から {100 * float(np.hypot(*(np.asarray(L[:2]) - self.home_floor))):.0f}cm')
            self.state, self.n_fix = 'track', 0
            self.last, self.want = (t_cross, np.asarray(L, float), odo), want
            self.ev('pred', fi=fi, t=t, now=now, t_cross=t_cross, L=L, want=want, odo=odo, tgt=tgt, lv=self.level, clipped=dist > reach, sent=ok)
        elif self.state == 'track' and self.last is not None and now < self.last[0]:
            self._send(self.want, self.last[0] - now)  # 新しい予測が無くても、走っているあいだに直した位置と向き（spot.Track）で送り直す
        if len(self.tk.done) > n_done and self.state == 'track':
            can = self.tk.done[-1]
            tc, L = detect.cross(can['s'], can['t_s'], RIM_H, k=can['k'], b=can.get('b'))
            self.ev('can_done', fi=fi, t=t, t_cross=tc, L=L, n=len(can['p']), k=can['k'], n_ir=len(can.get('isir', ())), b=can.get('b'))
            self.ev('points', P=[[round(float(x), 5) for x in np.hstack(q)] for q in can['p']], ir=sorted(can.get('isir', ())))  # 測った点（あとで当てはめ直せるように。数 KB）
            self.results.append(dict(t_cross=tc, L=None if L is None else np.asarray(L, float), last=self.last))
            self.state = 'after'
            self.until = now + self.AFTER_SEC
        elif self.state == 'track' and self.last is not None and now > self.last[0] + 0.5:
            self.state = 'after'  # 缶を見失った
            self.until = now + self.AFTER_SEC
        if self.state == 'after' and now >= self.until:
            self.state = 'home'
            self.go_home()
            self.ev('home', t=t)
        if self.state == 'home':
            st, link = self.rb.link.st, self.rb.link
            if math.hypot(link.x - self.home_odo[0], link.y - self.home_odo[1]) > 3.0:
                self.go_home()  # 戻る途中で、位置と向きを直した（spot.Track）
            if st and math.hypot(st.x - self.home_odo[0], st.y - self.home_odo[1]) < 20:
                self.state = 'idle'
                self.ev('idle', t=t)
        self._rest(now)

    def _rest(self, now):
        """家で止まったら、目標をいまいる所に置き直す。残りの数 mm を押し続けると、機体は輪が止められたとみて 1 秒休む
        （2026-12-28 の夜は、投げる直前に休んだ）。測り直しで目標が変われば、また動いてから置き直す。"""
        st, link = self.rb.link.st, self.rb.link
        if self.state != 'idle' or st is None or self.way is not None:  # 家の外では置き直さない（HOME_LEVEL は範囲が狭く、範囲の外とみて止まる）
            self.still = None
            return
        if self.still is None or math.hypot(st.x - self.still[0], st.y - self.still[1]) > 1.5:
            self.still = (st.x, st.y, now)
        elif now - self.still[2] > self.REST_SEC and math.hypot(st.x - link.x, st.y - link.y) > self.REST_MM:
            self.still = (st.x, st.y, now)
            wide = max(abs(st.x), abs(st.y)) > proto.AREA_MM_L[self.HOME_LEVEL] - 50  # 段 0 の範囲の外だと、機体が目標を丸めて動き出す（2026-12-30 夜。白い LED のくり返し）
            link.set_target(K_GOTO, st.x, st.y, proto.GESTURE_LEVEL if wide else self.HOME_LEVEL)
            self.ev('rest', x=st.x, y=st.y)


def fly_geom(floor, intr):
    """飛ぶ物に使う FixGeom。Depth のずれは、画の真ん中での値だけを使う。床で合わせた左右・上下の傾きは、画の上のほうでは合わなかった
    （2026-12-29 の 38 投で、残りが 0.43 → 0.37 画素）。"""
    return FixGeom(floor[:3], floor[3], intr, (*(floor[4:5] or [0.0]), 0.0, 0.0))


def make_session(a, intr, scale, frames_for_bg, floor):
    geom = fly_geom(floor, intr)
    p50, p84, bg = np.percentile(frames_for_bg, [50, 84, 90], axis=0)
    det = detect.Detector(noisy_background(p50, p84, scale), scale, geom, cell=4)
    return geom, det, bg.astype(np.int32)


class BgMaker:
    """投げる段で背景を取り直す。画をためるのは缶を追う流れの中で 1 枚ずつ、計算は別のスレッドで。
    前は流れを止めて取り直し、Pi で 1〜3 秒見えない時間ができて、そのあいだの投げを逃した（2026-12-28）。
    ゴミを追っているあいだ（busy_fn）は、計算を途中で止めて待つ（重なると、1 枚の処理が 13ms → 30〜60ms になった。2026-12-29）。"""
    N, STEP = 30, 2  # 60 枚/秒なら 1 枚おきに 30 枚（1 秒ぶん）

    def __init__(self, a, cam, floor, busy_fn=lambda: False):
        self.a, self.cam, self.floor, self.busy_fn = a, cam, floor, busy_fn
        self.STEP = per60(cam, self.STEP)
        self.buf, self.k, self.th, self.det = [], 0, None, None

    def busy(self):
        return self.th is not None

    def drop(self):
        """ためた画を捨てる（缶が飛んできた、機体が家を離れた）。計算が始まっていれば、そのまま終わらせる。"""
        self.buf = []

    def add(self, frame):
        if self.th is None:
            self.k += 1
            if self.k % self.STEP == 0:
                self.buf.append(frame)
            if len(self.buf) >= self.N:
                self.th = threading.Thread(target=self._make, args=(self.buf,), daemon=True)
                self.buf = []
                self.th.start()

    def _make(self, fr):
        """画を横の帯に分けて計算する（numpy が Python の順番待ちを放しているあいだに、缶を追う流れが進む）。"""
        H, out = fr[0].shape[0], []
        for y in range(0, H, 16):
            while self.busy_fn():
                time.sleep(0.02)
            out.append(np.percentile(np.stack([f[y:y + 16] for f in fr]), [50, 84], axis=0))
            time.sleep(0.002)
        p50, p84 = np.concatenate(out, axis=1)
        geom = fly_geom(self.floor, self.cam.intr)
        self.det = detect.Detector(noisy_background(p50, p84, self.cam.scale), self.cam.scale, geom, cell=4)

    def take(self):
        """できていれば新しい Detector を返す（1 回だけ）。"""
        if self.det is None:
            return None
        self.th.join()
        d, self.det, self.th = self.det, None, None
        return d


def report_throw(robot, cal, c, r, cam, k, ev, trk=None):
    """投げた 1 回の結果: 缶が縁を通った所と、そのときの機体の中心のずれ。trk（spot.Track）が画で測っていれば、その本当の位置で。
    無ければ、車輪の回りからの位置で（座標合わせのずれは入っていない）。"""
    if r['L'] is None:
        ui_result(f'{k} 回目: 缶の縁の高さを通る所が出なかった')
        return
    L = np.asarray(r['L'][:2], float)
    home = r['home'] = float(np.hypot(*(L - c.home_floor)))
    t_us = r['t_cross'] * 1e6 + (proto.now_us() - cam.now() * 1e6)  # 画の時計 → Link の時計
    sts = list(robot.statuses)
    j = min(range(len(sts)), key=lambda i: abs(sts[i][0] - t_us)) if sts else None
    if j is None or abs(sts[j][0] - t_us) > 0.2e6:
        ui_result(f'{k} 回目: 縁を通った所は家から {100 * home:.0f}cm（そのときの機体の様子が無い）')
        return
    pos = cal.to_floor((sts[j][1], sts[j][2]))
    r['odo_cross'], r['k'] = np.array(sts[j][1:3], float), k  # 止まってから本当の位置を測ったとき（spot.py）に、この回の本当のずれを出す
    miss, q = float(np.hypot(*(pos - L))), trk.at(r['t_cross']) if trk else None
    ev('throw', k=k, L=L, home=home, miss=miss, pos=pos)
    if q is not None:
        r['true'], miss = True, float(np.hypot(*(q - L)))
        ev('throw_true', k=k, miss=miss, pos=q, L=r['L'], odo=pos)
    verdict = '入るはず' if miss <= HIT_M else ('縁に当たりうる' if miss <= MISS_M else '外れる見込み')
    ui_result(f'{k} 回目: 縁を通った所は家から {100 * home:.0f}cm。そのとき機体の中心から {100 * miss:.1f}cm'
              f'（{verdict}。機体の位置は、{"赤外線の画で測った" if q is not None else "車輪の回りから"}）')


class ThrowRec:
    """--save-throws: 投げるたびに、前後の Depth を（depth.npy・meta.json）で残す。検出を開発PC で直すため。
    赤外線の画もあれば ir.npy に残す（irpt.py を直すとき、記録を流し直せるように）。
    画は直前の SEC 秒ぶんを持っておき（90 枚/秒で 1 秒 147MB）、缶の列が終わって AFTER 秒たったら、別のスレッドで 1 枚ずつ書く。"""
    SEC, AFTER = 2.6, 0.7

    def __init__(self, root, cam, floor, cal, name, ev):
        self.root, self.cam, self.floor, self.cal, self.name, self.ev = Path(os.path.expanduser(root)), cam, floor, cal, name, ev
        self.ring = deque(maxlen=int(self.SEC * getattr(cam, 'fps', 60)))
        self.due, self.k, self.th = None, 0, None

    def add(self, f, n_results, seen, left=0.0):
        """left: 最後の列が縁を通るまでの残り（s）。飛んでいる途中で見失った回も、縁を通ったあとまで残す
        （2026-12-28 は、見失ってから 0.7 秒で書いたので、入ったかどうかが写らない回があった）。"""
        if f is not None:
            self.ring.append(f)
        now = time.monotonic()
        if n_results > seen:  # 途中で見失って 2 つに分かれた列は、1 つの記録にまとまる
            self.used = dict(c0=self.cal.c0.tolist(), phi=self.cal.phi, scale=self.cal.scale, home=self.cal.home.tolist())  # 受けに行ったときの座標合わせ（このあと直ることがある）
            self.due = now + max(0.0, min(left, 1.5)) + self.AFTER
        if self.due and now >= self.due and not (self.th and self.th.is_alive()):
            self.due = None
            self.k += 1
            self.th = threading.Thread(target=self._save, args=(list(self.ring), self.k, n_results), daemon=True)
            self.th.start()

    def _save(self, fs, k, n_results):
        d = self.root / f'{self.name}-{k:02d}'
        d.mkdir(parents=True, exist_ok=True)
        try:
            if fs[0][2] is not None:
                with open(d / 'depth.npy', 'wb') as f:
                    np.lib.format.write_array_header_1_0(f, dict(descr='<u2', fortran_order=False, shape=(len(fs),) + fs[0][2].shape))
                    for x in fs:
                        f.write(memoryview(np.ascontiguousarray(x[2])).cast('B'))
                        time.sleep(0.002)  # 缶を追う流れと、機体へ送る流れにゆずる
            if all(len(x) > 3 and x[3] is not None for x in fs):
                with open(d / 'ir.npy', 'wb') as f:
                    np.lib.format.write_array_header_1_0(f, dict(descr='|u1', fortran_order=False, shape=(len(fs),) + fs[0][3].shape))
                    for x in fs:
                        f.write(memoryview(np.ascontiguousarray(x[3])).cast('B'))
                        time.sleep(0.002)
            (d / 'meta.json').write_text(json.dumps(dict(
                kind='catch', created=time.strftime('%Y-%m-%dT%H:%M:%S'), base=getattr(self.cam, 'base', detect.BASE), gain=getattr(self.cam, 'gain', None), vc=getattr(self.cam, 'vc', None), depth_scale=self.cam.scale, intrinsics=self.cam.intr,
                frames=dict(timestamp_ms=[x[1] * 1000 for x in fs], number=[int(x[0]) for x in fs]), n_results=n_results,
                floor=list(map(float, self.floor)), calib=self.used)), encoding='utf-8')
            self.ev('throw_rec', dir=str(d), n=len(fs), first=int(fs[0][0]), last=int(fs[-1][0]))
        except OSError as e:
            say(f'投げた画を書けなかった: {e}')

    def close(self):
        if self.th:
            self.th.join(20)


class LookRec(ThrowRec):
    """投げるたびに、縁を通る前後の左の赤外線の画だけを、間引いて残す（1 回 約 16MB）。外れた理由を、本当の位置で確かめるため（spot.measure がそのまま使える）。
    ThrowRec（1 回 380MB）は、書き終わるまで次の投げの計算を遅らせた（2026-12-29 の床の 3 回目）。"""
    STEP, BEFORE, PAST = 4, 1.1, 0.6

    def __init__(self, *a):
        super().__init__(*a)
        self.ring, self.i = deque(maxlen=self.ring.maxlen // self.STEP), 0

    def add(self, f, n_results, seen, left=0.0):
        self.i += 1
        keep = self.i % self.STEP == 0 and len(f) > 3 and f[3] is not None
        super().add((f[0], f[1], None, f[3][0].copy()) if keep else None, n_results, seen, left)

    def _save(self, fs, k, n_results):
        t1 = fs[-1][1] if fs else 0.0
        fs = [x for x in fs if x[1] > t1 - self.BEFORE - self.PAST - 0.1]  # 書き始めるのは、縁を通ってから AFTER 秒あと
        if fs:
            super()._save(fs, k, n_results)


class Score:
    """入った・外れた を数える（押すのは見ている人）。hit 回入るか miss 回外れたら終わり。
    家から FAR より遠くに落ちた投げは、終わりの数に入れず、別に数える（割合は 70cm 以内の投げで出す）。
    どこに落ちたかは Pi が測った値。Pi が見つけなかった投げは、近い投げとして数える（甘くしない）。
    投げる物は交互に変える（KINDS。缶と紙をほぼ同じ数だけ混ぜて測る）。"""
    FAR = 0.70
    KINDS = ('缶', '丸めた紙')

    def __init__(self, hit, miss):
        self.goal, self.marks = (hit, miss), []  # marks: (hit か miss, 落ちた所の家からの距離 m か None)
        self.home = None  # まだ押していない投げの、落ちた所の家からの距離

    def seen(self, home):
        """投げが 1 つ落ちた（途中で見失って 2 つに分かれた列は、あとのほうが正しい）。"""
        self.home = home

    def count(self, far=False):
        m = [c for c, d in self.marks if (d is not None and d > self.FAR) == far]
        return m.count('hit'), m.count('miss')

    def over(self):
        h, m = self.count()
        return h >= self.goal[0] or m >= self.goal[1]

    def left(self):
        """あと多くて何回投げるか。"""
        h, m = self.count()
        return 0 if self.over() else (self.goal[0] - h) + (self.goal[1] - m) - 1

    def add(self, cmd):
        if cmd == 'undo':
            if not self.marks:
                return False
            _, d = self.marks.pop()
            self.home = d if self.home is None else self.home
            return True
        if self.over():
            return False
        self.marks.append((cmd, self.home))
        self.home = None
        return True

    def text(self):
        (h, m), (fh, fm) = self.count(), self.count(far=True)
        return f'入った {h} / {self.goal[0]}・外れた {m} / {self.goal[1]}' + \
            (f'（家から {100 * self.FAR:.0f}cm より遠い投げは別: 入った {fh}・外れた {fm}）' if fh + fm else '')

    def act(self):
        """いますること（ui_do に渡す）。"""
        h, _ = self.count()
        if self.over():
            why = f'{h} 回入った' if h >= self.goal[0] else f'{self.goal[1]} 回外れた'
            return 'end', f'終わり（{why}）', f'{self.text()}。もう投げなくてよい。{END}と、次へ進む'
        kind = self.KINDS[len(self.marks) % len(self.KINDS)]
        return ('act', f'{kind}を投げる（あと多くて {self.left()} 回）',
                f'缶と丸めた紙を交互に。機体が家に戻って止まり、2 秒たってから投げる。どこへ投げてもよい。投げるたびに「入った」か「外れた」を押す。{self.goal[0]} 回入るか、{self.goal[1]} 回外れたら終わり（家から {100 * self.FAR:.0f}cm より遠くに落ちた投げは、数に入れない）')


class GestureGoals:
    """呼ぶ・離れての段: できた回数を、機体の動き（gesture.Drive の g_state）から数える。それぞれ OK 回できるか、TRY 回試したら終わり。"""
    OK, TRY = 1, 2  # 2 回ずつは 2026-12-28 にできた。カメラを 90 枚/秒にしたので、1 回ずつだけ確かめ直す

    def __init__(self):
        self.n = dict(come=[0, 0], aside=[0, 0])  # [できた, 試した]
        self.arrived = None

    def on(self, state, why):
        if state == 'come':
            self.n['come'][1] += 1
            self.arrived = None
        elif state == 'at':
            self.arrived = 'come'
        elif state == 'back':
            if self.arrived == 'come' and why == '離れて':  # 目の前の「離れて」で帰った
                self.n['come'][0] += 1
            self.arrived = None
        elif state == 'aside_go':
            self.n['aside'][1] += 1
        elif state == 'aside' and why == 'arrived':
            self.n['aside'][0] += 1

    def done(self, k):
        return self.n[k][0] >= self.OK or self.n[k][1] >= self.TRY

    def act(self):
        c, s = self.n['come'], self.n['aside']
        cnt = f'来て → 離れて {c[0]} / {self.OK}・よける {s[0]} / {self.OK}（できた回数）'
        if not self.done('come'):
            return ('act', '来て → 缶を入れる → その場で 離れて', f'家から 1.8m の所で「来て」。来て止まったら缶を入れ、その場で、前へ出した手を体の横まで大きく払う。{cnt}。'
                                                             f'反応しないのも 1 回と数え、{self.TRY} 回試したら終わりにしてよい')
        if not self.done('aside'):
            return ('act', 'ゴミ箱のすぐ前に立って 大きく払う', f'ゴミ箱を指して 0.5 秒止め、腕を伸ばしたまま横へ払う。機体がよけて、5 秒たつと家へ戻る。{cnt}。'
                                                    f'反応しないのも 1 回と数え、{self.TRY} 回試したら終わりにしてよい')
        return 'end', '終わり（ジェスチャーは十分）', f'{cnt}。{END}'


def spot_path(calib_path):
    return Path(calib_path).with_name('calib-ir.npz')


def save_fix(cal, path):
    """直した座標合わせを calib.json に書く（ほかの項目はそのまま）。"""
    try:
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        d.update(c0=cal.c0.tolist(), phi=cal.phi, heading_deg=cal.heading_deg(), home=cal.home.tolist(), odo_seq=cal.odo_seq)
        tmp = Path(path).with_suffix('.tmp')
        tmp.write_text(json.dumps(d, ensure_ascii=False, indent=1), encoding='utf-8')
        os.replace(tmp, path)
    except (OSError, ValueError) as e:
        say(f'直した座標合わせを書けなかった: {e}')


def make_spot(a, robot, cam, floor, cal, ev, c, gw):
    """本当の位置を測り直すもの: (止まるたびに測る spot.Spot, 走っているあいだ測る spot.Track)。
    座標合わせが赤外線でない・カメラが作り物のときは (None, None)。C が使えない・照射ありの明るさが無いときは (Spot, None)。"""
    p = spot_path(a.calib_path) if getattr(a, 'calib_path', None) else None
    fake = getattr(a, 'fake_ir', None)
    if p is None or not p.exists() or not (fake or hasattr(cam, 'request')):
        say('位置の測り直しは、しない（赤外線の座標合わせの画が無い）')
        return None, None
    z = np.load(p)
    lit = 'lit' in z and (bool(fake) or hasattr(cam, 'lit'))
    if fake:
        shooter = FakeIr(fake, robot.link)
        if not getattr(a, 'fake_truth', None):  # 途中の段から始めたとき
            a.fake_truth = spot.Slipper(shooter.cal, a.fake_slip, odo=(robot.link.st.x, robot.link.st.y))
        shooter.truth = getattr(a, 'fake_truth', None)
    else:
        shooter = cam
        cam.lit = lit
        cam.ir_gain = min(248.0, float(z['gain']) * IrCam.EXP / cam.IR_EXP)  # 座標合わせのときと同じ明るさになる感度（上限はカメラの 248）

    def fixed(r, where, odo):
        if r is None:
            ui_result('ゴミ箱の本当の位置を測れなかった（前に人や物がある、または暗い）。前の座標合わせのまま続ける', warn=True)
            return
        if where == 'after' and c.results and c.results[-1].get('odo_cross') is not None and not c.results[-1].get('true'):
            t = c.results[-1]
            t['true'] = True
            pos = r['q'] + cal.vec(t['odo_cross'] - odo)
            miss = float(np.hypot(*(pos - t['L'][:2])))
            ui_result(f'{t["k"]} 回目: 赤外線で測ると、縁を通ったとき、機体の中心から {100 * miss:.1f}cm')
            ev('throw_true', k=t['k'], miss=miss, pos=pos, L=t['L'])
        if where == 'after' and trk is None and c.slipped(r['big']):
            ui_result('床が滑りやすいので、受けに行く加速を下げた', warn=True)
        if r['big'] > spot.MOVE:
            say(f'位置を測り直した: {100 * r["big"]:.1f}cm・{math.degrees(r["dphi"]):+.1f}° のずれを直した')
        if c.state in ('home', 'idle') and not (gw and gw.drv.active):
            if c.n_fix >= 3:  # 戻り直しても合わない（車輪が空回りしている、など）。動き続けないように、次に家を離れるまでここでやめる
                ui_result('戻り直しても家に合わない。機体が何かに引っかかっていないかを見る', warn=True)
                return False
            c.n_fix += r['big'] > spot.MOVE
            st = robot.link.st
            c.go_home()  # 家のオドメトリでの位置が変わった
            if c.state == 'idle' and st and math.hypot(st.x - c.home_odo[0], st.y - c.home_odo[1]) > 1000 * spot.MOVE:
                c.state = 'home'

    def odo_at(t):
        """画の時刻 t（s）の、オドメトリの位置（mm）。いちばん新しい様子より 40ms まで先なら、その様子の値。"""
        us, st = t * 1e6 + (proto.now_us() - cam.now() * 1e6), list(robot.statuses)
        if not st or us - st[-1][0] > 40e3:
            return None
        i = len(st) - 1
        while i > 0 and st[i][0] > us:
            i -= 1
        a, b = st[i], st[min(i + 1, len(st) - 1)]
        if not 0 <= us - a[0] <= 150e3:
            return None
        f = min(1.0, (us - a[0]) / (b[0] - a[0])) if b[0] > a[0] else 0.0
        return np.array([a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])])

    geom = detect.Geom(floor[:3], floor[3], cam.intr)
    bright = z['lit' if lit else 'bright'].astype(np.float32)
    pr = spot.Proc(bright, geom, RIM_H)
    sp = spot.Spot(cal, shooter, pr, ev, fixed, save=lambda: save_fix(cal, a.calib_path))
    trk = spot.Track(cal, pr, geom, RIM_H, bright, odo_at) if lit and pr.fast else None
    say('位置の測り直し: 止まるたび' + ('と、走っているあいだ' if trk else '') + ('（照射は消さない）' if lit else '（照射を 0.28 秒消して撮る）'))
    return sp, trk


class Rezero:
    """家で止まっているあいだに、オドメトリの原点を、いまいる所に取り直す（do_run の 1 周ごとに step を呼ぶ）。

    なぜ: 機体が数える位置は、走るたびに本当の位置から離れる（座標合わせは spot.py が直すので、家へは戻れる）。家が原点から離れると、ファームが
    目標を丸める範囲（段 3 で ±1100mm）に行き先がかかり、受けに行く途中で切られる。2026-12-30 夜は 25 投で 1m 離れ、13 投で切られた。
    ファームが原点を 0 にするのは、始めていないときだけ。そこで、止める → 0 にする → 始める、を続けて送る（家では輪の力が切れているので、0.05 秒ほど）。
    そのあいだに「止める」が押されたら、始め直さない。"""
    FAR = proto.AREA_MM_L[3] - Catcher.PASS_BOX  # 家が原点からこれより離れたら（mm）。これ以内なら、家からどの向きへも PASS_BOX まで行ける
    STILL = 0.7  # 止まってからこれだけ待つ（s）。ファームが「輪が止まっている」とみるのは 0.5 秒あと
    WAIT, SETTLE = 0.6, 0.15  # 0 になるのを待つ時間と、やめたあとに様子を見る時間（s）
    PRESS = 0.3  # 「始める」が効かなければ（輪がまだ止まっていない、など）、この間隔（s）で送り直す
    LATE = 3.0  # 取り直しにこれより長くかかったら（中継役が切れたなど）、始め直さない（人に押してもらう）
    AGAIN = 30.0  # 取り直せなかったら、次に試すまで（s）

    def __init__(self, robot, c, sp, trk, ev, save):
        self.rb, self.link, self.c, self.sp, self.trk, self.ev, self.save = robot, robot.link, c, sp, trk, ev, save
        self.phase = None  # None → zero（0 になるのを待つ）→（settle: だめだったので、頼みを取り消して様子を見る）→ arm（始まるのを待つ）→ None
        self.pos, self.t_still, self.t_next = None, 0.0, 0.0
        self.t0 = self.t = 0.0
        self.old, self.seq0 = None, 0
        self.closing = False

    def step(self, may):
        """may: いま取り直してよいか（家で待っていて、ゴミもジェスチャーも無く、位置の測り直しが済んでいる）。"""
        now, link = time.monotonic(), self.link
        st = link.st
        if st is None:
            return
        if self.phase is None:
            p = np.array([st.x, st.y])
            if self.pos is None or np.hypot(*(p - self.pos)) > 2.0:
                self.pos, self.t_still = p, now
            if may and not st.flags & proto.S_OUT and now - self.t_still > self.STILL and now >= self.t_next and now - self.rb.t_stop > 1.0 and link.armed() and link.fresh(0.1) \
                    and max(abs(self.c.home_odo)) > self.FAR:
                self.phase, self.t0, self.t, self.old, self.seq0 = 'zero', now, now, st, link.odo_seq
                self.rb.quiet = self.rb.rezero = True
                link.reset_odo()
                link.stop()
            return
        zeroed = math.hypot(st.x, st.y) < math.hypot(st.x - self.old.x, st.y - self.old.y)  # 原点が移った（前の所より、0 に近い）
        if self.phase == 'zero':
            if zeroed and st.odo_seq != self.seq0:
                self._rebase(st)
                self._arm(now)
            elif now - self.t > self.WAIT:
                with link.lock:
                    link.odo_seq = self.seq0  # 頼みを取り消す（残しておくと、あとで止まったときに原点が移る）
                self.phase, self.t = 'settle', now
        elif self.phase == 'settle':
            if now - self.t > self.SETTLE and link.fresh(0.1):
                with link.lock:
                    link.odo_seq = st.odo_seq
                if zeroed:
                    self._rebase(st)
                else:
                    self.t_next = now + self.AGAIN
                self._arm(now)
        elif self.phase == 'arm':
            if link.armed():
                self._end(True)
            elif self._stopped() or now - self.t > self.PRESS:
                self._arm(now)

    def _stopped(self):
        return self.closing or self.rb.t_stop >= self.t0

    def _rebase(self, st):
        """座標合わせと、オドメトリの座標で覚えている物を、新しい原点に移す。家（床の上の点）と、機体の本当の所は変わらない。"""
        cal, p0, a = self.c.cal, np.array([self.old.x, self.old.y]), self.old.th
        R = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])  # 前の座標での差 → 新しい座標（新しい +Y は、いまの機体の前）
        cal.set(cal.to_floor(p0), cal.phi + a)
        cal.odo_seq = st.odo_seq
        self.rb.statuses.clear()
        self.sp.rebase(lambda o: R @ (np.asarray(o, float) - p0))
        if self.trk is not None:
            self.trk.rebase()
        self.c.still = self.pos = None
        if self.c.state == 'idle':
            self.link.set_target(K_GOTO, 0.0, 0.0, self.c.HOME_LEVEL)  # いまいる所で待つ
        else:
            self.link.hold()  # ゴミが飛んできた。次の画で、新しい座標の目標を送る
        self.save()
        self.ev('rezero', old=p0, th=a, c0=cal.c0, phi=cal.phi, ms=1000 * (time.monotonic() - self.t0))

    def _arm(self, now):
        if self._stopped() or now - self.t0 > self.LATE:
            self._end(False)
            return
        self.link.press_arm()
        if self._stopped():  # ちょうど「止める」が押された
            self.link.stop()
        self.phase, self.t = 'arm', now

    def _end(self, ok):
        self.phase = None
        self.rb.quiet = self.rb.rezero = False
        self.ev('rezero_end', ok=ok, ms=1000 * (time.monotonic() - self.t0))
        say(f'オドメトリの原点を取り直した（{1000 * (time.monotonic() - self.t0):.0f}ms）' if ok else '原点を取り直すあいだに、機体が止まった')

    def close(self):
        """途中で段を終えるとき: 原点が移ったかどうかを見届けてから終える（機体は始めない）。"""
        self.closing, end = True, time.monotonic() + 1.5
        while self.phase is not None and time.monotonic() < end:
            self.step(False)
            time.sleep(0.01)
        if self.phase is not None:
            self._end(False)


READY_SEC = 2.0  # 家で止まってから、LED を緑（投げてよい）にするまで。ページの「2 秒たってから投げる」と同じ
NO_FRAME = 5  # 画がこれだけ続けて（1 秒ずつ待って）届かなければ、カメラが抜けたとみる


def do_run(a, robot, cam, floor, cal, ev, level, reach, kpos, test_sec=0.0, score=None, goals=None, with_gesture=False):
    """投げた缶を受けに行く。「この段を終える」（または test_sec 秒）で、機体を止めて戻る。
    score: 入った・外れた を数える（Score）。goals: 呼ぶ・離れて の回数を数える（GestureGoals）。"""
    link = robot.link
    link.set_phase('run')
    ui_do('wait', 'ゴミ箱から離れて待つ', '背景を 5 秒取る')
    if hasattr(cam, 'light'):
        cam.light()
    geom, det, bg0 = make_session(a, cam.intr, cam.scale, grab(cam, 2.0), floor)
    geom_low = FixGeom(floor[:3], floor[3], cam.intr, floor[4:7]) if len(floor) >= 7 else geom  # 床と人を見る側は、左右・上下の傾きも直す（飛ぶ物を見つけるまでは fly_geom）
    c = Catcher(robot, cal, geom, det, level, reach, ev, kpos=kpos, fps=getattr(cam, 'fps', 60), ir=make_ir(cam, geom_low, bg0))
    c.free = make_free(a, geom_low, cam, bg0, c.home_floor)
    say(f'家から進んでよい距離: {c.free.text()}')
    if c.free.near():
        ui_result(f'{c.free.near()}に壁か物があるので、そちらへはその手前までしか行かない', warn=True)
    ev('free', tab=c.free.tab)
    gw = None
    if with_gesture:
        def ev_g(name, **kw):
            if name == 'g_state' and goals is not None:
                goals.on(kw['state'], kw['why'])
            ev(name, **kw)

        gw = make_watch(a, robot, cam, cal, ev_g, geom_low, bg0, lambda: ui_do(*act_now()))
    tr_ = None
    for cls, d in ((ThrowRec, getattr(a, 'save_throws', None)), (LookRec, getattr(a, 'look', None))):
        if d and tr_ is None:
            tr_ = cls(d, cam, floor, cal, time.strftime('t%m%d-%H%M%S'), ev)
    sp, trk = make_spot(a, robot, cam, floor, cal, ev, c, gw)
    rz = Rezero(robot, c, sp, trk, ev, lambda: save_fix(cal, a.calib_path)) if sp is not None else None
    n_rec = 0
    n_want = 0 if score or goals else (getattr(a, 'n_throws', 0) or 0)
    n_thr, t_prev = 0, None  # Pi が見つけた投げの数（途中で見失って 2 つに分かれた列は 1 回と数える）、前の回の縁を通った時刻

    def act_now():
        """いますること。何回投げれば終わりかが、画面だけで分かるように出す。"""
        if score or goals:
            return (score or goals).act()
        g = '。呼ぶときは「来て」、帰すときは手を大きく横へ払う' if gw else ''
        if n_want and n_thr >= n_want:
            return 'end', END, f'{n_thr} 回投げた。もう十分なので、これで終わり{g}'
        left = f'投げる（あと {n_want - n_thr} 回）' if n_want else '投げる・呼ぶ' if gw else '投げる'
        return 'act', left, f'機体が家に戻って止まり、2 秒たってから投げる{g}。終わるときは{END}'

    ev('start', level=level, reach=reach, kpos=kpos, home_floor=c.home_floor, gesture=gw is not None)
    say(f'家は床の ({c.home_floor[0]:+.3f}, {c.home_floor[1]:.3f})、段 {level}、家から {reach:.1f}m まで、KPOS {kpos or "ファームの値"}')
    what = '呼ぶ・離れて' if goals else f'投げる（段 {level}）'
    if not robot.start_robot(f'{what}。押すと機体が始め、家（座標合わせの原点）へゆっくり戻って待つ'):
        if gw is not None:
            gw.close()
        if sp is not None:
            sp.close()
        return
    CTL.marks.clear()
    CTL.marking = score is not None

    ready = [None]  # 家で止まって待ち始めた時刻

    def led_now():
        """投げる段の LED。緑は、投げてよいとき（家に戻って止まり、2 秒たった）だけ。"""
        t = time.monotonic()
        g = gw.drv.led() if gw is not None else None
        if c.state != 'idle' or (gw and gw.drv.active and not gw.drv.standing):
            ready[0] = None
        elif ready[0] is None:
            ready[0] = t
        if not robot.armed():
            return proto.LED_WAIT
        if c.state in ('track', 'after'):
            return proto.LED_RUN
        if g is not None and not (gw.drv.active and ready[0] is not None and t - ready[0] >= READY_SEC):  # よけた所で止まって待つときも、緑にする
            return g
        return proto.LED_READY if ready[0] is not None and t - ready[0] >= READY_SEC else proto.LED_RUN

    def show_score():
        if UI_:
            UI_.score(score.text() if score else None)

    show_score()
    link.led_own, link.led = True, proto.LED_RUN  # 家へ戻っているところ
    ui_do(*act_now())
    robot.want_arm = True  # 止まったあと、「始める・次へ」で始め直す
    t_end = time.monotonic() + test_sec if test_sec else None
    last_bg = time.monotonic()
    bgm = BgMaker(a, cam, floor, lambda: c.state == 'track' or c.tk.can is not None)
    skip0, n_loop, ms = cam.skipped, 0, deque(maxlen=60 * 60)
    was_armed, n_res, n_none = True, 0, 0
    gc.collect()
    gc.freeze()  # 後片付け（GC）が、ここまでに作った物を毎回見て回らないようにする（Pi で 1 回 18ms、流れが止まっていた）
    try:
        while not robot.long_pressed.is_set() and not (t_end and time.monotonic() > t_end) and not robot.lost:
            if n_loop:
                ms.append((time.perf_counter() - t_loop) * 1000)
            f = cam.get(1.0)
            t_loop = time.perf_counter()
            n_loop += 1
            if f is None:
                say('カメラから届かない')
                n_none += 1
                if n_none >= NO_FRAME:
                    raise CamLost('投げる段で、画が届かなくなった')
                continue
            n_none = 0
            c.step(f[0], f[1], f[2], cam.now(), f[3] if len(f) > 3 else None)
            if rz is not None and robot.calib_ok(cal):
                rz.step(c.state == 'idle' and c.tk.can is None and sp.settled and sp.first is None and not (gw is not None and (gw.drv.active or c.paused)))
            if tr_:
                tc = c.results[-1]['t_cross'] if c.results else None
                tr_.add(f, len(c.results), n_rec, 0.0 if tc is None else tc - cam.now())
                n_rec = len(c.results)
            if gw is not None:
                idle = c.state == 'idle' and c.tk.can is None
                if gw.drv.active and c.state == 'home':  # 家の外から受けに行って、受け終えた。戻るのは、人や物を見ながら（Drive）
                    c.state = 'idle'
                    gw.drv.go_home('受けたあと')
                if (idle or (gw.drv.active and c.state == 'idle')) and not robot.rezero:
                    gw.step(f[1], f[2], idle)
                c.paused = gw.drv.active and c.state == 'idle' and not gw.drv.open  # 走り出したら、受け終わるまで休ませない
                c.way = gw.drv.way if gw.drv.active else None
                if gw.drv.active:
                    c.n_fix = 0
            if not robot.calib_ok(cal):  # 機体が起動し直した（robot.lost が立ち、次の周で抜ける）
                link.hold()
                continue
            if sp is not None and link.st is not None:
                st = link.st
                here = (st.x, st.y)
                if getattr(sp.sh, 'truth', None):
                    sp.sh.truth.move(here, st.odo_seq)
                out = gw is not None and gw.drv.active and c.state == 'idle'  # ジェスチャーで家の外にいて、ゴミを受けてはいない
                if trk is not None and not out and not robot.rezero:
                    m = link.motion()
                    im = sp.sh.live(f[1]) if hasattr(sp.sh, 'live') else (f[1], f[3][0] if len(f) > 3 and f[3] is not None else None)
                    if trk.step(*im, link.armed() and (c.state == 'track' or (m is not None and math.hypot(m[2], m[3]) > 25.0))):
                        sp.prev = None  # 向きは、走っているあいだに直した。止まったときの 2 点の組では、もう直さない
                # 缶を追っているあいだと、ジェスチャーで人のそばにいるあいだは撮らない
                if not robot.rezero:
                    sp.step(here, link.armed() and c.state != 'track' and c.tk.can is None and not out,
                            'after' if c.state == 'after' else 'home')
            armed = robot.armed()
            if was_armed and not armed:
                st = link.st
                why = proto.STOP_JA.get(st.stop, st.stop) if st and st.stop else '?'
                if gw is not None:
                    gw.drv.reset()
                    c.paused = False
                c.state = 'home'  # 始め直したら家へ戻る（古い目標へ行かない）
                c.go_home()
                ui_do('press', PRESS, f'機体が止まった（{why}）。まわりを見てから押すと始め直す（家へ戻る）')
            elif armed and not was_armed:
                ui_do(*act_now())
            was_armed = armed
            link.led = led_now()
            while CTL.marks and c.state != 'track':  # 飛んでいる途中に押されたら、どこに落ちたかが分かるまで待つ
                cmd = CTL.marks.popleft()
                if score is None or not score.add(cmd):
                    say('数は変えなかった（もう終わっている、または戻すものが無い）')
                    continue
                h, m = score.count()
                last = float(cam.now() - t_prev) if t_prev is not None else None
                ev('mark', cmd=cmd, hits=h, misses=m, far=score.count(far=True), home=score.marks[-1][1] if cmd != 'undo' else None, n_found=n_thr,
                   k=n_res, sec_since=last)
                ui_result(f'{ctl.NAME[cmd]}（{score.text()}）')
                show_score()
                if armed:
                    ui_do(*act_now())
            while n_res < len(c.results):
                tc = c.results[n_res]['t_cross']
                if tc is not None and cam.now() < tc + 0.15:
                    break  # 落ちる前に見失った: 落ちるはずの時刻まで待ってから、機体とのずれを出す
                n_res += 1
                report_throw(robot, cal, c, c.results[n_res - 1], cam, n_res, ev, trk)
                if score:
                    score.seen(c.results[n_res - 1].get('home'))
                if tc is not None:
                    if t_prev is None or tc - t_prev > 1.0:
                        n_thr += 1
                        if armed:
                            ui_do(*act_now())
                    t_prev = tc
            # 家で 20 秒待つごとに背景を取り直す（人や物の置き場所が変わる）。取り直すあいだも、缶を探すのは止めない
            if c.state == 'idle' and c.tk.can is None and not (gw and gw.drv.active):
                det = bgm.take()
                if det is not None:
                    c.tk.det = det
                    last_bg = time.monotonic()
                    ev('bg', skipped=cam.skipped - skip0, n=n_loop, ms=float(np.median(ms)), ms95=float(np.percentile(ms, 95)))
                elif time.monotonic() - last_bg > a.bg_every:
                    bgm.add(f[2])
            else:
                bgm.drop()
    finally:
        gc.unfreeze()
        link.led_own, link.led = False, proto.LED_WAIT
        robot.want_arm = CTL.marking = False
        if rz is not None:
            rz.close()
        if UI_:
            UI_.score(None)
        robot.disarm()
        if tr_:
            tr_.close()
        if gw is not None:
            gw.close()
        if sp is not None:
            sp.close()
            say(f'位置の測り直し: 使えた {sp.n_ok} 回・合わなかった {sp.n_ng} 回')
            if trk is not None and trk.ms:
                say(f'走っているあいだの位置直し: 使えた {trk.n} 回・使わなかった {trk.n_bad} 回、1 回の計算 中央 {np.median(trk.ms):.0f}ms・95% {np.percentile(trk.ms, 95):.0f}ms')
                ev('track_end', n=trk.n, bad=trk.n_bad, ms=float(np.median(trk.ms)), ms95=float(np.percentile(trk.ms, 95)))
    if score:
        ev('score', hits=score.count()[0], misses=score.count()[1], far=score.count(far=True), marks=score.marks)
        ui_result(f'投げた結果: {score.text()}（Pi が見つけた投げ {n_thr} 回）')
    if goals:
        ev('goals', **goals.n)
        ui_result('ジェスチャーの結果: ' + '・'.join(f'{ja} できた {goals.n[k][0]} / 動いた {goals.n[k][1]}' for k, ja in (('come', '来て → 離れて'), ('aside', 'よける'))))
    say(f'投げるのを終えた（{len(c.results)} 回）。処理した画 {n_loop} 枚、間に合わず捨てた画 {cam.skipped - skip0} 枚'
        + (f'、1 枚の処理 中央 {np.median(ms):.1f}ms・95% {np.percentile(ms, 95):.1f}ms' if ms else ''))
    if gw is not None:
        say(gw.summary() + f'。見分けて動いた {gw.drv.n_done} 回')
        ev('gesture_end', n=gw.drv.n_done, ms_med=float(np.median(gw.ms)) if gw.ms else None,
           ms_max=float(max(gw.ms)) if gw.ms else None)


def make_ir(cam, geom, bg0):
    """飛ぶゴミを赤外線で測る用意: 右の画の縦のずれを、いま見えている部屋で測る（Pi で 2 秒ほど）。赤外線の画が無ければ None（Depth だけで追う）。"""
    fs = []
    for _ in range(12):
        f = cam.get(1.0)
        if f is not None and len(f) > 3 and f[3] is not None:
            fs.append(f[3])
    if len(fs) < 4:
        say('左右の赤外線の画が無いので、Depth だけで追う')
        return None
    m = np.mean(fs, 0)
    r = irpt.vert_map(m[0], m[1], geom.fx * cam.base / np.maximum(bg0 * cam.scale, 0.3) * (bg0 > 0))
    vc = irpt.VC0 if r is None or r[2] < 30 or r[1] > 0.2 else r[0]
    say(f'右の画の縦のずれ {np.round(vc, 2).tolist()}' + (f'（窓 {r[2]}、残り {r[1]:.2f}）' if vc is not irpt.VC0 else '（測れなかったので、前の値）'))
    cam.vc = [float(x) for x in vc]
    return dict(geom_ir=geom, vc=np.asarray(vc, float), base=cam.base)


def make_free(a, geom, cam, bg0, home):
    """投げ始める前に 1 回: 人のいない背景（床を測ったときの物）から、家のまわりの空いている距離の表を作る。"""
    p = getattr(a, 'floor_bg_path', None)
    bg = np.load(p) if p and Path(p).exists() else bg0
    pp = gesture.People(geom, cam.scale, bg.shape, bg, gesture.STRIDE)
    S = pp.static[~free.shadow(pp.static, pp.static_h, home, -float((geom.R @ geom.foot)[2]))]
    return free.Free(S, home, lambda q: place.in_view([(q[0], q[1], 0.0)], geom, cam.intr))


def make_watch(a, robot, cam, cal, ev, geom, bg0, at_home):
    """07: ジェスチャーを見る。人を取り出す背景は、床を測ったときの floor-bg.npy（人がいない）。無ければ投げる段の初めの 2 秒。"""
    p = getattr(a, 'floor_bg_path', None)
    bg = np.load(p) if p and Path(p).exists() else None
    if bg is None:
        ui_result('ジェスチャー: 床を測ったときの背景が無いので、投げる段の初めの 2 秒の背景を使う（そのとき写っていた人は見えにくい）',
                  warn=True)
        bg = bg0
    from types import SimpleNamespace

    def do(kind, text, detail=''):
        """家に戻ったとき（Drive は「投げる」と出す）は、この段のいますることに戻す。"""
        if text == '投げる':
            at_home()
        else:
            ui_do(kind, text, detail)

    W = gesture.Watch if getattr(a, 'g_inproc', False) else gesture.WatchProc  # ふつうは別のプロセスで見分ける
    w = W(robot.link, cal, geom, cam.intr, cam.scale, (cam.intr['height'], cam.intr['width']), bg,
          SimpleNamespace(do=do, result=ui_result), ev, a)
    if hasattr(cam, 'bin_fn'):  # 作り物のカメラ（gsim）が機体を描くため
        cam.bin_fn = w.drv.robot
    say(f'ジェスチャーを受け付ける（来て: 家から {a.g_reach:.1f}m まで・人の {a.g_stop:.2f}m 手前、離れて: 家で {a.g_aside:.1f}m よける。段 {gesture.LEVEL}（0.3m/s））')
    return w


def cmd_run(a):
    start_ui(a, ['投げる'])
    ui_step(0)
    cal = rim.Calib.load(a.calib)
    log_dir, name, ev, link_path = open_log(a, 'run')
    robot = Robot(a, link_path, ev)
    cam = None
    try:
        robot.wait_auto()
        if not robot.calib_ok(cal):
            say(f'座標合わせ（起動 ID {cal.boot}）は、今の機体（{robot.boot}）のものではない。calib をやり直すか、--keep-calib で使う')
            return 1
        robot.use_calib(cal)
        cam = open_cam(a)
        a.floor_bg_path, a.calib_path = gesture.bg_path(a.floor), a.calib
        do_run(a, robot, cam, load_floor(a.floor), cal, ev, a.level, a.reach, a.kpos, a.test_sec, with_gesture=a.gesture)
        if robot.lost:
            ui_result(robot.lost + '。座標合わせ（calib）からやり直す', warn=True)
    finally:
        if cam:
            cam.stop()
        robot.close()
        ev.close()
    end_ui('終わった')
    if a.shutdown and robot.long_pressed.is_set():
        shutdown_pi()
    return 0


SHUTDOWN = 'sudo -n /usr/sbin/shutdown -h now'  # パスワードなしで通るように、autostart/setup.sh が入れる


def shutdown_pi(cmd=SHUTDOWN):
    """Pi を切る。戻り値: 切り始めたか。"""
    say('Pi を切る')
    try:
        r = subprocess.run(shlex.split(cmd), capture_output=True, text=True, timeout=20, stdin=subprocess.DEVNULL)
    except (OSError, subprocess.TimeoutExpired) as e:
        say(f'切れない: {e}')
        return False
    if r.returncode:
        say(f'切れない: {r.stderr.strip()}')
    return r.returncode == 0


def can_shutdown():
    """パスワードなしで切れる設定が入っているか（切らずに見る）。
    「sudo -l コマンド」は、パスワードが要る権限でも通ると答えるので、一覧の NOPASSWD の行で見る。"""
    try:
        r = subprocess.run(['sudo', '-n', '-l'], capture_output=True, text=True, timeout=10, stdin=subprocess.DEVNULL)
        want = ' '.join(shlex.split(SHUTDOWN)[2:])
        return r.returncode == 0 and any(want in x for x in ' '.join(r.stdout.split()).split('NOPASSWD:')[1:])
    except (OSError, subprocess.TimeoutExpired):
        return False


def cmd_replay(a):
    floor = [float(x) for x in a.floor_values.split(',')]
    pr, pf, ph = [float(x) for x in a.place.split(',')]
    cal = rim.Calib.from_place(pr, pf, ph)
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    ev = Events(out / 'events.jsonl')
    robot = Robot(a, out / 'link.csv', ev)
    robot.keep_calib = True
    rows = []
    try:
        robot.wait_auto()
        robot.ask_press('記録を流す')
        time.sleep(0.5)
        for rec in a.recs:
            rec = Path(rec)
            cam = RecCam(rec)
            geom = detect.Geom(floor[:3], floor[3], cam.intr)
            bg = np.percentile(cam.frames[::8], 90, axis=0)  # 記録全体から（動かすときは前の 2 秒から）
            det = detect.Detector(bg, cam.scale, geom, cell=4)
            c = Catcher(robot, cal, geom, det, a.level, a.reach, ev, kpos=a.kpos, fps=cam.fps)
            # 家に戻るまで待つ
            end = time.monotonic() + 5
            while time.monotonic() < end:
                st = robot.link.st
                if st and math.hypot(st.x, st.y) < 10:
                    break
                time.sleep(0.05)
            if not robot.link.armed() and robot.sim:
                robot.link.press_arm()
                time.sleep(0.3)
            robot.statuses = []  # この記録のあいだは全部取っておく
            ev('rec', name=rec.name)
            cam.start()
            wall0 = proto.now_us() - int(cam.now() * 1e6)  # 記録の時刻 0 の、Link の時計（µs）
            while True:
                f = cam.get()
                if f is None:
                    break
                c.step(f[0], f[1], f[2], cam.now())
            time.sleep(0.6)
            for r in c.results:
                if r['L'] is None or r['last'] is None:
                    continue
                t_us = wall0 + r['t_cross'] * 1e6
                sts = robot.statuses
                k = min(range(len(sts)), key=lambda i: abs(sts[i][0] - t_us)) if sts else None
                if k is None:
                    continue
                pos = cal.to_floor((sts[k][1], sts[k][2]))
                miss = float(np.hypot(*(pos - r['L'][:2])))
                home = float(np.hypot(*(c.home_floor - r['L'][:2])))
                rows.append((rec.name, home, miss, r['t_cross'], cam.skipped))
                ev('eval', name=rec.name, miss=miss, home=home, pos=pos, L=r['L'])
                say(f'{rec.name}: 縁を通った所は家から {100 * home:.1f}cm。そのとき機体は {100 * miss:.1f}cm ずれていた'
                    f'（落とした枚 {cam.skipped}）')
            if not c.results:
                say(f'{rec.name}: 缶を見つけなかった')
            # 家へ戻す
            c.state = 'home'
            c.go_home()
            time.sleep(1.5)
    finally:
        robot.close()
        ev.close()
    if rows:
        ms = [r[2] for r in rows]
        hs = [r[1] for r in rows]
        say(f'段 {a.level}・KPOS {a.kpos or "ファームの値"}: {len(rows)} 回、機体のずれ 中央 {100 * np.median(ms):.1f}cm・最大 {100 * max(ms):.1f}cm'
            f'（動かなかったら 中央 {100 * np.median(hs):.1f}cm・最大 {100 * max(hs):.1f}cm）。'
            f'{100 * HIT_M:.0f}cm 以内 {sum(m <= HIT_M for m in ms)} 回、{100 * MISS_M:.0f}cm 以内 {sum(m <= MISS_M for m in ms)} 回')
    return 0


# ---------------- 手で持った物についてくる（follow） ----------------

MIN_PX = 40  # 持った缶は 2m 先でも、半分の画像で縁より上に 90 画素ほど写る。Depth の揺れのかけら（15〜30 画素）を拾わない


def lowest_above(frame, det, geom, scale, near, win, home, reach, rim_h):
    """背景より手前の画素のうち、家から reach の中、いまの目標 near から win 以内（持っている人の体を拾わないように）で、
    縁より 5〜80cm 上にあるもの。そのいちばん低い 15% の真ん中を、持った物の底とする。
    見えているのは手前の面なので、カメラから遠ざかる向きに缶の半径を足す。戻り値: (床の xy, 底の高さ, 画素の数) か None。"""
    f2 = frame[::2, ::2]
    vv, uu = np.nonzero((f2 > 0) & (f2 < det.lim2))
    if len(vv) < 15:
        return None
    z = f2[vv, uu].astype(np.float32) * scale
    u, v = uu * 2.0, vv * 2.0
    if isinstance(geom, FixGeom):
        z = geom.fix(u, v, z)
    P = np.stack([(u - geom.ppx) / geom.fx * z, (v - geom.ppy) / geom.fy * z, z], -1)
    F = (P - geom.foot) @ geom.R.T
    m = (np.hypot(F[:, 0] - home[0], F[:, 1] - home[1]) < reach) & (np.hypot(F[:, 0] - near[0], F[:, 1] - near[1]) < win) & \
        (F[:, 2] > rim_h + 0.05) & (F[:, 2] < rim_h + 0.8)
    if m.sum() < MIN_PX:
        return None
    Fm = F[m]
    low = Fm[:, 2] <= np.percentile(Fm[:, 2], 15)
    c = np.median(Fm[low, :2], axis=0)
    c = c + rim.CAN_R * c / np.linalg.norm(c)
    return c, float(np.median(Fm[low, 2])), int(m.sum())


FOLLOW_GOOD = 12  # ついてくる: 1 秒ごとに見て、ずれが 5cm 以内だった回数がこれだけあれば「もう十分」と出す
FOLLOW_MAX = 40  # そろわなくても、これだけ見たら終わりにする


def do_follow(a, robot, cam, floor, cal, ev, level, reach, test_sec=0.0):
    """手で持った缶の真下へ機体を動かす。「この段を終える」（または test_sec 秒）で、機体を止めて戻る。"""
    link = robot.link
    link.set_phase('follow')
    ui_do('wait', 'ゴミ箱から離れて待つ', '背景を 2 秒取る')
    geom, det, _ = make_session(a, cam.intr, cam.scale, grab(cam, 2.0), floor)
    home = cal.home
    tgt = home.copy()
    link.set_target(K_GOTO, *cal.to_odo(home), level)
    if not robot.start_robot('ついてくるかを見る。押すと機体が始める（家で待つ）'):
        return
    act = ('act', '缶を持って動かす', '缶の上のほうを持ち、ゴミ箱の真上 10〜30cm に出してから、ゆっくり動かす。体はゴミ箱から 60cm 離す。'
                                    '最後に缶を下ろしてゴミ箱に入るかを見る。終わりは画面が知らせる')
    ui_do(*act)
    robot.want_arm = True
    t_end = time.monotonic() + test_sec if test_sec else None
    last_seen = last_print = 0.0
    n_seen = n_good = 0  # 1 秒ごとに見た回数と、ずれが 5cm 以内だった回数
    enough = False
    was_armed, n_none = True, 0
    try:
        while not robot.long_pressed.is_set() and not (t_end and time.monotonic() > t_end) and not robot.lost:
            f = cam.get(1.0)
            n_none = n_none + 1 if f is None else 0
            if n_none >= NO_FRAME:
                raise CamLost('ついてくる段で、画が届かなくなった')
            if f is None:
                continue
            if not robot.calib_ok(cal):  # 機体が起動し直した（robot.lost が立ち、次の周で抜ける）
                link.hold()
                continue
            armed = link.armed()
            if was_armed and not armed:
                st = link.st
                ui_do('press', PRESS, f'機体が止まった（{proto.STOP_JA.get(st.stop, st.stop) if st and st.stop else "?"}）。'
                                                 'まわりを見てから押すと始め直す')
            elif armed and not was_armed:
                ui_do(*act)
            was_armed = armed
            r = lowest_above(f[2], det, geom, cam.scale, tgt, 0.12, home, reach + 0.15, RIM_H)
            now = time.monotonic()
            if r is not None:
                c, h, n = r
                d = c - home
                dist = float(np.hypot(*d))
                if dist > reach:
                    c = home + d * reach / dist
                tgt = tgt + 0.3 * (c - tgt) if now - last_seen < 0.3 else c
                last_seen = now
                odo = cal.to_odo(tgt)
                link.set_target(K_GOTO, odo[0], odo[1], level)
                st = link.st
                if st and now - last_print > 1.0:
                    pos = cal.to_floor((st.x, st.y))
                    off = c - pos
                    msg = f'持った物の底と機体の中心のずれ: r {100 * off[0]:+.1f}・f {100 * off[1]:+.1f}cm（底の高さ {h:.2f}m）'
                    say('  ' + msg + f'・画素 {n}')
                    ui_detail(msg)
                    ev('follow', obj=c, h=h, n=n, robot=pos, odo=(st.x, st.y))
                    last_print = now
                    n_seen, n_good = n_seen + 1, n_good + (float(np.hypot(*off)) <= 0.05)
                    if not enough and (n_good >= FOLLOW_GOOD or n_seen >= FOLLOW_MAX):
                        enough = True
                        ok = n_good >= FOLLOW_GOOD
                        act = ('end', END, ('ついてくるのは十分に見た' if ok else 'ずれが大きいままだが、これ以上は見なくてよい（記録を見る）')
                               + f'（{n_seen} 回見て、ずれ 5cm 以内が {n_good} 回）。次の段へ進む')
                        ui_do(*act)
            elif now - last_seen > 1.0 and now - last_print > 1.0:
                ui_detail('持った物が見えない（ゴミ箱の真上 10〜30cm に出す）')
                last_print = now
    finally:
        robot.want_arm = False
        robot.disarm()
    say('ついてくるのを終えた')


def cmd_follow(a):
    start_ui(a, ['ついてくる'])
    ui_step(0)
    cal = rim.Calib.load(a.calib)
    log_dir, name, ev, link_path = open_log(a, 'follow')
    robot = Robot(a, link_path, ev)
    cam = None
    try:
        robot.wait_auto()
        if not robot.calib_ok(cal):
            say(f'座標合わせ（起動 ID {cal.boot}）は、今の機体（{robot.boot}）のものではない。calib をやり直すか、--keep-calib で使う')
            return 1
        robot.use_calib(cal)
        cam = open_cam(a)
        do_follow(a, robot, cam, load_floor(a.floor), cal, ev, a.level, a.reach)
    finally:
        if cam:
            cam.stop()
        robot.close()
        ev.close()
    end_ui('終わった')
    return 0


# ---------------- 座標合わせ（calib） ----------------

def wait_arrive(link, x, y, sec=15.0, tol=10.0):
    end = time.monotonic() + sec
    still = None
    prev = None
    while time.monotonic() < end:
        st = link.st
        if st is None or not link.armed() or CTL.end.is_set():
            return False
        here = (st.x, st.y)
        if math.hypot(here[0] - x, here[1] - y) < tol and prev is not None and math.hypot(here[0] - prev[0], here[1] - prev[1]) < 1.0:
            still = still or time.monotonic()
            if time.monotonic() - still > 0.5:
                return True
        else:
            still = None
        prev = here
        time.sleep(0.05)
    return False


def where(p):
    if math.hypot(*p) < 1:
        return '初めの所（原点）'
    parts = []
    if abs(p[1]) >= 1:
        parts.append(f'{"前" if p[1] > 0 else "後ろ"} {abs(p[1]):.0f}mm')
    if abs(p[0]) >= 1:
        parts.append(f'{"右" if p[0] > 0 else "左"} {abs(p[0]):.0f}mm')
    return '原点から ' + '・'.join(parts)


def wait_drop(cam, tk, guess, sec, robot, tag):
    """落とした缶が縁の高さを通った所（床の m）を待つ。見込み guess から 35cm より離れたものは捨てる（guess が None なら受ける）。"""
    end = time.monotonic() + sec
    while time.monotonic() < end and not robot.long_pressed.is_set():
        f = cam.get(1.0)
        if f is None:
            continue
        n_done = len(tk.done)
        tk.update(f[0], f[1], f[2])
        if len(tk.done) == n_done:
            continue
        can = tk.done[-1]
        tc, Lc = detect.cross(can['s'], can['t_s'], RIM_H, k=can['k'])
        if Lc is None:
            ui_do('act', '落とし直す', f'缶は見えたが、縁の高さを通る所が出なかった（{tag}）')
            continue
        v = can['s'][3:]
        off = None if guess is None else float(np.hypot(*(np.asarray(Lc[:2]) - guess)))
        say(f'  缶: 縁の高さを通った所 ({Lc[0]:+.3f}, {Lc[1]:.3f})' + ('' if off is None else f'、見込みから {100 * off:.0f}cm') +
            f'、点 {len(can["p"])}、横の速さ {math.hypot(v[0], v[1]):.1f}m/s')
        if off is not None and off > 0.35:
            ui_do('act', '落とし直す', f'見込みから {100 * off:.0f}cm 離れた所を通った（ほかの物を拾った？）。もう一度ゴミ箱の真上から（{tag}）')
            continue
        return np.asarray(Lc[:2], float)
    return None


def do_calib(a, robot, cam, floor, ev, outs, name):
    """座標合わせ。うまくいけば Calib（outs のファイルに書く）、だめなら None。「この段を終える」で途中で終える（2 回あれば、それで合わせる）。"""
    link = robot.link
    link.set_phase('calib')
    pts = [tuple(float(v) for v in p.split(',')) for p in a.points.split(':')]
    home = np.array([float(x) for x in a.home.split(',')]) if a.home else None
    phi_guess = math.radians(a.heading - 90.0)
    got = []  # (オドメトリの位置 mm, 落ちた缶の縁の所, Depth の壁の中心か None, 目印の缶か None)
    # オドメトリの原点を今の所にする（止まっていて始めていないときだけ効く）
    robot.disarm()
    link.hold()
    link.reset_odo()
    end = time.monotonic() + 3
    while time.monotonic() < end and not (link.st.odo_seq == link.odo_seq and abs(link.st.x) < 1 and abs(link.st.y) < 1):
        time.sleep(0.05)
    say(f'オドメトリを 0 にした（原点の番号 {link.st.odo_seq}）')
    est = None
    for i, p in enumerate(pts):
        tag = f'{i + 1}/{len(pts)}'
        if i > 0 or math.hypot(*p) > 1:
            ok = False
            ask = f'機体が{where(p)}へゆっくり動く（{tag}）。押したら機体から離れる'
            while not ok:
                robot.disarm()
                link.hold()
                if not robot.start_robot(ask):
                    break
                link.set_target(K_GOTO, p[0], p[1], 0)
                ui_do('wait', '機体が動いている', f'{where(p)}へ（{tag}）')
                ok = wait_arrive(link, p[0], p[1])
                robot.disarm()  # 着いたら始めたのを解く（人が近づくので）
                link.hold()
                if robot.long_pressed.is_set():
                    break
                ask = f'機体が着く前に止まった（{tag}、{link.describe()}）。まわりを見てから押すと、続きから始める'
            if not ok:
                break
        here = np.array([link.st.x, link.st.y])
        ui_do('wait', '機体から離れて待つ', f'背景を 2 秒取る（{tag}）')
        stack = grab(cam, 2.0)
        geom, det, bg = make_session(a, cam.intr, cam.scale, stack, floor)
        if est is not None:
            guess = est.to_floor(here)
        elif home is not None:
            guess = home + rim.Calib(home, phi_guess).R @ (here / 1000.0)
        else:
            guess = None  # 初めの 1 回: どこに落ちても受ける
        tk = detect.Tracker(geom, det, RIM_H, guess if guess is not None else DEFAULT_BIN, getattr(cam, 'fps', 60))
        tk.SEL_V = 1.0  # 落とした缶は、投げた缶より遅い
        if guess is None:
            tk.REACH = 3.0
        else:
            tk.REACH = 0.35  # 見込みから離れた物（そばに立つ人の腕など）を缶と決めない。決めると、そのあいだに落とした本物を見落とす
        ui_do('act', '缶を落とす', f'ゴミ箱の真上、縁から 80〜100cm 上で、底が真ん中に来るように持って手を開く（{tag}）。缶はゴミ箱から出してよい')
        L = wait_drop(cam, tk, guess, a.drop_wait, robot, tag)
        if L is None:
            if not robot.long_pressed.is_set():
                ui_result(f'{tag}: 缶が見つからなかった（{a.drop_wait:.0f} 秒待った）', warn=True)
            break
        bc = rim.bin_center(bg, geom, cam.scale, L, RIM_H)  # Depth の壁の中心（落とした所のまわりを探す）
        mk = rim.marker_center(bg, geom, cam.scale, L, RIM_H) if a.marker else None
        got.append((here, L, None if bc['c'] is None else bc['c'], mk['c'][:2] if mk else None))
        ev('calib_point', odo=here, drop=L, wall=bc['c'], wall_ok=bc['ok'], wall_n=bc['n_in'], marker=mk['c'] if mk else None)
        wall = '壁は出せなかった' if bc['c'] is None else \
            f'Depth の壁の中心とは {100 * np.hypot(*(bc["c"] - L)):.1f}cm 違う（当てはまった点 {bc["n_in"]}、{"使えそう" if bc["ok"] else "使えなさそう"}）'
        ui_result(f'座標合わせ {tag}: 受け付けた（缶 ({L[0]:+.3f}, {L[1]:.3f})。{wall}）')
        est, _ = rim.fit_se2(np.array([g[0] for g in got]), np.array([g[1] for g in got]), None if len(got) >= 2 else phi_guess)
    if len(got) < 2:
        ui_result(f'座標合わせ: 落とした缶が {len(got)} 回で、合わせられない（2 回以上要る）', warn=True)
        return None
    cal, res = rim.fit_se2(np.array([g[0] for g in got]), np.array([g[1] for g in got]))
    cal.boot, cal.odo_seq = robot.boot, link.st.odo_seq
    cal.note = f'落とした缶 {len(got)} 回（{name}）'
    for o in outs:
        cal.save(o, dict(points=[dict(odo=g[0].tolist(), drop=g[1].tolist(), wall=None if g[2] is None else list(g[2]),
                                      marker=None if g[3] is None else list(g[3])) for g in got], residual_m=res.tolist()))
    ev('calib', c0=cal.c0, phi=cal.phi, heading=cal.heading_deg(), residual=res, n=len(got))
    ui_result(f'座標合わせ: 原点は床の ({cal.c0[0]:+.3f}, {cal.c0[1]:.3f})、機体の前は r 軸から {cal.heading_deg():.0f}°、'
              f'当てはめの残り {", ".join(f"{100 * x:.1f}" for x in res)}cm', warn=bool(max(res) > 0.05))
    for i in range(len(got)):  # 同じ点に 2 回来たら、落とした所の違い（落とすずれ + オドメトリの戻りのずれ）を出す
        for j in range(i + 1, len(got)):
            if np.hypot(*(got[i][0] - got[j][0])) < 20:
                dd = float(np.hypot(*(got[i][1] - got[j][1])))
                msg = f'同じ所（{i + 1} 回目と {j + 1} 回目）: 落とした缶が {100 * dd:.1f}cm 違う（落とすずれ + オドメトリの戻り）'
                if got[i][2] is not None and got[j][2] is not None:
                    msg += f'、Depth の壁の中心は {100 * np.hypot(*(np.asarray(got[i][2][:2]) - np.asarray(got[j][2][:2]))):.1f}cm 違う'
                ui_result(msg, warn=dd > 0.05)
                ev('calib_repeat', i=i, j=j, drop_cm=100 * dd)
    walls = [(g[0], g[2]) for g in got if g[2] is not None]
    if len(walls) >= 2:
        cw, rw = rim.fit_se2(np.array([w[0] for w in walls]), np.array([w[1] for w in walls]))
        dd = np.hypot(*(cw.c0 - cal.c0))
        ui_result(f'比べ: Depth の壁で合わせると、原点が落とした缶と {100 * dd:.1f}cm、前の向きが {cw.heading_deg() - cal.heading_deg():+.1f}° 違う'
                  f'（壁の残り {", ".join(f"{100 * x:.1f}" for x in rw)}cm）')
    if np.hypot(*got[-1][0]) > 20:  # 最後の点が原点でなければ戻る
        link.hold()
        if robot.start_robot('機体が原点へ戻る', 300):
            link.set_target(K_GOTO, 0, 0, 0)
            ui_do('wait', '機体が動いている', '原点へ')
            wait_arrive(link, 0, 0)
            robot.disarm()
            link.hold()
    return cal


DQ_USUAL = (0.045, -0.043, 0.010)  # このカメラの Depth の距離のずれ（座標合わせ 17 回の真ん中）。前に求めた物が残っていないときに使う
IR_EXTRA = [(0.0, 300.0), (220.0, 0.0), (-220.0, 0.0), (0.0, -220.0)]  # いつもの所へほとんど行けないときに、代わりに試す所（mm。右,前）


def depth_floor(z, intr, dq, k=5, iters=1500):
    """1 枚の Depth（m）から、距離のずれ dq を直した床 (n, d)。k 回当てはめた真ん中。床が見えなければ NoFloor。"""
    H, W = z.shape
    z = np.where(z > 0, 1 / np.maximum(1 / np.maximum(z, 0.05) - rim.inv_shift(dq, *np.meshgrid(np.arange(W), np.arange(H))), 0.05), 0)
    q = np.median([np.append(*fit_floor(z, intr, np.random.default_rng(i), iters)[:2]) for i in range(k)], axis=0)
    return q[:3] / np.linalg.norm(q[:3]), float(q[3])


class Way:
    """座標合わせで、次の所へぶつからずに行けて、着いた所が画に写るか。止まって撮った画（Depth と赤外線）だけから見る。
    機体がどこにいるかがまだ分からなければ（人に隠れているなど）、行けるとみる。"""

    def __init__(self, intr, scale, dq):
        self.intr, self.scale, self.dq, self.cal, self.turned, self.S = intr, scale, dq, None, False, None

    def see(self, shots):
        """撮るたびに呼ぶ。shots: (オドメトリの位置 mm, 赤外線の画, Depth m, ...)。"""
        z = shots[-1][2]
        if not self.turned:  # 初めの 1 か所では向きが分からない。2 か所目が撮れたら、向きも入れて出し直す
            try:
                n, d = depth_floor(z, self.intr, self.dq, 3, 400)
                r = rim.few_fit([s[1] for s in shots], [s[0] for s in shots], self.intr, n, d, detect.Geom, RIM_H)
            except NoFloor:
                r = None
            if r is not None:
                self.cal, self.turned, self.geom = r['cal'], r['turned'], FixGeom(n, d, self.intr, self.dq)
        if self.cal is None:
            return
        at = self.cal.to_floor(shots[-1][0])
        pp = gesture.People(self.geom, self.scale, z.shape, z / self.scale, gesture.STRIDE)
        S = pp.static
        self.S = S[~free.shadow(S, pp.static_h, at, -float((self.geom.R @ self.geom.foot)[2])) & (np.hypot(*(S - at).T) > free.KEEP)]

    def ok(self, a, b):
        """オドメトリの a から b（mm）へ、まっすぐ行けるか。"""
        if self.S is None:
            return True
        p, q = self.cal.to_floor(a), self.cal.to_floor(b)
        L = float(np.hypot(*(q - p)))
        ring = [(q[0] + place.ROBOT_R * math.cos(t), q[1] + place.ROBOT_R * math.sin(t), h) for t in np.arange(0, 2 * math.pi, math.pi / 4) for h in (0.0, RIM_H)]
        if not place.in_view(ring, self.geom, self.intr, -15):  # 向きと床の見込みのずれのぶん、画の外へ 15 画素までは行ってみる
            return False
        return L < 0.05 or free.along(self.S, p, (q - p) / L, keep=0.0) >= L


def go_spot(link, x, y, sec=15.0):
    """(x, y)（mm）へ着いて止まるのを待つ。戻り値: 'ok'、'stuck'（始めたままなのに進まない = 何かに当たった）、'off'（機体が止まった・止めた）。"""
    t0, at, since = time.monotonic(), None, 0.0
    while True:
        st, now = link.st, time.monotonic()
        if st is None or not link.armed() or CTL.end.is_set():
            return 'off'
        if at is None or math.hypot(st.x - at[0], st.y - at[1]) > 3.0:
            at, since = (st.x, st.y), now
        left = math.hypot(st.x - x, st.y - y)
        if left < 10 and now - since > 0.5:
            return 'ok'
        if now - t0 > 2.5 and now - since > 1.5 or now - t0 > sec:
            return 'ok' if left < 40 and now - since > 0.5 else 'stuck'  # 撮るときの位置はオドメトリの値を使うので、少し手前で止まっていてもよい
        time.sleep(0.05)


def do_ircalib(a, robot, floor_path, ev, outs, name):
    """缶を落とさない座標合わせ。「始める・次へ」1 回で機体が数か所をまわり、止まるたびに赤外線の画でゴミ箱の輪郭を撮る。
    機体が動いた距離とゴミ箱の大きさから、カメラの高さ・傾き、座標合わせ、Depth の距離のずれ（dq）をまとめて求める。
    狭くて行けない所・着けなかった所は飛ばす。撮れた所が少ない、または何枚も人に隠れて合わないときは、見えた所だけから粗く求める（rim.few_fit。
    戻り値の rough に、その説明が入る）。うまくいけば floor_path の床と dq を書き換え、Calib を返す。だめなら None（床はそのまま）。"""
    link = robot.link
    link.set_phase('ircalib')
    pts = [tuple(float(v) for v in p.split(',')) for p in a.ir_points.split(':')]
    robot.disarm()
    link.hold()
    link.reset_odo()
    end = time.monotonic() + 3
    while time.monotonic() < end and not (link.st.odo_seq == link.odo_seq and abs(link.st.x) < 1 and abs(link.st.y) < 1):
        time.sleep(0.05)
    say(f'オドメトリを 0 にした（原点の番号 {link.st.odo_seq}）')
    ui_do('wait', '準備中', 'カメラを開いている')
    cam = FakeIr(a.fake_ir, link, getattr(a, 'fake_room', None)) if getattr(a, 'fake_ir', None) else open_retry(IrCam)
    cam.lit_exp = getattr(a, 'exposure', 2000)
    dq = last_dq(floor_path)
    dq = dq if any(dq) else getattr(cam, 'DQ', DQ_USUAL)
    shots = []  # (オドメトリの位置 mm, 赤外線の画, Depth m, 投げる段と同じ撮り方の赤外線の画)
    skipped, trail, way = [], [], Way(cam.intr, cam.scale, dq)
    boot = robot.boot
    robot.split_hit = ''
    ask = '押すと、機体がゆっくり動いて、何か所かで止まって戻る（1 分ほど）。狭くて行けない所は飛ばす。押したらカメラの後ろへ行き、終わるまで待つ'

    def here():
        return np.array([link.st.x, link.st.y])

    def spots():
        """別々の所で撮った shots の番号。"""
        return [i for i in range(len(shots)) if all(math.hypot(*(shots[i][0] - shots[j][0])) > 50 for j in range(i))]

    def course():
        yield from pts[:-1]
        for q in IR_EXTRA:
            if len(spots()) >= 3:
                break
            if all(math.hypot(*(np.array(q) - shots[i][0])) > 200 for i in spots()):
                yield q
        if math.hypot(*(here() - pts[-1])) > 50 or not shots:
            yield pts[-1]

    def move(p, tag):
        """p へ動く。戻り値: go_spot と同じ。もう続けられなければ None。"""
        nonlocal ask
        if not link.armed():
            link.hold()
            if not robot.start_robot(ask):
                return None
        ui_do('wait', '機体から離れて待つ', f'{where(p)}で撮る（{tag}）')
        link.set_target(K_GOTO, p[0], p[1], 0)
        r = go_spot(link, p[0], p[1])
        if robot.split_hit:  # 位置がずれたので、回り続けても合わない（2026-12-28、輪2）
            ev('ircalib_split', wheel=robot.split_hit, at=len(shots))
            ui_result(f'座標合わせの途中で、{robot.split_hit}のエンコーダの信号が途切れた（{tag}）', warn=True)
            return None
        if r == 'off':
            if robot.long_pressed.is_set() or robot.boot != boot:
                ui_result(f'{tag}: 途中でやめた（{link.describe()}）', warn=True)
                return None
            ask = f'機体が着く前に止まった（{tag}、{link.describe()}）。まわりを見てから押すと、そこは飛ばして続ける'
            robot.disarm()
        elif r == 'stuck':
            link.set_target(K_GOTO, *here(), 0)  # 押し続けない
        return r

    try:
        for k, p in enumerate(course()):
            tag, last = f'{min(k + 1, len(pts))}/{len(pts)}', p == pts[-1] and k > 0
            path = [p]
            if shots and not way.ok(here(), p):
                via = [q for q in trail[::-1] if way.ok(here(), q) and way.ok(q, p)]
                if via or last:
                    path = [via[0], p] if via else trail[::-1] + [p]  # まっすぐ行けなければ、通った所を回って行く
                else:
                    skipped.append((p, 'way'))
                    say(f'{where(p)}へは、壁や物があるか、画に写らないので行かない')
                    continue
            for q in path:
                r = move(q, tag)
                if r != 'ok':
                    break
            if r is None:
                return None
            if r != 'ok':
                skipped.append((p, r))
                ui_result(f'{where(p)}に着けなかったので、飛ばす', warn=True)
                if r == 'stuck' and trail and move(trail[-1], tag) is None:  # 当たった物から離れる
                    return None
                continue
            trail.append(p)
            link.led = proto.LED_DARK  # 撮るあいだは LED を消す（点滅が画に写って、合ったり外れたりした。2026-12-30）
            time.sleep(0.3)
            shots.append((here(), *cam.shot()))
            link.led = proto.LED_PREP
            way.see(shots)
    finally:
        link.led = proto.LED_PREP
        robot.disarm()  # 途中でやめたときも、カメラが抜けたときも、機体を止める
        link.hold()
        cam.stop()
    if not shots:
        ui_result('座標合わせ（赤外線）: 1 か所も撮れなかった', warn=True)
        return None
    ui_do('wait', '計算している', '10 秒ほど。機体は止まっている')
    odo, uniq = np.array([s[0] for s in shots]), spots()
    depth = np.median(np.array([shots[i][2] for i in uniq]), axis=0)
    shot_path = Path(outs[-1]).with_name(f'{name}-ir.npz')
    if shot_path.exists():  # 前の回（合わなかった回）の画も残す。理由をあとから調べられるように
        shot_path.replace(next(q for q in (shot_path.with_name(f'{name}-ir-{k}.npz') for k in range(1, 1000)) if not q.exists()))
    np.savez_compressed(shot_path, odo=odo, ir=np.array([s[1] for s in shots]).round().astype(np.uint8),
                        depth_mm=(depth * 1000).astype(np.uint16), intr=json.dumps(cam.intr),
                        lit=np.array([s[3] for s in shots]).round().astype(np.uint8))
    floor, t0 = load_floor(floor_path), time.monotonic()
    ev('ircalib_shots', odo=odo, skipped=[dict(at=p, why=w) for p, w in skipped])

    def full():
        """4 か所以上: カメラの高さ・傾きまで、まとめて求める。だめなら None。"""
        bright = rim.bright_view([shots[i][1] for i in uniq])
        r = rim.pose_fit_drop([rim.dark_mask(s[1], bright) for s in shots], odo, cam.intr, floor[:3], floor[3], detect.Geom, RIM_H,
                              retry=lambda: ui_do('wait', '計算し直している', '合わない所が 1 か所ありそうなので、外して計算し直す。1 分ほど。機体は止まっている'))
        if r is None:
            ui_result('座標合わせ（赤外線）: ゴミ箱の輪郭を合わせられなかった', warn=True)
            return None
        cal = r['cal']
        fx = rim.depth_fix(depth, r['n'], r['d'], cam.intr)
        ev('ircalib', c0=cal.c0, phi=cal.phi, scale=cal.scale, scale_sd=r['scale_sd'], grow=r['grow'], n=r['n'], d=r['d'], iou=r['iou'], px=r['px'], drop=r['drop'], fix=fx, odo=odo,
           floor_depth=floor, sec=time.monotonic() - t0)
        ui_result(f'カメラ: 高さ {r["d"]:.3f}m・下向き {r["tilt"]:.1f}°・傾き {r["roll"]:.1f}°（Depth の床では {floor_desc(np.array(floor[:3]), floor[3])}）。機体は、オドメトリの {cal.scale:.3f} 倍動いていた')
        if fx:
            ui_result('Depth の距離 ÷ 本当の距離（床の 5・50・95%）: 直す前 ' + '・'.join(f'{x:.3f}' for x in fx['before']) +
                      '、直したあと ' + '・'.join(f'{x:.3f}' for x in fx['after']))
        bad = not rim.pose_ok(r) or fx is None or abs(fx['after'][1] - 1) > 0.02 or max(abs(fx['after'][k] - 1) for k in (0, 2)) > 0.06
        ui_result(f'座標合わせ（赤外線）: 原点は床の ({cal.c0[0]:+.3f}, {cal.c0[1]:.3f})、機体の前は r 軸から {cal.heading_deg():.0f}°、'
                  f'輪郭のずれ {", ".join(f"{math.hypot(*x):.1f}" for x in r["px"])} 画素、重なり {", ".join(f"{x:.2f}" for x in r["iou"])}'
                  + (f'（合わなかった {r["drop"] + 1} か所目は外した）' if r['drop'] is not None else '')
                  + ('。合い方が悪いので使わない' if bad else ''), warn=bad)
        return None if bad else dict(r, dq=fx['dq'], rough='')

    def few():
        """見えた所だけから、粗く求める。カメラの高さ・傾きは Depth の床、距離のずれは前に求めた物を使う。だめなら None。"""
        ui_do('wait', '計算し直している', '見えた所だけで計算する。機体は止まっている')
        try:
            r = rim.few_fit([s[1] for s in shots], odo, cam.intr, *depth_floor(depth, cam.intr, dq), detect.Geom, RIM_H)
        except NoFloor:
            r = None
        if r is None:
            dark = getattr(cam, 'level', 99) < 12
            ui_result('座標合わせ（赤外線）: 見えた所だけでも、ゴミ箱を見つけられなかった' + ('。部屋が暗すぎる。明かりをつける' if dark else ''), warn=True)
            return None
        cal, k = r['cal'], len({min(j for j in uniq if math.hypot(*(odo[i] - odo[j])) <= 50) for i in r['used']})
        ev('ircalib', rough=True, c0=cal.c0, phi=cal.phi, scale=cal.scale, n=r['n'], d=r['d'], iou=r['iou'], px=r['px'], used=r['used'], gap=r['gap'], turned=r['turned'], dq=dq,
           odo=odo, floor_depth=floor, sec=time.monotonic() - t0)
        ui_result(f'粗い座標合わせ（赤外線、{k} か所）: 原点は床の ({cal.c0[0]:+.3f}, {cal.c0[1]:.3f})、機体の前は r 軸から {cal.heading_deg():.0f}°'
                  + ('' if r['turned'] else '（動けなかったので、カメラからまっすぐ遠ざかる向きとみた）')
                  + f'、場所どうしの違い {1000 * r["gap"]:.0f}mm、重なり {", ".join(f"{x:.2f}" for x in r["iou"])}', warn=True)
        return dict(r, dq=list(map(float, dq)), rough=f'ゴミ箱が見えたのが {k} か所だけなので' if k < 4 else f'{k} か所で見えたが、合い方が少し悪い（機体が滑ったか、人が重なった）ので')

    r = (full() if len(uniq) >= 4 else None) or few()
    if r is None:
        return None
    cal = r['cal']
    cal.rough, cal.boot, cal.odo_seq = r['rough'], robot.boot, link.st.odo_seq
    cal.note = f'赤外線の輪郭 {len(shots)} か所（{name}）' + ('、粗い' if r['rough'] else '')
    np.savez_compressed(spot_path(outs[0]), bright=rim.view_of([shots[i][1] for i in uniq], odo[uniq]).astype(np.float16), gain=float(getattr(cam, 'gain', None) or 16),
                        lit=rim.view_of([shots[i][3] for i in uniq], odo[uniq]).astype(np.float16))  # 投げる段の測り直し（spot.py）
    if isinstance(cam, FakeIr):
        a.fake_truth = spot.Slipper(cam.cal, a.fake_slip, odo=(link.st.x, link.st.y))
    fl = json.loads(Path(floor_path).read_text(encoding='utf-8'))
    fl.update(n=list(map(float, r['n'])), d=float(r['d']), dq=r['dq'], floor_by_depth=list(map(float, floor[:4])))
    fl.pop('depth_ratio', None)
    Path(floor_path).write_text(json.dumps(fl, indent=1), encoding='utf-8')
    bgp = gesture.bg_path(floor_path)
    if bgp.exists() and len(uniq) > 1:  # 床を測ったときに写っていた人や椅子を、背景から消す
        bg, part = gesture.deepen(np.load(bgp), [np.clip(shots[i][2] / cam.scale, 0, 65535).astype(np.uint16) for i in uniq],
                                  FixGeom(r['n'], r['d'], cam.intr, r['dq']), cam.scale, cal.home)
        np.save(bgp, bg)
        say(f'背景: 床を測ったときより奥が見えた所を直した（画の {100 * part:.1f}%）')
    for o in outs:
        cal.save(o, dict(points=[dict(odo=x.tolist()) for x in odo], px=[math.hypot(*x) for x in r['px']], iou=r['iou'], dq=r['dq'], rough=r['rough']))
    return cal


def cmd_calib(a):
    start_ui(a, ['座標合わせ'])
    ui_step(0)
    floor = load_floor(a.floor)
    log_dir, name, ev, link_path = open_log(a, 'calib')
    robot = Robot(a, link_path, ev)
    cam = None
    try:
        robot.wait_auto()
        cam = open_cam(a)
        cal = do_calib(a, robot, cam, floor, ev, [a.out], name)
    finally:
        if cam:
            cam.stop()
        robot.close()
        ev.close()
    end_ui('終わった' if cal else '座標合わせができなかった')
    if cal:
        say(f'書いた: {a.out}')
    return 0 if cal else 1


# ---------------- ひと続き（session） ----------------

STEP_JA = dict(place='置く', robot='機体を待つ', floor='床を測る', calib='座標合わせ', follow='ついてくる', run='投げる', gesture='呼ぶ・離れて')
OLD_IR_POINTS = '0,0:-280,-200:-280,250:280,250:280,-200:0,0'
PLANS = {  # 段の並びと、そのときの既定（コマンドで渡したものが先）
    'basic': (['robot', 'floor', 'calib', 'follow', 'run'],
              dict(calib_by='drop', ir_points=OLD_IR_POINTS, level=1, reach=0.6, n_throws=5)),
    'day3': (['place', 'robot', 'floor', 'calib', 'run', 'gesture'],
             dict(calib_by='ir', ir_points=place.CALIB_POINTS, level=3, reach=0.95, goal='14,7', look='~/trashbox/look')),
    'demo': (['place', 'robot', 'floor', 'calib', 'run'],
             dict(calib_by='ir', ir_points=place.CALIB_POINTS, level=3, reach=0.95, gesture=True)),
}


def do_place(a, floor_path):
    """置く段: カメラの画に、ゴミ箱を置いてよい所を緑で重ねて出す（place.py）。「始める・次へ」で次へ、「この段を終える」なら Quit。"""
    ui_do('wait', '準備中', 'カメラを開いている')
    fake = getattr(a, 'fake_seq', None) or getattr(a, 'fake_cam', None) or getattr(a, 'fake_person', None)
    cam = open_retry(lambda: FakePeek(open_cam(a)) if fake else IrCam(None))
    dq = last_dq(floor_path)  # Depth の距離のずれはカメラの癖なので、前に求めたものを使う
    H, W = cam.intr['height'], cam.intr['width']
    shift = rim.inv_shift(dq, *np.meshgrid(np.arange(W), np.arange(H)))
    pic, rng = {}, np.random.default_rng(0)
    if UI_:
        UI_.image(place.CAPTION, lambda: pic.get('jpg'))
    CTL.next.clear()
    geom, cells, bad, bad_n = None, [], [], 0
    zs, blocked = deque(maxlen=5), False  # 物を見る画（続けた 5 枚の真ん中）、空いた床が無いか
    fits, shown = deque(maxlen=5), None  # 1 枚ごとの床は高さで ±7cm・向きで ±2° 揺れる（2026-12-28、Pi）ので、続けた 5 回の真ん中を使う
    t_fit = t_pic = 0.0
    t0 = time.monotonic()
    auto = a.port.startswith('socket://') and not a.manual
    try:
        while not CTL.next.is_set() and not (auto and time.monotonic() - t0 > 2.0):
            if CTL.end.is_set():
                raise Quit('置く段で終えた')
            ir, depth = cam.peek()
            now = time.monotonic()
            if now - t_fit > 1.0:
                t_fit = now
                try:
                    z = depth * cam.scale
                    z = np.where(z > 0, 1 / np.maximum(1 / np.maximum(z, 0.05) - shift, 0.05), 0)
                    n, d, _ = fit_floor(z, cam.intr, rng, iters=200)
                    fits.append((*n, d))
                    *n, d = np.median(np.array(fits), axis=0)
                    n, d = np.array(n) / np.linalg.norm(n), float(d)
                    geom = detect.Geom(n, d, cam.intr)
                    tilt, roll = place.tilt_roll(n)
                    seen = place.zone(geom, cam.intr, a.ir_points)
                    now_bad, desc = place.advice(tilt, roll, d, seen), place.describe(tilt, roll, d)
                    zs.append(z[::2, ::2].astype(np.float32))
                    cells = place.clear(seen, np.median(np.array(zs), axis=0), geom, cam.intr, a.ir_points)
                    blocked = bool(seen) and not cells
                except NoFloor:
                    fits.clear()
                    geom, cells, now_bad, desc = None, [], ['床が見えない。床が画の下半分に広く写るように、カメラの向きを直す（前に人や物があれば、どける）'], ''
                    zs.clear()
                bad_n = bad_n + 1 if bool(now_bad) != bool(bad) else 0
                if bad_n >= 2 or bad_n == 0:  # 良い・悪いが変わるのは、2 回続いてから（1 回の見誤りで指示を行き来させない）
                    bad, bad_n = now_bad, 0
                if bad:
                    do, detail = 'カメラの向きを直す', '。'.join(bad) + (f'（{desc}）' if desc else '')
                elif blocked:
                    do, detail = '物の無い床にゴミ箱を置く', f'緑を出せるほど空いた床が見つからない。椅子や人をどけると緑が出る。どけなくても、ゴミ箱が画に全部写る、物の無い所に置いて{PRESS}（{desc}）'
                else:
                    do, detail = '緑の所にゴミ箱を置く', f'底の車輪が 3 つとも緑に入ったら{PRESS}（{desc}）。機体の電源はまだ入れなくてよい。狭くて緑に置けなければ、ゴミ箱が画に全部写る所でよい（壁や物の手前では、機体が自分で止まる）'
                if do != shown:
                    ui_do('press', do, detail)
                    shown = do
                elif UI_:
                    UI_.detail(detail)  # 数字だけが変わったときは、記録（ログ）に書かない
            if now - t_pic > 0.4:
                t_pic = now
                pic['jpg'] = place.draw(ir, geom, cells)
    finally:
        if UI_:
            UI_.image('')
        cam.stop()
    say('置いた: ' + (place.describe(*place.tilt_roll(geom.n), -float(geom.foot @ geom.n)) if geom is not None else '床が見えないまま')
        + f'、置いてよい所 {len(cells)}')


class Session:
    """段を順に進める。途中で機体の位置やカメラを見失っても、終わらずに、その場でやり直せる所へ戻る（そばに直せる人がいなくても続けられるように）。"""

    def __init__(self, a, keys):
        self.a, self.keys = a, keys
        self.d, self.demo = Path(os.path.expanduser(a.dir)), a.plan == 'demo'
        if self.demo:  # 記録で SD カードをいっぱいにしない
            self.d, a.log_dir, why = keep.places(self.d, os.path.expanduser(a.log_dir))
            if why:
                proto.Later.CAP = 5e6
                ui_result(why, warn=True)
        self.d.mkdir(parents=True, exist_ok=True)
        self.floor_path, self.calib_path = (self.d / f'{x}.json' for x in ('floor', 'calib'))
        a.calib_path = self.calib_path
        self.log_dir, self.name, self.ev, link_path = open_log(a, 'session')
        CTL.ev = self.ev
        self.cam = self.cal = self.floor = None
        self.done = set()  # 1 回だけの段（ついてくる）で、済んだもの
        self.kpos = a.kpos
        self.ev('session', plan=a.plan, from_step=a.from_step, level=a.level, reach=a.reach, kpos=self.kpos)
        ui_do('wait', '準備中', '中継役を探している')
        self.robot = None
        self.link_path = link_path

    # ---- 段 ----
    def step_place(self):
        self.close_cam()
        do_place(self.a, self.floor_path)

    def step_robot(self):
        if not wait_robot(self.robot):
            raise Quit('機体を待っているあいだに終えた')

    def step_floor(self):
        r = self.robot
        self.cal = r.cal = None  # カメラか機体を置き直したかもしれない
        self.open_cam()
        if not r.wait_short('床を測る。押したら 5 秒以内にカメラの後ろ（写らない所）へ行く。ほかの人や椅子は写っていてもよい（ゴミ箱の前だけあける）'):
            raise Quit('床を測る前に終えた')
        for k in range(5, 0, -1):
            ui_do('wait', 'カメラの後ろで待つ', f'あと {k} 秒で床を測り始める')
            time.sleep(1.0)
        ui_do('wait', '動かずに待つ', f'床を {self.a.floor_sec:.0f} 秒測っている')
        try:
            n, dd, bgf = measure_floor(self.cam, self.a.floor_sec)
        except NoFloor:
            ui_result('床が見えない。カメラの向きを直す', warn=True)
            return 'place' if 'place' in self.keys else 'floor'
        save_floor(self.floor_path, n, dd, self.cam)
        np.save(gesture.bg_path(self.floor_path), bgf)  # 人のいない背景（ジェスチャーが使う）
        save_floor(self.log_dir / f'{self.name}-floor.json', n, dd, self.cam)
        self.ev('floor', n=n, d=dd)
        ui_result(f'床: {floor_desc(n, dd)}')
        for b in floor_check(n, dd, self.cam.intr):
            ui_result('床: ' + b, warn=True)

    def step_calib(self):
        a, r = self.a, self.robot
        self.cal = r.cal = None
        if not self.floor_path.exists():
            return 'floor'
        outs = [self.calib_path, self.log_dir / f'{self.name}-calib.json']
        while True:
            floor = load_floor(self.floor_path)
            try:
                if a.calib_by == 'ir':
                    self.close_cam()  # 赤外線の画も出す形で開き直す
                    cal = do_ircalib(a, r, self.floor_path, self.ev, outs, self.name)
                else:
                    self.open_cam()
                    cal = do_calib(a, r, self.cam, floor, self.ev, outs, self.name)
            except (RuntimeError, CamLost) as e:
                self.close_cam()
                ui_result(f'座標合わせの途中で、カメラの画が届かなくなった（{e}）', warn=True)
                cal = None
            if cal is not None and (not getattr(cal, 'rough', '') or self.use_rough(cal)):
                break
            if cal is not None:
                continue
            if CTL.end.is_set():
                raise Quit('座標合わせの途中で終えた')
            r.disarm()
            back = a.calib_by == 'ir' and not r.split_hit and math.hypot(r.link.st.x, r.link.st.y) < 30  # 6 か所をまわり終えて、始めの所に戻っている
            if not r.wait_short((f'{r.split_hit}のエンコーダの信号が途切れて、座標合わせができなかった。' if r.split_hit else
                                 '座標合わせができなかった。機体は始めの所に戻っている。カメラからゴミ箱が見えるように、あいだの人や物をどけて押すと、もう一度' if back else
                                 '座標合わせができなかった。カメラからゴミ箱が見えるか（あいだに人や物がないか）を見る。') +
                                ('' if back else 'ゴミ箱を手で始めの所へ戻し、前をカメラから遠ざかる向きにしてから押すと、もう一度')):
                raise Quit('座標合わせができないまま終えた')
        self.cal, self.floor = cal, load_floor(self.floor_path)
        r.use_calib(cal)

    def use_rough(self, cal):
        """粗い座標合わせのとき: このまま進むか、もう一度か。戻り値: 進むなら True。"""
        if UI_:
            UI_.labels('このまま進む', 'やり直す')
        try:
            go = self.robot.wait_short(f'{cal.rough}、粗く合わせた。遠くへ投げたときに、少し外れやすい。よければ「このまま進む」（Enter ／ BOOT を短く）。'
                                       'ゴミ箱の前をあけてやり直すなら「やり直す」（E を 1 秒 ／ BOOT を 3 秒）', '粗い座標合わせができた')
        finally:
            if UI_:
                UI_.labels()
        CTL.end.clear()
        self.ev('rough', go=go)
        return go

    def ready(self):
        """投げる・ついてくる に要る床と座標合わせ。足りなければ、戻る段の名前。"""
        r = self.robot
        if self.cal is None:
            if not self.floor_path.exists():
                return 'floor'
            if not self.calib_path.exists():
                return 'calib'
            self.cal, self.floor = rim.Calib.load(self.calib_path), load_floor(self.floor_path)
            say(f'座標合わせ: {self.calib_path} を使う（{self.cal.note}）')
        if not r.calib_ok(self.cal):
            ui_result('残っている座標合わせは、今の機体の電源を入れる前のもの。やり直す')
            self.cal = None
            return 'calib'
        if r.cal is not self.cal:
            r.use_calib(self.cal)
        self.open_cam()

    def step_follow(self):
        a = self.a
        if 'follow' in self.done or a.no_follow:
            return None
        go = self.ready()
        if go:
            return go
        do_follow(a, self.robot, self.cam, self.floor, self.cal, self.ev, a.follow_level, a.follow_reach, a.test_step_sec)
        return self.lost('follow')

    def step_run(self):
        go = self.ready()
        if go:
            return go
        a = self.a
        a.floor_bg_path = gesture.bg_path(self.floor_path)
        do_run(a, self.robot, self.cam, self.floor, self.cal, self.ev, a.level, a.reach, self.kpos, a.test_step_sec,
               score=Score(*(int(x) for x in a.goal.split(','))) if a.goal else None, with_gesture=a.gesture)
        return self.lost('run')

    def step_gesture(self):
        go = self.ready()
        if go:
            return go
        a = self.a
        a.floor_bg_path = gesture.bg_path(self.floor_path)
        save, a.save_throws, a.look = (a.save_throws, a.look), None, None
        try:  # 缶を追う速さは段 0（前の床の日と同じ。人のそばで急に動かないように）
            do_run(a, self.robot, self.cam, self.floor, self.cal, self.ev, 0, a.reach, 0, a.test_step_sec, goals=GestureGoals(), with_gesture=True)
        finally:
            a.save_throws, a.look = save
        return self.lost('gesture')

    def lost(self, key):
        """機体の位置が分からなくなって段を抜けたとき: 手で家へ戻してもらい、座標合わせからやり直す。そうでなければ、この段は済み。"""
        r = self.robot
        if not r.lost:
            self.done.add(key)
            return None
        if CTL.end.is_set():
            raise Quit(f'{r.lost}ところで終えた')
        why, self.cal, r.cal = r.lost, None, None
        ui_result(why + '。座標合わせからやり直す', warn=True)
        if not wait_robot(r) or not r.wait_short(f'{why}。機体は止まっている。ゴミ箱を手で、始めに置いた所へ前向きに戻してから押すと、座標合わせからやり直す'):
            raise Quit(f'{why}ところで終えた')
        return 'calib'

    # ---- 進める ----
    def open_cam(self):
        if self.cam is None:
            self.cam = open_retry(lambda: open_cam(self.a))

    def close_cam(self):
        if self.cam is not None:
            self.cam.stop()
            self.cam = None

    def go(self, start):
        """start の段から終わりまで。途中の段から始めるときも、機体は待つ。"""
        if self.robot is None:
            self.robot = Robot(self.a, self.link_path, self.ev, retry=True)
        todo = self.keys[self.keys.index(start):]
        self.done |= {k for k in ('follow',) if k in self.keys and k not in todo}
        i = self.keys.index(start)
        if i > self.keys.index('robot'):
            ui_step(self.keys.index('robot'))
            self.step_robot()
        while i < len(self.keys):
            k = self.keys[i]
            ui_step(i)
            if self.demo:
                self.tidy()
            CTL.end.clear()
            try:
                to = getattr(self, 'step_' + k)()
            except CamLost as e:
                self.robot.disarm()
                self.close_cam()
                say(f'カメラ: {e}')
                if k in ('place', 'floor'):
                    to = k
                else:
                    self.robot.lost = 'カメラの画が届かなくなった（USB を挿し直す）'
                    to = self.lost(k)
            i = self.keys.index(to) if to else i + 1

    def tidy(self):
        try:
            n = keep.tidy(self.log_dir, *((40, 100, 0) if self.d == keep.RAM else ()), hold=self.name)
            if n:
                say(f'古い記録を {n} 個消した')
        except (OSError, ValueError) as e:
            say(f'古い記録を消せなかった: {e}')

    def close(self, why):
        if self.robot:
            self.robot.disarm()
        self.close_cam()
        if self.robot:
            self.robot.close()
        self.ev('session_end', why=why)
        CTL.ev = None
        self.ev.close()
        say(f'終わり: {why}。記録は {self.log_dir}/{self.name}-session-*')


def ask_off(a, why):
    """終わり: もう一度か、Pi を切るか。戻り値: 切るなら True。機体は止まっている。"""
    CTL.end.clear()
    CTL.next.clear()
    if UI_:
        UI_.labels('もう一度', 'Pi を切る')
    ui_do('press', '終わり。Pi を切る？', f'{why}。機体は止まっている。続けるなら「もう一度」（Enter ／ BOOT を短く）、'
                                    '切るなら「Pi を切る」（E を 1 秒 ／ BOOT を 3 秒）')
    try:
        while not CTL.end.is_set():
            if CTL.next.wait(0.1):
                return False
        return True
    finally:
        CTL.end.clear()
        if UI_:
            UI_.labels()


def cmd_session(a):
    """--plan の段を順に進める。demo は、終えるたびに「もう一度」か「Pi を切る」を聞き、切るまで終わらない。"""
    keys, preset = PLANS[a.plan]
    for k, v in {**dict(goal='', n_throws=0, save_throws=None, look=None), **preset}.items():
        if getattr(a, k) is None or getattr(a, k) is False:
            setattr(a, k, v)
    demo = a.plan == 'demo'
    start_ui(a, [STEP_JA[k] if not (demo and k == 'run') else '投げる・呼ぶ' for k in keys])
    if demo and a.shutdown_cmd == SHUTDOWN and not can_shutdown():
        ui_result('この Pi は、パスワードなしで切る設定がまだ（autostart/setup.sh）。終わるときに切れない', warn=True)
    start = a.from_step or ('place' if 'place' in keys else 'floor')
    if start not in keys:
        raise SystemExit(f'--plan {a.plan} に {start} の段は無い（{", ".join(keys)}）')
    S = Session(a, keys)
    why, done = '途中で止まった', False
    try:
        while True:
            try:
                S.go(start)
                why, done = '全部の段を終えた', True
            except Quit as e:
                why = str(e)
            if not demo:
                break
            if S.robot:
                S.robot.disarm()
            S.close_cam()
            if ask_off(a, why):
                ui_do('done', 'Pi を切っている', 'Pi の緑の LED が消えたら、電源を抜いてよい。機体の SW1 も切る')
                time.sleep(1.0)  # 画面とスマホが読み取れるように
                if shutdown_pi(a.shutdown_cmd):
                    why = 'Pi を切った'
                    if a.shutdown_cmd == SHUTDOWN:
                        time.sleep(60)  # 切られるのを待つ（SIGTERM で終わる）
                    break
                ui_result('Pi を切れなかった（パスワードなしで切る設定を見る。autostart/setup.sh）', warn=True)
            # 座標合わせがまだ使えれば投げる所から、そうでなければ置く所から
            start = 'run' if S.cal is not None and S.robot and S.robot.calib_ok(S.cal) and not S.robot.lost else 'place'
        return 0 if done or demo else 1
    finally:
        S.close(why)
        off = a.shutdown and done and not demo
        end_ui('終わった' if done or demo else '止まった', why + ('' if demo else '。Pi を切る' if off else '。Pi は動いたまま'), 3.0)
        if off:
            shutdown_pi(a.shutdown_cmd)


def main(argv):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)

    def common(p, port='auto', ui_port=8081):
        p.add_argument('--port', default=port)
        p.add_argument('--exposure', type=int, default=2000)
        p.add_argument('--log-dir', default='~/trashbox/log')
        p.add_argument('--find-wait', type=float, default=20.0, help='relay が出てくるまで待つ秒（Pi の起動直後）')
        p.add_argument('--fake-cam', help='開発PC で試すとき: カメラの代わりに回す、投げた記録（, 区切り）')
        p.add_argument('--fake-person', help='開発PC で試すとき: 人の形を描いた作り物のカメラ（gsim.py の筋書きの名前）')
        p.add_argument('--fake-seq', type=lambda v: v.split(';'), help='開発PC で試すとき: カメラを開くたびに次を使う（person:empty;rec:<記録>+<記録>;person:demo）')
        p.add_argument('--manual', action='store_true', help='開発PC で試すとき: sim でも、ボタンを待つ（自分で押す）')
        p.add_argument('--key-dev', help='開発PC（Linux）で試すとき: キーボードの代わりに読むファイル（FIFO）')
        p.add_argument('--ui-port', type=int, default=ui_port, help='状態のページの番号（0 なら出さない）')

    def calib_args(p):
        p.add_argument('--home', default='', help='機体のだいたいの床の位置 r,f（m）。無ければ初めの 1 回はどこに落ちても受ける')
        p.add_argument('--heading', type=float, default=90.0, help='機体の前のだいたいの向き（r 軸から左回りの度。90 = カメラから遠ざかる向き）')
        p.add_argument('--points', default='0,0:0,300:300,0:0,0',
                       help='機体を動かす点（オドメトリの mm。x,y:x,y:...）。同じ点を 2 回入れると、落とすずれとオドメトリの戻りが分かる')
        p.add_argument('--ir-points', help='--calib-by ir で機体を動かす点（オドメトリの mm）')
        p.add_argument('--fake-ir', help='開発PC で試すとき: --calib-by ir のカメラの代わり（FakeIr）')
        p.add_argument('--fake-room', help='開発PC で試すとき: 狭い部屋の壁 r0,r1,f0,f1（床の m）と、;hide=1,2（その回の画ではゴミ箱が人に隠れる）')
        p.add_argument('--fake-slip', type=float, default=0.0, help='開発PC で試すとき: 座標合わせのあと、1m 走るごとに向きがこの度だけずれていくふり')
        p.add_argument('--marker', action='store_true', help='ゴミ箱の真ん中に目印の缶を立てたとき')

    def gesture_args(p):
        p.add_argument('--gesture', action='store_true', help='07: 投げる段で「来て」「離れて」のジェスチャーを受け付ける')
        p.add_argument('--g-reach', type=float, default=gesture.REACH_COME, help='来て: 家からこれより遠くへは行かない（m）')
        p.add_argument('--g-aside', type=float, default=gesture.REACH_ASIDE, help='家での離れて: よける距離（m）')
        p.add_argument('--g-stop', type=float, default=gesture.COME_STOP, help='来て: 人の胴の軸から機体の中心まで（m）')
        p.add_argument('--g-inproc', action='store_true', help='見分けるのを別のプロセスにしない（缶を追う流れと同じ所で回す。比べるため）')

    s = sub.add_parser('session')
    common(s)
    calib_args(s)
    s.add_argument('--dir', default='~/trashbox', help='floor.json・calib.json を置く所')
    s.add_argument('--plan', default='basic', choices=list(PLANS), help='段の並び（PLANS）。次の既定も、これで決まる')
    s.add_argument('--from', dest='from_step', choices=[k for k in STEP_JA if k != 'robot'], help='どの段から始めるか（無ければ、並びの初めから）')
    s.add_argument('--calib-by', choices=['drop', 'ir'], help='座標合わせ: drop = 缶を落とす、ir = 赤外線の画で輪郭を見る（缶は要らない）')
    s.add_argument('--floor-sec', type=float, default=5.0)
    s.add_argument('--drop-wait', type=float, default=900.0)
    s.add_argument('--no-follow', action='store_true', help='ついてくるを飛ばす')
    s.add_argument('--follow-level', type=int, default=0)
    s.add_argument('--follow-reach', type=float, default=0.4)
    s.add_argument('--level', type=int)
    s.add_argument('--reach', type=float, help='家からこれより遠くへは行かない（m）')
    s.add_argument('--kpos', type=int, default=0, help='缶を受けに行くときの、目標の近くの速さの係数（1/s）。0 ならファームの値')
    s.add_argument('--bg-every', type=float, default=20.0)
    s.add_argument('--goal', help='投げる段で「入った・外れた」を数える: 入った回数,外れた回数（例 14,7）のどちらかで終わり')
    s.add_argument('--n-throws', type=int, help='投げる回数の目安。ページに「あと何回」と出す（0 なら出さない）')
    s.add_argument('--save-throws', help='投げるたびの前後 3 秒の Depth と赤外線の画を残す所（1 回 380MB。書き終わる前に次を投げると、計算が遅れる。撮るためだけの日に使う）')
    s.add_argument('--look', help='投げるたびに、縁を通る前後の左の赤外線の画を間引いて残す所（1 回 約 16MB。day3 の既定）')
    s.add_argument('--keep-calib', action='store_true', help='機体が起動し直しても座標合わせを使う（家から動かしていないとき）')
    s.add_argument('--shutdown', action='store_true', help='全部の段を終えたら Pi を切る（demo は、いつも終わりに聞く）')
    s.add_argument('--shutdown-cmd', default=SHUTDOWN, help='開発PC で試すとき: 切る代わりに流すコマンド')
    s.add_argument('--test-step-sec', type=float, default=0.0, help='試し（sim）: ついてくる・投げるを、この秒で終える')
    gesture_args(s)

    f = sub.add_parser('floor')
    f.add_argument('--out', required=True)
    f.add_argument('--sec', type=float, default=5.0)
    f.add_argument('--exposure', type=int, default=2000)
    f.add_argument('--fake-cam')
    f.add_argument('--fake-person')

    c = sub.add_parser('calib')
    common(c)
    calib_args(c)
    c.add_argument('--floor', required=True)
    c.add_argument('--out', required=True)
    c.add_argument('--drop-wait', type=float, default=120.0)

    r = sub.add_parser('run')
    common(r)
    r.add_argument('--floor', required=True)
    r.add_argument('--calib', required=True)
    r.add_argument('--level', type=int, default=1)
    r.add_argument('--reach', type=float, default=0.6, help='家からこれより遠くへは行かない（m）')
    r.add_argument('--kpos', type=int, default=0, help='目標の近くの速さの係数（1/s）。0 ならファームの値')
    r.add_argument('--bg-every', type=float, default=20.0)
    r.add_argument('--n-throws', type=int, default=0, help='投げる回数の目安。ページに「あと何回」と出す（0 なら出さない）')
    r.add_argument('--keep-calib', action='store_true', help='機体が起動し直しても座標合わせを使う（家から動かしていないとき）')
    r.add_argument('--shutdown', action='store_true', help='「この段を終える」で終わったら Pi を切る')
    r.add_argument('--test-sec', type=float, default=0.0, help='試し（sim）: この秒で終える')
    gesture_args(r)

    fo = sub.add_parser('follow')
    common(fo)
    fo.add_argument('--floor', required=True)
    fo.add_argument('--calib', required=True)
    fo.add_argument('--level', type=int, default=0)
    fo.add_argument('--reach', type=float, default=0.4)
    fo.add_argument('--keep-calib', action='store_true')

    p = sub.add_parser('replay')
    common(p, 'socket://localhost:5770', ui_port=0)
    p.add_argument('recs', nargs='+')
    p.add_argument('--place', default='-0.689,1.826,90')
    p.add_argument('--floor-values', default=','.join(str(x) for x in FLOOR_04))
    p.add_argument('--level', type=int, default=2)
    p.add_argument('--reach', type=float, default=0.6)
    p.add_argument('--kpos', type=int, default=0)
    p.add_argument('--out-dir', required=True)

    a = ap.parse_args(argv)
    return {'session': cmd_session, 'floor': cmd_floor, 'calib': cmd_calib, 'run': cmd_run, 'follow': cmd_follow,
            'replay': cmd_replay}[a.cmd](a)


if __name__ == '__main__':
    import signal
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))  # pkill で止めても finally でカメラを閉じる（閉じないと次に開けないことがある、2026-12-28）
    sys.exit(main(sys.argv[1:]))
