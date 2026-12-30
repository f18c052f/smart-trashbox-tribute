"""機体への指令と機体の様子の形、中継役（relay）とのやりとり、記録と通信の表。catch.py が使う。

道: Pi（試しは開発PC）→ USB → relay（予備の ESP32）→ ESP-NOW → 機体の ESP32（robot）。機体は 1 回の指令ごとに様子を返す。
Pi でも開発PC でも動く。中継とのやりとりは pyserial を使う（開発PC は `uv run --no-project --with pyserial`）。Linux で pyserial が無いときは
termios で開く（下の PosixSerial。Pi に python3-serial が入っていなくても動かすため。`socket://` は pyserial が要る）。
表（summary_link）は標準ライブラリだけ。

relay とのシリアル（921600 baud）の 1 かたまり: A5 5A | 長さ n | 種類 | 中身（n-1 バイト）| CRC-8（0x07、長さから中身まで）。
種類 1: Pi → 中継は「機体へ送る中身」、中継 → Pi は「RSSI 1 バイト + 機体から届いた中身」。種類 2: 中継の様子。
種類 3: 中継の BOOT ボタン（中身は 種類 u8（1 = 短く、2 = 3 秒長押し）| 押した回数 u16）。
"""
import atexit
import csv
import math
import os
import queue
import struct
import threading
import time
from collections import deque, namedtuple

BAUD = 921600
T_DATA, T_STATUS, T_BUTTON = 1, 2, 3
PROTO = 1  # robot の PROTO と同じ

# 指令（32 バイト）: 'C' 'T' 版 種類 旗 始める 段 原点 | 番号 u32 | Pi の時刻 ms u32 | 目標 x f32 | 目標 y f32 | 到達まで ms i16 |
#   KPOS u8（目標の近くの速さ = KPOS × 残り。0 ならファームの 6）| LED u8（目で見る LED の番号、下の LED_*）| 予備
CMD = struct.Struct('<2sBBBBBBIIffhBB4x')
# 様子（52 バイト）: 'c' 's' 版 モード | 旗 | 止めた理由 | 段 | 始める | 番号 u32 | 受けた時刻 µs u64 | x | y | 向き rad |
#   電圧×100 u16 | 起動 ID u16 | 受けた数 u32 | 起動からの秒 u16 | 原点の番号 u8 | 信号の見張り u8 | 丸めた目標 x | y
STA = struct.Struct('<2sBBBBBBIQfffHHIHBBff')
RELAY = struct.Struct('<BBBxIIIIII6s')  # 版 | 旗（bit0 機体を覚えた）| ch | 送った | ACK あり | ACK なし | 機体から受けた | 捨てた | 壊れたかたまり | 機体の MAC
BUTTON = struct.Struct('<BH')
assert CMD.size == 32 and STA.size == 52 and RELAY.size == 34

K_HOLD, K_GOTO = 0, 1  # 止まって待つ / 目標へ走る
F_STOP = 0x01  # Pi の「止める」（始めたのを解く）
B_SHORT, B_LONG = 1, 2
# 目で見る LED（robot の led.h と同じ番号）。電池切れと、止める仕組みで止めた印は、機体が自分で出す
LED_NONE, LED_PREP, LED_WAIT, LED_READY, LED_RUN, LED_COME, LED_AWAY, LED_FAULT = range(8)
LED_SHOW = 0x80  # 足すと、機体の様子によらずその色を出す（色を見る試し）
LED_DARK = LED_SHOW | LED_NONE  # 消す（座標合わせで撮る瞬間。電池切れの赤だけは出る）
LED_JA = {0: '頼みなし', 1: '青の点滅（準備中）', 2: '黄（待っている・止めた）', 3: '緑（投げてよい）', 4: '白（受けに走っている）',
          5: '紫（来て）', 6: '橙（離れて）', 7: '赤の点滅（異常）'}

MODE_NAME = {0: 'boot', 1: 'debug', 2: 'auto'}
MODE_JA = {0: '起動の 15 秒', 1: 'デバッグ（DualSense）', 2: '自動'}
STOP_NAME = {0: '', 1: 'watchdog_pi', 2: 'pi_stop', 3: 'area', 4: 'lock', 5: 'reverse', 6: 'cut', 7: 'serial', 8: 'no12v',
             9: 'watchdog_ds', 10: 'disconnect', 11: 'signal'}
STOP_JA = {0: '', 1: '指令が 0.25 秒届かない', 2: 'Pi の「止める」', 3: '範囲の外', 4: 'ロック保護', 5: '向きの見張り', 6: '電池切れ',
           7: 'シリアルの s', 8: '12V が無い', 9: 'DualSense が届かない', 10: 'DualSense が切れた',
           11: 'エンコーダの信号が途切れた'}
# 様子の旗
S_ARMED, S_FRESH, S_CAN, S_OUT, S_BTQ, S_WARN, S_CUT, S_CLAMP = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80
LEVELS = [(300, 600, 600), (600, 1500, 1500), (1500, 2400, 2000), (1600, 4200, 3000), (300, 600, 600)]  # robot と同じ（最高速 mm/s、加速・減速 mm/s²。表示と見積もり用）
LEVEL_LIMIT = 4  # robot と同じ。それより上の段は 4 になる
GESTURE_LEVEL = 4  # ジェスチャーで動く段（速さは段 0 と同じ、範囲だけ広い）
AREA_MM = 800.0  # robot と同じ（段 0〜2）。目標はこの四角に丸められる
AREA_MM_L = [800.0, 800.0, 800.0, 1100.0, 1400.0]  # 段ごと（段 3 は受けに行く段、段 4 はジェスチャーで人の前まで行くので広い）
AREA_OUT_MM_L = [1000.0, 1000.0, 1000.0, 1300.0, 1600.0]  # 機体がこの外へ出たら止める


# 向きごとの、輪が空回りしない加速（robot の accFor と同じ式・同じ値）
TR_MU, TR_H, TR_CX, TR_CY, ACC_TOP, DEC_SAFE = 0.60, 77.0, 16.0, 0.0, 4200.0, 0.9
_W = [(math.cos(math.radians(a)), math.sin(math.radians(a))) for a in (330, 90, 210)]
_R = 115.0


def acc_for(dx, dy):
    """オドメトリの座標（機体は向きを原点のときのまま保つ）で (dx, dy) の向きへ速さを変えるときの、出せる割合（mm/s²）。"""
    n, a = math.hypot(dx, dy), ACC_TOP
    if n < 1e-6:
        return a
    dx, dy = dx / n, dy / n
    for c, s in _W:
        f = 2 / 3 * (-s * dx + c * dy) + (TR_CX * dy - TR_CY * dx) / (3 * _R)
        q = abs(f) + TR_MU * 2 / 3 * TR_H / _R * (c * dx + s * dy)
        if q > 1e-6:
            a = min(a, TR_MU * 9800 * (1 / 3 + 2 / 3 / _R * (TR_CX * c + TR_CY * s)) / q)
    return a

Status = namedtuple('Status', 'mode flags stop level arm seq t_esp x y th vbat boot rx up odo_seq split tgt_x tgt_y')


def now_us():
    return time.perf_counter_ns() // 1000


def parse_status(b):
    """機体の様子（52 バイト）→ Status。形が違えば None。"""
    if len(b) != STA.size or b[:2] != b'cs' or b[2] != PROTO:
        return None
    v = STA.unpack(b)
    return Status(v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12] / 100, v[13], v[14], v[15], v[16], v[17],
                  v[18], v[19])


def pack_cmd(kind, flags, arm, level, odo_seq, seq, pi_ms, x, y, t_arrive, kpos=0, led=0):
    return CMD.pack(b'CT', PROTO, kind, flags, arm & 0xff, level, odo_seq & 0xff, seq & 0xffffffff, pi_ms & 0xffffffff,
                    float(x), float(y), max(-32768, min(32767, int(t_arrive))), max(0, min(255, int(kpos))), led & 0xff)


# ---------------- relay とのシリアル ----------------

def crc8(data, c=0):
    for x in data:
        c ^= x
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xff if c & 0x80 else (c << 1) & 0xff
    return c


def frame(kind, payload=b''):
    body = bytes([len(payload) + 1, kind]) + payload
    return b'\xa5\x5a' + body + bytes([crc8(body)])


def p_csv(p):
    return str(p).endswith('.csv')


class Later:
    """ファイルのふりをして、書き込みを別のスレッドで行う。SD カードへの書き込みは、ほかの大きな書き込みと重なると 1〜4 秒待たされることがあり、
    そのあいだ、缶を追う流れと機体への指令が止まっていた（2026-12-29 の床の 3 回目）。書く順は変わらない。"""

    CAP = 50e6  # 1 つのファイルの上限（バイト）。超えたら、それまでの分を <名前>.old に置き換えて、新しく書き始める（合わせて上限の 2 倍まで。keep.py）

    def __init__(self, f, own=True):
        self.f, self.own, self.q = f, own, queue.SimpleQueue()
        self.n, self.head = 0, None
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()
        atexit.register(self.close)

    def write(self, s):
        self.q.put(s)
        return len(s)

    def flush(self):
        pass

    def _loop(self):
        while True:
            s = self.q.get()
            end = s is None
            v = [] if end else [s]
            while not end and not self.q.empty():
                s = self.q.get()
                end = s is None
                if not end:
                    v.append(s)
            if self.f is not None and v:
                try:
                    s = ''.join(v)
                    self.head = v[0] if self.head is None else self.head  # 表の見出し
                    self.f.write(s)
                    self.f.flush()
                    self.n += len(s)
                    if self.own and self.n > self.CAP:
                        self._roll()
                except (OSError, ValueError):  # 書けなくても（カードがいっぱい、など）、缶を追うのは続ける。書けなかった分をため込まないように、もう書かない
                    f, self.f = self.f, None if self.own else self.f
                    try:
                        if self.own:
                            f.close()
                    except (OSError, ValueError):
                        pass
            if end:
                return

    def _roll(self):
        p, kw = self.f.name, dict(encoding=self.f.encoding, newline='' if p_csv(self.f.name) else None)
        self.f.close()
        os.replace(p, p + '.old')
        self.f, self.n = open(p, 'w', **kw), 0
        if p_csv(p):
            self.f.write(self.head)

    def close(self):
        if self.th.is_alive():
            self.q.put(None)
            self.th.join(10)
        atexit.unregister(self.close)
        if self.own and self.f is not None:
            self.f.close()


class Parser:
    """シリアルのバイト列から (種類, 中身) を取り出す。起動のときの文字などのごみは読み飛ばす。"""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf += data
        out = []
        b = self.buf
        while True:
            i = b.find(b'\xa5\x5a')
            if i < 0:
                del b[:max(0, len(b) - 1)]
                return out
            del b[:i]
            if len(b) < 3:
                return out
            n = b[2]
            if n < 1 or n > 70:
                self.bad += 1
                del b[:2]
                continue
            if len(b) < n + 4:
                return out
            body = bytes(b[2:3 + n])
            if crc8(body) == b[3 + n]:
                out.append((body[1], body[2:]))
                del b[:n + 4]
            else:
                self.bad += 1
                del b[:2]


class PosixSerial:
    """pyserial が無い Linux のための、ここで使う分だけのシリアル（read・write・in_waiting・reset_input_buffer・close）。
    read(n) は pyserial と同じく、n バイトそろうか timeout 秒たつまで待つ。"""

    def __init__(self, path, baud, timeout):
        import fcntl
        import termios
        self.port, self.timeout = path, timeout
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)  # 非ブロックで開く（線の状態を待たない）
        try:
            fcntl.fcntl(self.fd, fcntl.F_SETFL, fcntl.fcntl(self.fd, fcntl.F_GETFL) & ~os.O_NONBLOCK)  # 読む前は select で待つ
            a = termios.tcgetattr(self.fd)
            a[0] = 0                                                     # iflag: 変換しない
            a[1] = 0                                                     # oflag
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL         # cflag: 8N1、モデムの線を見ない（閉じても DTR を変えない）
            a[3] = 0                                                     # lflag: 行の編集もエコーもしない
            sp = getattr(termios, f'B{baud}')
            a[4] = a[5] = sp
            a[6][termios.VMIN] = 0
            a[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, a)
            self._lines(False)
        except Exception:
            os.close(self.fd)
            raise

    def _lines(self, on):
        """DTR と RTS を下げる（開いた瞬間はカーネルが上げるので、ESP32 が起動し直すことはある。pyserial でも同じ）。"""
        import fcntl
        import termios
        try:
            fcntl.ioctl(self.fd, termios.TIOCMBIS if on else termios.TIOCMBIC, struct.pack('I', termios.TIOCM_DTR | termios.TIOCM_RTS))
        except OSError:
            pass  # 疑似端末（試し）には線が無い

    @property
    def in_waiting(self):
        import fcntl
        import termios
        return struct.unpack('I', fcntl.ioctl(self.fd, termios.FIONREAD, b'\0\0\0\0'))[0]

    def read(self, n=1):
        import select
        out = b''
        end = time.monotonic() + self.timeout
        while len(out) < n:
            left = end - time.monotonic()
            if left <= 0:
                break
            if select.select([self.fd], [], [], left)[0]:
                b = os.read(self.fd, n - len(out))
                if not b:
                    raise OSError('シリアルが切れた')
                out += b
        return out

    def write(self, b):
        import select
        v = memoryview(b)
        end = time.monotonic() + WRITE_TIMEOUT
        while v:
            left = end - time.monotonic()
            if left <= 0 or not select.select([], [self.fd], [], left)[1]:
                raise OSError('書き込めない（時間切れ）')
            v = v[os.write(self.fd, v):]
        return len(b)

    def reset_input_buffer(self):
        import termios
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def close(self):
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


WRITE_TIMEOUT = 1.0  # 書き込みがこれだけ終わらなければ失敗にする（60 回/秒のかたまりは 38 バイト）。0.3 では、カメラを開くときに Pi のプロセスが 0.4 秒詰まるのを「切れた」と取り違えた（2026-12-28）


def open_port(name, baud=BAUD, timeout=0.02):
    try:
        import serial
    except ImportError:
        if os.name != 'posix' or '://' in name:
            raise
        return PosixSerial(name, baud, timeout)
    s = serial.serial_for_url(name, baudrate=baud, timeout=timeout, do_not_open=True)
    s.dtr = False  # 開いたときに ESP32 が起動し直さないように（DevKit は DTR・RTS で書き込み待ちや起動し直しに入る）
    s.rts = False
    s.write_timeout = WRITE_TIMEOUT  # USB の部品が固まったとき、書き込みで止まったままにならないように
    s.open()
    return s


def ask_relay(s, sec):
    p = Parser()
    s.reset_input_buffer()
    end = time.monotonic() + sec
    ask = 0.0
    while time.monotonic() < end:
        if time.monotonic() >= ask:  # 0.5 秒ごとに聞き直す（開いたときに起動し直していると、初めの頼みは届かない）
            s.write(frame(T_STATUS))
            ask = time.monotonic() + 0.5
        for kind, body in p.feed(s.read(256)):
            if kind == T_STATUS and len(body) == RELAY.size:
                return RELAY.unpack(body)
    return None


def usb_ports():
    """USB のシリアルの (名前, 説明) の並び。pyserial が無い Linux では /dev/ttyUSB*・ttyACM* を見る（説明はドライバの名前）。"""
    try:
        from serial.tools import list_ports
    except ImportError:
        import glob
        out = []
        for dev in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')):
            drv = os.path.realpath(f'/sys/class/tty/{os.path.basename(dev)}/device/driver')
            out.append((dev, os.path.basename(drv)))
        return out
    return [(p.device, p.description) for p in list_ports.comports() if p.vid is not None]


def find_relay(log=print, wait=0.0):
    """USB のシリアルに様子を聞き、答えたものを relay とする。wait 秒まで探し直す（Pi の起動直後は USB が遅れて出る）。"""
    end = time.monotonic() + wait
    while True:
        ports = usb_ports()
        for dev, desc in ports:
            try:
                s = open_port(dev)
            except Exception as e:
                log(f'  {dev}（{desc}）: 開けない（{e.__class__.__name__}。シリアルモニタが使っているかも）')
                continue
            st = ask_relay(s, 1.5)  # 開いたときに relay が起動し直すことがある（Linux）。起動は 1 秒かからない
            if st:
                log(f'  {dev}（{desc}）: relay')
                return s, st
            log(f'  {dev}（{desc}）: 答えない（relay ではない）')
            s.close()
        if time.monotonic() >= end:
            if not ports:
                log('USB のシリアルが 1 つも無い')
            return None, None
        time.sleep(1.0)


def open_relay(port='auto', log=print, wait=0.0):
    if port == 'auto':
        log('relay を探す')
        return find_relay(log, wait)
    s = open_port(port)
    st = ask_relay(s, 1.5)
    if not st:
        s.close()
        return None, None
    return s, st


def mac_str(b):
    return ':'.join(f'{x:02X}' for x in b)


# ---------------- 送って、様子を受ける ----------------

LOG_COLS = ['seq', 't_send_us', 't_back_us', 't_esp_us', 'rssi', 'kind', 'cflags', 'arm', 'level', 'cx', 'cy', 't_arrive', 'phase', 'kpos',
            'mode', 'flags', 'stop', 'st_level', 'st_arm', 'odo_x', 'odo_y', 'odo_th', 'vbat', 'boot', 'rx', 'up', 'odo_seq', 'split',
            'tgt_x', 'tgt_y']


MOTION_SPAN = 0.035  # 速さを出すときの、2 つの様子の間（s）。短いとオドメトリの刻みが、長いと加速中の遅れが混ざる
MOTION_LATE = 0.003  # 機体が様子を出してから Pi に届くまで（s）
MOTION_OLD = 0.1  # いちばん新しい様子がこれより古ければ、速さは出さない（s）


def motion(hist, t_us):
    """様子の列 [(受けた時刻 µs, 機体の時計 µs, x, y, (起動 ID, 原点の番号))]（古い順）から、時刻 t_us の位置（mm）と速さ（mm/s）を出す。出せなければ None。"""
    if len(hist) < 2:
        return None
    t1, e1, x1, y1, b1 = hist[-1]
    age = (t_us - t1) / 1e6 + MOTION_LATE
    if age > MOTION_OLD:
        return None
    for i in range(len(hist) - 2, -1, -1):
        _, e0, x0, y0, b0 = hist[i]
        dt = (e1 - e0) / 1e6
        if b0 != b1 or dt > 0.12:
            return None
        if dt >= MOTION_SPAN:
            vx, vy = (x1 - x0) / dt, (y1 - y0) / dt
            return x1 + vx * age, y1 + vy * age, vx, vy
    return None


class Link:
    """1 秒に hz 回と、目標が変わったらすぐ、いまの目標を機体へ送り、返った様子を覚える。返りは 1 個ずつ記録（CSV）に書く。

    目標は set_target で変える。中継の BOOT ボタンを短く押すと「始める」の番号を進め（on_long は 3 秒長押しのとき呼ぶ）、
    stop() で「止める」の旗を 0.1 秒立てる。reset_odo() で機体にオドメトリを 0 にしてもらう（止まっていて始めていないときだけ効く）。

    reopen（開き直す関数。開けたらシリアル、開けなければ None を返す）を渡すと、中継役との USB が切れた・固まったときに開き直す。
    固まったのは、書き込めない・読めない・中継役に RELAY_ASK 秒ごとに聞く様子が RELAY_DEAD 秒返らない、のどれかで見る
    （2026-12-27 の 3-① で、中継役の USB の部品が固まり、抜き挿しするまで開けなくなったことがある）。
    切れているあいだは送らない（機体は見張りで止まる）。on_broken(理由)・on_fixed() で知らせる。
    """
    STOP_SEC = 0.1  # 「止める」の旗を立てておく時間（1 個抜けても届くように）
    RELAY_ASK = 2.0
    RELAY_DEAD = 5.0
    REOPEN_SEC = 1.0  # 開き直すのを試す間隔
    KICK_MIN = 0.004  # 目標が変わってすぐ送るときも、前に送ってからこれだけはあける（s）

    def __init__(self, ser, hz=60, log_path=None, on_long=None, on_status=None, arm_by_button=True, log=print, on_short=None,
                 reopen=None, on_broken=None, on_fixed=None):
        self.ser, self.hz, self.log = ser, hz, log
        self.on_long, self.on_status, self.arm_by_button, self.on_short = on_long, on_status, arm_by_button, on_short
        self.reopen, self.on_broken, self.on_fixed = reopen, on_broken, on_fixed
        self.broken = ''  # 中継役と切れた理由（'' ならつながっている）
        self.n_reopen = 0
        self.relay_t = time.monotonic()  # 中継役の様子を最後に受けた時刻
        self.t_ask = 0.0
        self.lock = threading.Lock()
        self.kind, self.x, self.y, self.level, self.t_arrive = K_HOLD, 0.0, 0.0, 0, -1
        self.kpos = 0  # 0 ならファームの KPOS
        self.led = LED_NONE  # 目で見る LED の番号。次に送る指令（60Hz）から入る
        self.led_own = False  # 投げる段が、機体の動きから自分で決めている（ui_do は変えない）
        self.arm, self.odo_seq, self.seq = 0, 0, 0
        self.stop_until = 0.0
        self.pause_until = 0.0
        self.phase = ''
        self.sent = {}  # 番号 → (送った時刻, 種類, 旗, 始める, 段, x, y, 到達まで, 区切り)
        self.n_sent = self.n_back = 0
        self.gap_max = 0.0  # 送る間隔のいちばん長いもの（秒。pause の分は除く）。機体の見張りは 0.25 秒
        self.n_gap = 0  # 0.1 秒より長くあいた回数
        self.t_last_tx = None
        self.st = None  # 最新の様子
        self.st_t = 0  # 受けた時刻（µs）
        self.hist = deque(maxlen=16)  # 最近の様子（motion で速さを出す）
        self.rssi = 0
        self.relay = None  # 中継の様子
        self.presses = []  # (時刻 µs, 種類)
        self.other = 0
        self.parser = Parser()
        self.f = Later(open(str(log_path), 'w', newline='')) if log_path else None
        self.w = csv.writer(self.f) if self.f else None
        if self.w:
            self.w.writerow(LOG_COLS)
        self.run_ev = threading.Event()
        self.kick = threading.Event()  # 目標が変わった（刻みを待たずに送る。待つと平均 8ms 遅れる）
        self.threads = []

    # ---- 頼むこと ----
    def set_target(self, kind, x=0.0, y=0.0, level=0, t_arrive=-1):
        with self.lock:
            new = (kind, float(x), float(y), int(level))
            changed = new != (self.kind, self.x, self.y, self.level)
            (self.kind, self.x, self.y, self.level), self.t_arrive = new, int(t_arrive)
        if changed:
            self.kick.set()

    def hold(self):
        self.set_target(K_HOLD)

    def set_kpos(self, k):
        with self.lock:
            self.kpos = int(k)

    def stop(self):
        with self.lock:
            self.stop_until = time.monotonic() + self.STOP_SEC

    def press_arm(self):
        with self.lock:
            self.stop_until = 0.0
            self.arm = (self.arm + 1) & 0xff

    def reset_odo(self):
        with self.lock:
            self.odo_seq = (self.odo_seq + 1) & 0xff

    def set_phase(self, name):
        with self.lock:
            self.phase = name

    # ---- 見ること ----
    def armed(self):
        return bool(self.st and self.st.flags & S_ARMED)

    def fresh(self, sec=0.3):
        return self.st is not None and now_us() - self.st_t <= sec * 1e6

    def motion(self):
        """いまの位置（mm）と速さ（mm/s）。出せなければ None。"""
        return motion(list(self.hist), now_us())

    # ---- 動かす ----
    def start(self):
        self.run_ev.set()
        for fn in (self._rx, self._tx):
            th = threading.Thread(target=fn, daemon=True)
            th.start()
            self.threads.append(th)

    def close(self):
        self.run_ev.clear()
        for th in self.threads:
            th.join(1.0)
        if self.f:
            self.f.close()
            self.f = None

    def ask_relay_status(self):
        self.ser.write(frame(T_STATUS))

    def pause(self, sec):
        """送るのを sec 秒止める（機体の見張りを試すとき）。"""
        with self.lock:
            self.pause_until = time.monotonic() + sec

    def _tx(self):
        period = 1.0 / self.hz
        t0 = time.perf_counter()
        k = 0
        while self.run_ev.is_set():
            if self.broken:
                self._try_reopen()
                t0, k = time.perf_counter(), 0
                self.t_last_tx = None
                continue
            k += 1
            d = t0 + k * period - time.perf_counter()
            if d > 0:
                if self.kick.wait(d):  # 目標が変わった: すぐ送り、次の刻みはここから数える
                    d = self.KICK_MIN if self.t_last_tx is None else self.t_last_tx / 1e6 + self.KICK_MIN - now_us() / 1e6
                    if d > 0:
                        time.sleep(d)
                    t0, k = time.perf_counter(), 0
            elif d < -0.1:  # 大きく遅れたら（Pi が忙しかったなど）、刻みを今に合わせ直す
                t0 = time.perf_counter()
                k = 0
            self.kick.clear()
            with self.lock:
                if time.monotonic() < self.pause_until:
                    self.t_last_tx = None
                    continue
                self.seq += 1
                flags = F_STOP if time.monotonic() < self.stop_until else 0
                c = (self.kind, flags, self.arm, self.level, self.x, self.y, self.t_arrive, self.phase)
                seq, arm_v, odo, kp, led = self.seq, self.arm, self.odo_seq, self.kpos, self.led
            ts = now_us()
            if self.t_last_tx is not None:  # Pi が忙しくて送るのが遅れていないか（0.25 秒あくと機体が止まり、始め直しが要る）
                gap = (ts - self.t_last_tx) / 1e6
                if gap > 0.1:
                    self.n_gap += 1
                    if gap > self.gap_max and gap > 0.15:
                        self.log(f'送るのが {gap * 1000:.0f}ms あいた（機体の見張りは 250ms）')
                self.gap_max = max(self.gap_max, gap)
            self.t_last_tx = ts
            self.sent[seq] = (ts,) + c + (kp,)
            if len(self.sent) > 2000:  # 返らなかった分を捨てる
                for s in sorted(self.sent)[:500]:
                    del self.sent[s]
            self.n_sent += 1
            data = frame(T_DATA, pack_cmd(c[0], c[1], arm_v, c[3], odo, seq, ts // 1000, c[4], c[5], c[6], kp, led))
            if self.reopen and time.monotonic() >= self.t_ask:  # 中継役が生きているかを聞く（返りは機体が切れていても来る）
                data += frame(T_STATUS)
                self.t_ask = time.monotonic() + self.RELAY_ASK
            try:
                self.ser.write(data)
            except Exception as e:  # USB が抜けた・固まったなど
                self.log(f'送れない: {e}')
                if self.reopen:
                    self._break(f'書き込めない（{e}）')
                else:
                    time.sleep(0.5)
                continue
            if self.reopen and time.monotonic() - self.relay_t > self.RELAY_DEAD:
                self._break(f'中継役が {self.RELAY_DEAD:.0f} 秒答えない')

    def _break(self, why):
        if self.broken:
            return
        self.broken = why
        self.log(f'中継役と切れた: {why}。開き直す（固まっていたら、中継役の USB を抜いて挿し直す）')
        old = self.ser

        def close_old():  # Windows では固まったポートを閉じるのに待たされることがあるので、別のスレッドで
            try:
                old.close()
            except Exception:
                pass

        threading.Thread(target=close_old, daemon=True).start()
        if self.on_broken:
            self.on_broken(why)

    def _try_reopen(self):
        time.sleep(self.REOPEN_SEC)
        try:
            s = self.reopen()
        except Exception:
            s = None
        if not s or not self.run_ev.is_set():
            if s:
                s.close()
            return
        self.ser = s
        self.relay_t = time.monotonic()
        self.t_ask = 0.0
        self.n_reopen += 1
        why, self.broken = self.broken, ''
        self.log(f'中継役につなぎ直した（{self.n_reopen} 回目。切れた理由: {why}）')
        if self.on_fixed:
            self.on_fixed()

    def _rx(self):
        cur = self.ser
        while self.run_ev.is_set():
            if self.broken:
                time.sleep(0.05)
                continue
            ser = self.ser
            if ser is not cur:  # 開き直した
                cur, self.parser = ser, Parser()
            try:
                data = ser.read(1)  # 1 バイト来たらすぐ戻る（多く頼むと、そろうまで待って時刻が遅れる）
                if not data:
                    continue
                n = ser.in_waiting
                if n:
                    data += ser.read(n)
            except Exception as e:
                if self.broken or ser is not self.ser:  # 切れたのを tx が見つけて閉じた
                    continue
                self.log(f'受けられない: {e}')
                if self.reopen:
                    self._break(f'読めない（{e}）')
                else:
                    time.sleep(0.5)
                continue
            t = now_us()
            for kind, body in self.parser.feed(data):
                if kind == T_DATA and len(body) >= 1:
                    st = parse_status(body[1:])
                    if st is None:
                        self.other += 1
                        continue
                    rssi = struct.unpack('b', body[:1])[0]
                    self._got(st, t, rssi)
                elif kind == T_STATUS and len(body) == RELAY.size:
                    self.relay = RELAY.unpack(body)
                    self.relay_t = time.monotonic()
                elif kind == T_BUTTON and len(body) == BUTTON.size:
                    b, cnt = BUTTON.unpack(body)
                    self.presses.append((t, b))
                    if b == B_SHORT:
                        self.log('中継の BOOT ボタン: 短く押した' + ('（「始める」を送る）' if self.arm_by_button else ''))
                        if self.arm_by_button:
                            self.press_arm()
                        if self.on_short:
                            self.on_short()
                    elif b == B_LONG:
                        self.log('中継の BOOT ボタン: 3 秒長押しした')
                        if self.on_long:
                            self.on_long()

    def _got(self, st, t, rssi):
        if self.st is None:
            with self.lock:  # 機体が覚えている番号から続ける（機体は途切れたあと覚え直すので、合わせなくても取り違えはしない）
                self.arm = st.arm
        self.st, self.st_t, self.rssi = st, t, rssi
        self.hist.append((t, st.t_esp, st.x, st.y, (st.boot, st.odo_seq)))
        self.n_back += 1
        s = self.sent.pop(st.seq, None)
        if self.w:
            if s:
                ts, kind, fl, arm, lv, x, y, ta, ph, kp = s
                head = [st.seq, ts, t, st.t_esp, rssi, kind, fl, arm, lv, f'{x:.1f}', f'{y:.1f}', ta, ph, kp]
            else:
                head = [st.seq, '', t, st.t_esp, rssi] + [''] * 9
            self.w.writerow(head + [st.mode, st.flags, st.stop, st.level, st.arm, f'{st.x:.1f}', f'{st.y:.1f}', f'{st.th:.4f}',
                                    f'{st.vbat:.2f}', st.boot, st.rx, st.up, st.odo_seq, st.split, f'{st.tgt_x:.1f}',
                                    f'{st.tgt_y:.1f}'])
        if self.on_status:
            self.on_status(st, t)

    def describe(self, st=None):
        st = st or self.st
        if st is None:
            return '機体の様子はまだ届いていない'
        fl = st.flags
        return (f'{MODE_JA.get(st.mode, st.mode)}、{"始めた" if fl & S_ARMED else "始めていない"}、'
                f'{"出せる" if fl & S_CAN else "出せない（12V・電池）"}、電圧 {st.vbat:.2f}V、'
                f'オドメトリ 右 {st.x:+.0f} 前 {st.y:+.0f} mm・{st.th * 57.2958:+.1f}°、'
                f'Bluetooth {"休ませた" if fl & S_BTQ else "休ませていない"}'
                + (f'、止めた理由 {STOP_JA.get(st.stop, st.stop)}' if st.stop else '') + f'、RSSI {self.rssi} dBm')


def wait_auto(link, sec, log=print):
    """機体が自動になるまで待つ。戻り値は最新の様子か None。"""
    end = time.monotonic() + sec
    said = None
    while time.monotonic() < end:
        st = link.st
        if st is not None and link.fresh():
            if st.mode == 2:
                return st
            if st.mode != said:
                said = st.mode
                log(f'機体: {MODE_JA.get(st.mode, st.mode)}' + ('（自動になるのを待つ）' if st.mode == 0 else ''))
            if st.mode == 1:
                return st
        time.sleep(0.05)
    return None


# ---------------- 記録を読む・通信の表 ----------------

def load_log(path):
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            rows.append(r)
    return rows


def pct(xs, p):
    if not xs:
        return float('nan')
    s = sorted(xs)
    return s[min(len(s) - 1, max(0, int(round(p / 100 * (len(s) - 1)))))]


def envelope(ts, ys, win_us=10_000_000):
    """10 秒ごとの最小を結んだ線を引き、最小が 0 になるようにずらした残り（µs）。link.py と同じ。"""
    if not ts:
        return []
    t0 = ts[0]
    mins = {}
    for t, y in zip(ts, ys):
        b = (t - t0) // win_us
        if b not in mins or y < mins[b][1]:
            mins[b] = (t, y)
    pts = list(mins.values())
    if len(pts) >= 2:
        n = len(pts)
        mt = sum(p[0] for p in pts) / n
        my = sum(p[1] for p in pts) / n
        sxx = sum((p[0] - mt) ** 2 for p in pts)
        b = sum((p[0] - mt) * (p[1] - my) for p in pts) / sxx if sxx > 0 else 0.0
    else:
        mt, my, b = pts[0][0], pts[0][1], 0.0
    base = min(p[1] - (my + b * (p[0] - mt)) for p in pts)
    return [y - (my + b * (t - mt)) - base for t, y in zip(ts, ys)]


def one_way(rows):
    """返った行ごとの片道の目安（ms）。いちばん速い 1 個より遅れた分 + 往復の最小の半分。戻り値: (行, 片道の目安) の並びと往復の最小。
    機体が起動し直すと時計が変わるので、起動 ID ごとに分けて出す。"""
    out, rmin_all = [], float('inf')
    by_boot = {}
    for r in rows:
        if r['t_send_us'] and r['t_esp_us']:
            by_boot.setdefault(r['boot'], []).append(r)
    for rs in by_boot.values():
        ts = [int(r['t_send_us']) for r in rs]
        d = envelope(ts, [int(r['t_esp_us']) - t for r, t in zip(rs, ts)])
        rtt = [(int(r['t_back_us']) - int(r['t_send_us'])) / 1000 for r in rs]
        rmin = min(rtt)
        rmin_all = min(rmin_all, rmin)
        out += [(r, x / 1000 + rmin / 2) for r, x in zip(rs, d)]
    return out, rmin_all


BINS = [(0, 2), (2, 5), (5, 10), (10, 20), (20, 50), (50, 100), (100, 1e9)]


def link_table(rows, n_sent, label, log=print):
    """片道の目安・往復・抜けを 1 行の表にして出す。rows はその区切りの返った行、n_sent はその区切りで送った数。"""
    ow, rmin = one_way(rows)
    if not ow:
        log(f'  {label}: 返りが無い（送った {n_sent}）')
        return None
    d = [x for _, x in ow]
    rtt = [(int(r['t_back_us']) - int(r['t_send_us'])) / 1000 for r, _ in ow]
    lost = 100 * (1 - len(rows) / n_sent) if n_sent else float('nan')
    rel = [x - rmin / 2 for x in d]
    dist = '  '.join(f'{lo:g}〜{hi:g}ms {100 * sum(lo <= x < hi for x in rel) / len(rel):.1f}%' if hi < 1e9 else
                     f'{lo:g}ms〜 {100 * sum(x >= lo for x in rel) / len(rel):.1f}%' for lo, hi in BINS)
    log(f'  {label}: 送った {n_sent}、返り {len(rows)}（抜け {lost:.2f}%）、片道の目安 中央 {pct(d, 50):.1f} / 95% {pct(d, 95):.1f} / '
        f'99% {pct(d, 99):.1f} / 最大 {max(d):.1f} ms、往復 最小 {rmin:.1f} / 中央 {pct(rtt, 50):.1f} / 最大 {max(rtt):.1f} ms')
    log(f'    いちばん速い 1 個より遅れた分: {dist}')
    return {'n_sent': n_sent, 'n_back': len(rows), 'lost_pct': lost, 'p50': pct(d, 50), 'p95': pct(d, 95), 'p99': pct(d, 99),
            'max': max(d), 'rtt_min': rmin}


def scan_period(rows, period_ms=1280.0, thr_ms=5.0, nbin=40, log=print):
    """遅れた指令（いちばん速い 1 個より thr_ms 以上）が、page scan の周期（1.28 秒）の同じ所に集まっていないかを見る。"""
    ow, rmin = one_way(rows)
    late = [int(r['t_send_us']) / 1000 for r, x in ow if x - rmin / 2 >= thr_ms]
    if len(late) < 5:
        log(f'    {thr_ms:g}ms 以上遅れた指令は {len(late)} 個（1.28 秒の周期は見られない）')
        return None
    h = [0] * nbin
    for t in late:
        h[int((t % period_ms) / period_ms * nbin) % nbin] += 1
    top = max(h)
    share = top / len(late)
    log(f'    {thr_ms:g}ms 以上遅れた指令 {len(late)} 個のうち、1.28 秒の周期の同じ 1/{nbin}（32ms）に {top} 個（{100 * share:.0f}%。'
        f'ばらばらなら {100 / nbin:.0f}% ほど）')
    return share
