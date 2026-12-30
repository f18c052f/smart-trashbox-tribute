"""使う人の操作の入口（標準ライブラリだけ）。始める・次へ、この段を終える、止める、入った・外れた を、

- 状態のページ（ui.py）のボタン。スマホか、Pi につないだ画面
- Pi につないだキーボード（下の Keys。画面やブラウザが無くても効くように、/dev/input を直に読む）
- 中継役の BOOT ボタン（catch.py の Robot が boot_short・end を呼ぶ）

のどれから来ても、同じ press() に通す。どれか 1 つしか無くても、始めて終われる（入った・外れた だけは BOOT では押せない）。

| すること | ページ | キーボード | BOOT |
|---|---|---|---|
| 始める・次へ next | ボタン | Enter | 止まっているときに短く |
| この段を終える end | ボタンを 2 回 | E を 1 秒押し続ける | 3 秒長押し |
| 止める stop | ボタン | スペース（Esc でも） | 動いているときに短く |
| 入った hit・外れた miss・1 つ戻す undo | ボタン | O・X・Backspace | — |
"""
import glob
import os
import select
import struct
import threading
import time
from collections import deque

NAME = dict(next='始める・次へ', end='この段を終える', stop='止める', hit='入った', miss='外れた', undo='1 つ戻す')


class Ctl:
    """押されたことを覚える所。end は消す（clear）まで残る。next は、待つ側が待ち始めに消してから見る。"""

    def __init__(self, log=print):
        self.next, self.end = threading.Event(), threading.Event()
        self.marks = deque()  # 入った・外れた・1 つ戻す（投げる段が取り出す）
        self.log = log
        self.on_next = self.on_stop = None  # 機体につなぐ所（catch.py の Robot）
        self.ev = None  # 出来事の記録
        self.marking = False  # 入った・外れた を受け付けているか

    def press(self, cmd, src):
        if cmd not in NAME:
            return False, '知らない操作'
        if cmd in ('hit', 'miss', 'undo') and not self.marking:
            return False, 'いまは「入った・外れた」を数えていない'
        self.log(f'{src}: {NAME[cmd]}')
        if self.ev:
            self.ev('press', cmd=cmd, src=src)
        if cmd == 'next':
            self.next.set()
            if self.on_next:
                self.on_next()
        elif cmd == 'end':
            self.end.set()
        elif cmd == 'stop':
            if self.on_stop:
                self.on_stop()
        else:
            self.marks.append(cmd)
        return True, ''


# ---------------- キーボード ----------------

EV = struct.Struct('@llHHi')  # Linux の input_event（時刻 2 つ・種類・番号・値）
EV_SYN, EV_KEY, SYN_DROPPED = 0, 1, 3
EVIOCGRAB = 0x40044590
KEY_E = 18
KEYMAP = {28: 'next', 96: 'next', 57: 'stop', 1: 'stop', 24: 'hit', 45: 'miss', 14: 'undo'}  # Enter・テンキーの Enter・スペース・Esc・O・X・Backspace
HOLD_SEC = 1.0  # E を押し続ける時間


def is_keyboard(caps):
    """/sys/class/input/event*/device/capabilities/key の中身（16 進の語を大きいほうから並べたもの）に、使うキーがあるか。
    HDMI の口もキーボードの仲間として出てくるが、E やスペースは持たない。"""
    bits = 0
    for w in caps.split():
        bits = bits << 64 | int(w, 16)
    return all(bits >> k & 1 for k in (KEY_E, 28, 57))


def find_keyboards():
    out = []
    for p in glob.glob('/sys/class/input/event*/device/capabilities/key'):
        try:
            with open(p) as f:
                if is_keyboard(f.read()):
                    out.append('/dev/input/' + p.split('/')[4])
        except (OSError, ValueError):
            pass
    return out


class Keys:
    """Pi につないだキーボードを読む。抜き挿ししても 2 秒ごとに探し直す。
    つかんでいるあいだ（EVIOCGRAB）、キーは画面のブラウザや文字だけの画面には届かない（ボタンが二重に押されたり、ページが閉じたりしない）。"""

    def __init__(self, press, log=print, dev=None):
        self.press, self.log, self.dev = press, log, dev  # dev: 試しのときの、キーボードの代わりのファイル（FIFO）
        self.fds = {}  # fd → (名前, 押している E の時刻 か None)
        self.said = set()
        self.run = True

    def start(self):
        if not self.dev and not os.path.isdir('/dev/input'):
            return False  # 開発PC（Windows）
        threading.Thread(target=self._loop, daemon=True).start()
        return True

    def _scan(self):
        have = {v[0] for v in self.fds.values()}
        for p in ([self.dev] if self.dev else find_keyboards()):
            if p in have:
                continue
            try:
                fd = os.open(p, os.O_RDONLY | os.O_NONBLOCK)
            except OSError as e:
                if p not in self.said:
                    self.said.add(p)
                    self.log(f'キーボード {p} を開けない（{e.strerror}）')
                continue
            if not self.dev:
                try:
                    import fcntl
                    fcntl.ioctl(fd, EVIOCGRAB, 1)
                except OSError as e:
                    self.log(f'キーボード {p} をつかめない（{e.strerror}）。ほかのプログラムが使っている')
                    os.close(fd)
                    continue
            self.fds[fd] = [p, None]
            self.log(f'キーボードを見つけた（{p}）')

    def _drop(self, fd):
        p = self.fds.pop(fd)[0]
        try:
            os.close(fd)
        except OSError:
            pass
        if not self.dev:
            self.log(f'キーボードが抜けた（{p}）')

    def _loop(self):
        t_scan = 0.0
        while self.run:
            now = time.monotonic()
            if now >= t_scan:
                self._scan()
                t_scan = now + 2.0
            if not self.fds:
                time.sleep(0.2)
                continue
            for fd in select.select(list(self.fds), [], [], 0.05)[0]:
                try:
                    data = os.read(fd, EV.size * 64)
                except BlockingIOError:
                    continue
                except OSError:
                    data = b''
                if not data:
                    self._drop(fd)
                    continue
                for i in range(0, len(data) - EV.size + 1, EV.size):
                    _, _, typ, code, val = EV.unpack_from(data, i)
                    self._event(fd, typ, code, val)
            for v in self.fds.values():
                if v[1] is not None and time.monotonic() - v[1] >= HOLD_SEC:
                    v[1] = None
                    self.press('end', 'キーボード')

    def _event(self, fd, typ, code, val):
        """val: 1 = 押した、0 = 離した、2 = 押し続けの繰り返し（見ない）。"""
        v = self.fds[fd]
        if typ == EV_SYN and code == SYN_DROPPED:
            v[1] = None
        if typ != EV_KEY or val == 2:
            return
        if code == KEY_E:
            if val == 0 and v[1] is not None:
                self.log('E は 1 秒押し続ける（短かったので、何もしない）')
            v[1] = time.monotonic() if val == 1 else None
        elif val == 1 and code in KEYMAP:
            self.press(KEYMAP[code], 'キーボード')
