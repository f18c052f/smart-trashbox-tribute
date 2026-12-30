"""中継役（relay）と機体（robot の自動）のふりをする。実機なしで catch.py を試すため（開発PC だけで使う）。

python sim.py [--port 5770] [--boot 2] [--press short@4,short@40,long@90] [--loss 0.5] [--late 2] [--debug]
  TCP で待ち、つないだ相手（pyserial の socket://localhost:5770）を relay の USB のシリアルとして扱う。標準ライブラリだけ。
  --boot: 起動から自動になるまでの秒（robot は 15）。--debug: DualSense がつながったふり（デバッグのまま）。
  --press: 中継の BOOT ボタンを押したふり（短く short・長押し long @ つないでからの秒）。
  --loss: 機体に届かない指令の %。--late: 3〜25ms 遅れる指令の %。
  --place r,f,deg: 機体の原点が床のどこにあり、前（+Y）が床の座標でどちらを向くか（r 軸から左回りの度）。catch.py の座標合わせを試すため。
  --slip: オドメトリと本当の動きの比（1.0 なら同じ。床のすべりのふり）。
  --split 秒,長さ: その時刻に、輪2 のエンコーダの信号が途切れたふり（0.6 秒以上なら、機体が休んだふりもする）。
  --one 秒,長さ: その時刻から、輪2 の信号が 1 本変わらず、残りの 1 本で数えたふり（位置は続く）。
  --hang 秒: 初めにつないでからその秒で、中継役の USB が固まったふりをする（読みも書きもしなくなる）。次につないだら直る
             （中継役を挿し直したふり。機体はそのまま）。
  --room r0,r1,f0,f1: 四方の壁（床の m）。機体の中心は、壁の 0.17m 手前より先へは行けない（輪も止まる）。
  --odo0 x,y: 自動になったときのオドメトリ（mm）。走るうちに、数える位置が本当の位置から離れたあとのふり（--place は、いまの本当の所）。
  --settle 秒: 始めたのが解けてからこれだけのあいだ、輪がまだ止まっていないふり（原点を 0 にしない・始めない）。
  --dead mm: 目標のこれだけ手前で止まる（床のこすれで、最後の数 mm が動けないふり）。
  --tau 秒: 実際の速さが指令に追いつく時定数（大きいほど、行き過ぎる機体のふり）。
  --ctl 番号: この番号の口で 1 行ずつ受けて、その場でふりをする: short・long（BOOT）、reboot（機体の電源を入れ直した）。test_session.py が使う。

機体の動き: robot の autoStep と同じ計算で指令の速さを出し、実際の速さは時定数 40ms で追いつく（輪を浮かせたときのつもり）。
"""
import argparse
import heapq
import math
import random
import socket
import struct
import sys
import threading
import time

from proto import (AREA_MM_L, AREA_OUT_MM_L, BUTTON, CMD, F_STOP, K_GOTO, LED_JA, LEVEL_LIMIT, LEVELS, PROTO, RELAY, STA, T_BUTTON, T_DATA,
                   T_STATUS, Parser, frame)

WATCHDOG = 0.25
STOP_MMPS2 = 3000.0
DEC_GAIN, DEC_MAX, KPOS, POS_DEAD = 1.3, 4200.0, 6.0, 5.0  # robot と同じ
TAU = 0.04


class Robot:
    def __init__(self, a):
        self.a = a
        self.t0 = time.monotonic()
        self.clock_off = random.randint(10**6, 10**9)  # 機体の時計（µs）は、こちらとずれている
        self.boot_id = random.randint(0, 65535)
        self.mode = 1 if a.debug else 0
        self.armed = False
        self.arm_init = self.odo_init = False
        self.last_arm = self.odo_seen = 0
        self.stop = 0
        self.level = 0
        self.tgt = (0.0, 0.0)
        self.clamped = False
        self.kind = 0
        self.kpos = KPOS
        self.led = 0  # 目で見る LED の番号（変わったら出す。test_session が見る）
        self.last_cmd = None
        self.rx = 0
        self.vc = [0.0, 0.0]  # 指令の速さ（オドメトリの座標）
        self.v = [0.0, 0.0]  # 実際の速さ
        self.odo = [0.0, 0.0, 0.0]
        self.hold_until, self.t_dis = 0.0, -99.0  # t_dis: 始めたのが解けた時刻
        pr, pf, pdeg = a.place
        self.place = (pr * 1000, pf * 1000, math.radians(pdeg))  # 原点の床の位置（mm）と、+Y の向き
        self.true = [0.0, 0.0]  # 本当の位置（オドメトリの座標で。すべりがあると odo とずれる）
        self.lock = threading.Lock()

    def now(self):
        return time.monotonic() - self.t0

    def esp_us(self):
        return int(time.monotonic() * 1e6) + self.clock_off

    def floor_pose(self):
        """機体の中心の床の座標（m）。"""
        pr, pf, ang = self.place
        x, y = self.true
        # +Y が床で ang の向き、+X はそこから右回り 90°
        fx = pr + y * math.cos(ang) + x * math.cos(ang - math.pi / 2)
        fy = pf + y * math.sin(ang) + x * math.sin(ang - math.pi / 2)
        return fx / 1000, fy / 1000

    def handle(self, d, t_rx):
        with self.lock:
            kind, flags, arm, level, odo_seq = d[3], d[4], d[5], d[6], d[7]
            seq, pi_ms, x, y, ta = struct.unpack('<IIffh', d[8:26])
            self.kpos = min(d[26], 15) or KPOS
            if d[27] != self.led:
                self.led = d[27]
                print(f'sim: LED {self.led} {LED_JA.get(self.led, "?")}（{self.now():.1f} 秒、始めて{"いる" if self.armed else "いない"}）', flush=True)
            self.rx += 1
            now = self.now()
            self.last_cmd = now
            self.kind = kind
            self.level = min(level, LEVEL_LIMIT)
            A = AREA_MM_L[self.level]  # 段ごと（robot と同じ）
            xc, yc = max(-A, min(A, x)), max(-A, min(A, y))
            self.clamped = (xc, yc) != (x, y)
            self.tgt = (xc, yc)
            if self.mode == 2:
                if flags & F_STOP:
                    self.disarm(2)
                at_rest = math.hypot(*self.v) < 5 and not self.armed and self.now() - self.t_dis >= self.a.settle
                if not self.odo_init:
                    self.odo_seen, self.odo_init = odo_seq, True
                elif odo_seq != self.odo_seen and at_rest:
                    self.odo = [0.0, 0.0, 0.0]
                    # 本当の位置もオドメトリの原点に合わせて置き直す（原点が今の所へ移る）
                    fx, fy = self.floor_pose()
                    self.place = (fx * 1000, fy * 1000, self.place[2] + self.odo[2])
                    self.true = [0.0, 0.0]
                    self.odo_seen = odo_seq
                if not self.arm_init:
                    self.last_arm, self.arm_init = arm, True
                elif arm != self.last_arm:
                    self.last_arm = arm
                    if at_rest:
                        self.armed = True
                        self.stop = 0
                        self.vc = [0.0, 0.0]
            return self.status(seq, t_rx)

    def disarm(self, why):
        if self.armed:
            self.armed = False
            self.stop = why
            self.t_dis = self.now()
            self.hold_until = self.now() + 1.5

    def status(self, seq, t_rx):
        fresh = self.last_cmd is not None and self.now() - self.last_cmd <= WATCHDOG
        moving = math.hypot(*self.v) > 5
        flags = (1 if self.armed else 0) | (2 if fresh else 0) | 4 | (8 if moving else 0) | (0x10 if self.mode == 2 else 0) | \
                (0x80 if self.clamped else 0)
        # --split 秒,長さ: その時刻に、輪2 のエンコーダの信号が途切れたふり（0.6 秒続くと、robot と同じに休む = 止めた理由 11）
        t0, n = self.a.split
        sp = 4 if self.armed and t0 <= self.now() < t0 + min(n, 0.7) else 0
        # --one 秒,長さ: その時刻から、輪2 の緑が変わらず、残りの 1 本で数えたふり（位置は続く）
        t1, n1 = self.a.one
        sp |= (0x20 if self.armed and t1 <= self.now() < t1 + n1 else 0) | (0x80 if self.now() >= t1 + n1 else 0)
        stop = 11 if self.armed and n >= 0.6 and t0 + 0.7 <= self.now() < t0 + 1.7 else self.stop
        return STA.pack(b'cs', PROTO, self.mode, flags, stop, self.level, self.last_arm, seq, t_rx, self.odo[0], self.odo[1],
                        self.odo[2], 1180, self.boot_id, self.rx, int(self.now()), self.odo_seen, sp, self.tgt[0], self.tgt[1])

    def reboot(self):
        """電源を入れ直したふり: 起動 ID が変わり、始めたのも原点も忘れる。"""
        with self.lock:
            self.t0, self.mode, self.armed, self.boot_id = time.monotonic(), 0, False, (self.boot_id + 1) & 0xffff
            self.arm_init = self.odo_init = False
            self.last_cmd, self.v, self.vc, self.stop, self.hold_until, self.t_dis = None, [0.0, 0.0], [0.0, 0.0], 0, 0.0, -99.0

    def step(self, dt):
        with self.lock:
            now = self.now()
            if self.mode == 0 and now >= self.a.boot:
                self.mode = 2
                self.odo = [*self.a.odo0, 0.0]
                self.true = [0.0, 0.0]
            fresh = self.last_cmd is not None and now - self.last_cmd <= WATCHDOG
            if self.mode == 2 and self.armed and not fresh:
                self.disarm(1)
            out = AREA_OUT_MM_L[self.level]
            if self.mode == 2 and self.armed and (abs(self.odo[0]) > out or abs(self.odo[1]) > out):
                self.disarm(3)
            if self.mode == 2 and self.armed and not fresh:
                pass
            go = self.mode == 2 and self.armed and fresh
            vmax, acc, dec = LEVELS[self.level]
            vd = [0.0, 0.0]
            if go and self.kind == K_GOTO:
                ex, ey = self.tgt[0] - self.odo[0], self.tgt[1] - self.odo[1]
                d = math.hypot(ex, ey)
                if d > self.a.dead:
                    v = min(vmax, math.sqrt(2 * dec * (d - self.a.dead)), self.kpos * d)
                    vd = [v * ex / d, v * ey / d]
                self.hold_until = now + 1.5
            if not go:
                rate = STOP_MMPS2
            else:
                rate = min(DEC_MAX, acc * DEC_GAIN) if math.hypot(*vd) < math.hypot(*self.vc) else acc
            dv = [vd[0] - self.vc[0], vd[1] - self.vc[1]]
            n = math.hypot(*dv)
            stp = rate * dt
            if n > stp:
                dv = [dv[0] * stp / n, dv[1] * stp / n]
            self.vc = [self.vc[0] + dv[0], self.vc[1] + dv[1]]
            active = go or now < self.hold_until
            want = self.vc if active else [0.0, 0.0]
            if not active:
                self.vc = [0.0, 0.0]
            k = dt / (self.a.tau + dt)
            self.v = [self.v[0] + (want[0] - self.v[0]) * k, self.v[1] + (want[1] - self.v[1]) * k]
            if self.a.room:  # 壁に当たったら、その向きへは進まない
                fx, fy = self.floor_pose()
                ang, sl = self.place[2], self.a.slip
                vf = [self.v[1] * math.cos(ang) + self.v[0] * math.sin(ang), self.v[1] * math.sin(ang) - self.v[0] * math.cos(ang)]
                for i, (q, lo, hi) in enumerate(((fx, *self.a.room[:2]), (fy, *self.a.room[2:]))):
                    nx = q + vf[i] * dt * sl / 1000
                    if nx < lo + 0.17 and vf[i] < 0 or nx > hi - 0.17 and vf[i] > 0:
                        vf[i] = 0.0
                self.v = [vf[0] * math.sin(ang) - vf[1] * math.cos(ang), vf[0] * math.cos(ang) + vf[1] * math.sin(ang)]
            self.odo[0] += self.v[0] * dt
            self.odo[1] += self.v[1] * dt
            self.true[0] += self.v[0] * dt * self.a.slip
            self.true[1] += self.v[1] * dt * self.a.slip


class Relay:
    def __init__(self, a, conn, robot=None):
        self.a, self.conn = a, conn
        self.robot = robot or Robot(a)
        self.hung = False
        self.q = []  # (時刻, 番号, 何をするか)
        self.qn = 0
        self.qlock = threading.Lock()
        self.n_sent = self.n_ok = self.n_fail = self.n_rx = 0
        self.n_press = 0
        self.alive = True
        self.wlock = threading.Lock()

    def write(self, b):
        if self.hung:  # 固まったふり: 何も返さない
            return
        with self.wlock:
            try:
                self.conn.sendall(b)
            except OSError:
                self.alive = False

    def later(self, dt, fn):
        with self.qlock:
            self.qn += 1
            heapq.heappush(self.q, (time.monotonic() + dt, self.qn, fn))

    def relay_status(self):
        st = RELAY.pack(1, 1, 1, self.n_sent, self.n_ok, self.n_fail, self.n_rx, 0, 0, b'\x24\x6f\x28\x00\x00\x01')
        self.write(frame(T_STATUS, st))

    def air(self, d):
        """中継 → 機体（ESP-NOW）。届かない・遅れるのふりをしてから機体が受ける。"""
        self.n_sent += 1
        if random.random() * 100 < self.a.loss:
            self.n_fail += 1
            return
        self.n_ok += 1
        dt = random.uniform(0.0008, 0.0025) + (random.uniform(0.003, 0.025) if random.random() * 100 < self.a.late else 0)

        def recv():
            t_rx = self.robot.esp_us()
            rep = self.robot.handle(d, t_rx)
            self.later(random.uniform(0.0015, 0.003), lambda: self.back(rep))

        self.later(dt, recv)

    def back(self, rep):
        self.n_rx += 1
        self.write(frame(T_DATA, struct.pack('b', -42) + rep))

    def button(self, kind):
        self.n_press += 1
        self.write(frame(T_BUTTON, BUTTON.pack(kind, self.n_press)))
        print(f'sim: BOOT ボタン {"短く" if kind == 1 else "長押し"}', flush=True)

    def rx_loop(self):
        p = Parser()
        while self.alive:
            try:
                data = self.conn.recv(4096)
            except OSError:
                break
            if not data:
                break
            if self.hung:  # 固まったふり: 受けたものは機体へ渡さない
                continue
            for kind, body in p.feed(data):
                if kind == T_STATUS:
                    self.relay_status()
                elif kind == T_DATA and len(body) == CMD.size and body[:2] == b'CT' and body[2] == PROTO:
                    self.air(body)
        self.alive = False

    def run(self):
        threading.Thread(target=self.rx_loop, daemon=True).start()
        t_start = time.monotonic()
        for ev in self.a.press:
            kind, at = ev.split('@')
            self.later(float(at), (lambda k: lambda: self.button(k))(1 if kind == 'short' else 2))
        last_phys = time.monotonic()
        last_st = time.monotonic()
        hang_at = t_start + self.a.hang if self.a.hang > 0 else None
        while self.alive:
            now = time.monotonic()
            if hang_at and now >= hang_at:
                self.a.hang = 0  # 1 回だけ
                self.hung = True
                print(f'sim: 中継役が固まったふり（{now - t_start:.0f} 秒）', flush=True)
                while True:  # 機体は動き続ける（指令が来ないので見張りで止まる）。つなぎ直しを待つ main とは別に回す
                    self.robot.step(0.01)
                    time.sleep(0.01)
                    if self.a.reconnected:
                        return
            while True:
                with self.qlock:
                    if not self.q or self.q[0][0] > now:
                        break
                    _, _, fn = heapq.heappop(self.q)
                fn()
            if now - last_phys >= 0.01:
                self.robot.step(min(now - last_phys, 0.05))
                last_phys = now
            if now - last_st >= 1.0:
                self.relay_status()
                last_st = now
            time.sleep(0.0005)
        print(f'sim: 切れた（{time.monotonic() - t_start:.0f} 秒）', flush=True)


def ctl_loop(port, now):
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('127.0.0.1', port))
    srv.listen(1)
    while True:
        c, _ = srv.accept()
        with c, c.makefile() as f:
            for ln in f:
                r, w = now.get('relay'), ln.strip()
                if r and w in ('short', 'long'):
                    r.button(1 if w == 'short' else 2)
                elif r and w == 'reboot':
                    r.robot.reboot()


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=5770)
    ap.add_argument('--boot', type=float, default=2.0)
    ap.add_argument('--debug', action='store_true')
    ap.add_argument('--press', default='')
    ap.add_argument('--loss', type=float, default=0.3)
    ap.add_argument('--late', type=float, default=2.0)
    ap.add_argument('--place', default='-0.6,1.8,90')
    ap.add_argument('--slip', type=float, default=1.0)
    ap.add_argument('--odo0', type=lambda v: [float(x) for x in v.split(',')], default=[0.0, 0.0])
    ap.add_argument('--once', action='store_true', help='1 回つないで切れたら終わる')
    ap.add_argument('--hang', type=float, default=0.0)
    ap.add_argument('--tau', type=float, default=TAU)
    ap.add_argument('--settle', type=float, default=0.0)
    ap.add_argument('--dead', type=float, default=POS_DEAD)
    ap.add_argument('--room', type=lambda v: [float(x) for x in v.split(',')])
    ap.add_argument('--ctl', type=int, default=0)
    ap.add_argument('--one', default='1e9,0', help='秒,長さ: その時刻から、信号が 1 本変わらず、残りの 1 本で数えたふり')
    ap.add_argument('--split', default='1e9,0', help='秒,長さ: その時刻に、エンコーダの信号が途切れたふり')
    a = ap.parse_args(argv)
    a.split = [float(x) for x in a.split.split(',')]
    a.one = [float(x) for x in a.one.split(',')]
    a.reconnected = False
    a.press = [x for x in a.press.split(',') if x]
    a.place = [float(x) for x in a.place.split(',')]
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('127.0.0.1', a.port))
    srv.listen(1)
    now = {}  # いまつながっている中継役（--ctl から押すため）
    if a.ctl:
        threading.Thread(target=ctl_loop, args=(a.ctl, now), daemon=True).start()
    print(f'sim: 待っている（socket://localhost:{a.port}）', flush=True)
    while True:
        conn, _ = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print('sim: つながった', flush=True)
        r = now['relay'] = Relay(a, conn)
        th = threading.Thread(target=r.run, daemon=True)
        th.start()
        while th.is_alive() and not r.hung:
            th.join(0.05)
        if r.hung:  # 固まったふり: 古いつなぎは放っておき、次のつなぎ（挿し直したふり）を待つ。機体は引き継ぐ
            conn2, _ = srv.accept()
            conn2.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            a.reconnected = True
            th.join()
            print('sim: つながった（挿し直したふり）', flush=True)
            r2 = Relay(a, conn2, r.robot)
            r2.run()
            conn2.close()
        conn.close()
        if a.once:
            return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
