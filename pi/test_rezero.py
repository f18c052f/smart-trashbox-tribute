"""家でオドメトリの原点を取り直す所（catch.Rezero）だけを、sim.py の機体で試す（開発PC）。1 分ほど。

python test_rezero.py

見ること:
- 取り直したあとも、機体の本当の所と家の、床の上の位置が変わらない（向きがずれているときも）。始めたままに戻る。
- 取り直しのどの瞬間に「止める」（ページ・BOOT）を押しても、止まったままになる。
- 輪が止まるのが遅い・指令が抜ける・途中で段を終える、でも、座標が食い違わない。頼みが残って、あとで原点が移ることもない。
"""
import math
import subprocess
import sys
import time
from argparse import Namespace
from pathlib import Path

import numpy as np

import catch
import proto
import rim

HERE = Path(__file__).resolve().parent
FAR = (934.0, -245.0)


class Rig:
    """sim の機体 1 台と、Rezero が触る物のふり。"""

    def __init__(self, port, sim=()):
        self.p = subprocess.Popen([sys.executable, 'sim.py', '--port', str(port), '--boot', '0.2', f'--odo0={FAR[0]},{FAR[1]}', *sim], cwd=HERE,
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.0)
        self.evs = []
        self.rb = catch.Robot(Namespace(port=f'socket://localhost:{port}', manual=True), None, lambda ev, **kw: self.evs.append((ev, kw)))
        self.on = (catch.CTL.on_next, catch.CTL.on_stop)
        L = self.link = self.rb.link
        self.cal = rim.Calib((-0.9, 1.0), 0.9, scale=1.03)
        self.cal.home = self.cal.to_floor(FAR)
        self.saved = 0
        me = self

        class C:
            cal, state, still, HOME_LEVEL = me.cal, 'idle', None, 0
            home_odo = property(lambda s: me.cal.to_odo(me.cal.home))

        class Sp:
            last = np.array(FAR)

            def rebase(s, fn):
                s.last = fn(s.last)

        self.c, self.sp = C(), Sp()
        t = time.monotonic()
        while not (L.st and L.st.mode == 2 and abs(L.st.x - FAR[0]) < 1) and time.monotonic() - t < 5:
            time.sleep(0.02)
        L.set_target(proto.K_GOTO, *FAR, proto.GESTURE_LEVEL)
        self.arm()
        self.rz = catch.Rezero(self.rb, self.c, self.sp, None, lambda ev, **kw: self.evs.append((ev, kw)), self.save)

    def save(self):
        self.saved += 1

    def arm(self):
        t = time.monotonic()
        while not self.link.armed() and time.monotonic() - t < 4:
            self.link.press_arm()
            time.sleep(0.15)

    def where(self):
        st = self.link.st
        return self.cal.to_floor((st.x, st.y))

    def run(self, sec, at=None, do=None):
        """sec 秒流す。at: 取り直しが始まってからこの秒で do をする。戻り値: 始めていなかった時間（s）。"""
        end, off, t = time.monotonic() + sec, 0.0, time.monotonic()
        while time.monotonic() < end:
            self.rz.step(True)
            if do and self.rz.t0 and time.monotonic() - self.rz.t0 >= at:
                do()
                do = None
            n = time.monotonic()
            off += (n - t) * (not self.link.armed())
            t = n
            time.sleep(0.004)
        return off

    def close(self):
        self.rb.close()
        self.p.terminate()


def one(k):
    """k 番目の試しだけを流す（機体 1 台につき 1 つのプログラム。操作の受け口 catch.CTL が 1 つなので）。"""
    def check(name, ok, text=''):
        print('○' if ok else '×', name, text, flush=True)

    def same(r, a):
        """床の上の所が変わらず、座標合わせの番号と頼みの番号が、機体と合っているか。"""
        return np.hypot(*(r.where() - a)) < 0.002 and r.link.odo_seq == r.link.st.odo_seq

    def normal(port, name, sim, sec=3.0, zero=True):
        r = Rig(port, sim)
        a, h = r.where(), r.cal.home.copy()
        off = r.run(sec)
        x = max(abs(r.link.st.x), abs(r.link.st.y))
        if zero is None:  # 取り直せても、取り直せなくてもよい。座標が食い違わなければよい
            zero = r.saved == 1
        check(name, r.link.armed() and same(r, a) and (x < 3) == zero and np.allclose(h, r.cal.home) and np.hypot(*(r.sp.last - (r.link.st.x, r.link.st.y))) < 3 and r.saved == zero
              and not r.rb.rezero and not r.rb.quiet, f'始めていなかった時間 {1000 * off:.0f}ms、床の上のずれ {1000 * np.hypot(*(r.where() - a)):.1f}mm')
        if not zero:  # 頼みが残っていないか: いま止めても、原点は移らない
            r.rb.disarm()
            time.sleep(2.0)
            check(name + '（あとで止めても、原点は移らない）', same(r, a) and abs(r.link.st.x - FAR[0]) < 3)
        r.close()

    def stop(port, by):
        bad, n = [], 0
        r = Rig(port)
        a = r.where()
        for at in (0.0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.08):
            press = r.rb._stop if by == 'page' else r.rb._boot_short
            r.rz.pos, r.rz.t0, r.rz.t_next = None, 0.0, 0.0
            r.run(1.6, at, press)
            n += 1
            if r.link.armed() or not same(r, a):
                bad.append((at, r.link.armed(), same(r, a)))
            # 次の回のために、原点をまた遠くする（家の点を、床の上で離す）。t_stop から 1 秒は始めない
            r.cal.home = r.cal.to_floor((r.link.st.x + 500, r.link.st.y))
            time.sleep(0.3)
            r.arm()
        check(f'取り直しの最中に止める（{by}、{n} 回）: 止まったまま', not bad, str(bad) if bad else '')
        r.close()

    def leave(port):
        r = Rig(port, ['--settle', '0.3'])
        a = r.where()
        while not r.rz.phase:
            r.rz.step(True)
            time.sleep(0.004)
        r.rz.close()
        check('途中で段を終える: 座標は合ったまま、始め直さない', same(r, a) and not r.link.armed() and max(abs(r.link.st.x), abs(r.link.st.y)) < 3 and not r.rb.rezero)
        r.close()

    def pressed_before(port):  # 「止める」を押した直後は、取り直しを始めない（始め直してしまわないように）
        r = Rig(port)
        r.rz.pos, r.rz.t_still = np.array(FAR), time.monotonic() - 5
        r.rb._stop()
        r.run(2.0)
        check('止めるを押した直後は、取り直さない', not r.link.armed() and not any(e == 'rezero' for e, _ in r.evs))
        r.close()

    def formula(port):  # 向きがずれているとき（sim の機体は回らないので、式だけ）
        rng, worst = np.random.default_rng(3), 0.0
        for _ in range(200):
            cal = rim.Calib(rng.normal(0, 1, 2), rng.uniform(-3, 3), scale=1.03)
            cal.home = cal.to_floor(rng.normal(0, 800, 2))
            c = Namespace(cal=cal, state='idle', still=None, HOME_LEVEL=0)
            sp = Namespace(m=None)
            sp.rebase = lambda fn: setattr(sp, 'm', fn)
            rb = Namespace(link=Namespace(set_target=lambda *a: None), statuses=[])
            rz = catch.Rezero(rb, c, sp, None, lambda *a, **k: None, lambda: None)
            rz.old = Namespace(x=rng.normal(0, 800), y=rng.normal(0, 800), th=rng.normal(0, 0.5))
            q = rng.normal(0, 800, (5, 2))
            before = [cal.to_floor(o) for o in q]
            rz._rebase(Namespace(odo_seq=1))
            worst = max(worst, *(float(np.hypot(*(cal.to_floor(sp.m(o)) - b))) for o, b in zip(q, before)))
        check('向きがずれていても、床の上の位置は変わらない（式）', worst < 1e-9, f'最大 {worst:.1e}m')

    jobs = [(formula,), (normal, '取り直し', []), (normal, '取り直し（指令が 30% 抜ける）', ['--loss', '30', '--late', '20']),
            (normal, '取り直し（輪が止まるのに 0.3 秒）', ['--settle', '0.3']), (normal, '取り直せない（輪が 1.2 秒止まらない）', ['--settle', '1.2'], 5.0, False),
            (normal, '取り直し（輪が止まるのに 0.55 秒。取り消しの直前）', ['--settle', '0.55'], 4.0), (normal, '取り直し（輪が止まるのに 0.59 秒。取り消しと重なる）', ['--settle', '0.59'], 4.0, None),
            (normal, '取り直し（輪が止まるのに 0.62 秒。取り消しと重なる）', ['--settle', '0.62'], 4.0, None),
            (leave,), (pressed_before,), (stop, 'page'), (stop, 'boot')]
    if k < 0:
        return len(jobs)
    jobs[k][0](5900 + k, *jobs[k][1:])


def main():
    if len(sys.argv) > 1:
        one(int(sys.argv[1]))
        return 0
    ps = [subprocess.Popen([sys.executable, __file__, str(k)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8') for k in range(one(-1))]
    ok = True
    for p in ps:
        txt = p.communicate()[0]
        r = [x for x in txt.splitlines() if x[:1] in '○×' and x]
        ok &= bool(r) and all(x[0] == '○' for x in r) and 'Traceback' not in txt
        print('\n'.join(r) if r and 'Traceback' not in txt else txt, flush=True)
    print('全部○' if ok else '×がある')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
