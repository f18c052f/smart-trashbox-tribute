"""catch.py session を、sim の機体と作り物のカメラで初めから終わりまで流す試し（開発PC だけ。Pi には要らない）。

python test_session.py --plan demo --by page|key|boot --out <一時フォルダ> [--misses]
  操作の出どころを 1 つに絞って、人の代わりに押す。その 1 つだけで始めて終われるかを見る。
    page: ページのボタン（POST /cmd）  key: キーボードのふり（FIFO に input_event を書く。Linux だけ = WSL）  boot: 中継役の BOOT（sim の --ctl）
  途中で「止める」も押し、機体が止まって、続きから始められるかを見る。--misses なら「外れた」を 7 回押す（無ければ、1 回外れて 14 回入る）。
  --from run など: 途中の段から（床と座標合わせは gsim.py prep で作る）。長い流れを分けて、並べて流すため。
  --until 段の名前（ページに出る形。例: 呼ぶ・離れて）: その段に入ったら終わる（流れの一部だけを試すとき）。
  --short: demo の投げる段をすぐ終える（ジェスチャーを見ない）。
  --reboot なら、投げる段の途中で機体の電源を入れ直したふりをして、座標合わせからやり直せるかも見る。
  demo は 1 回「もう一度」を選び、2 回目に Pi を切る（切る代わりに、印のファイルを作る）。
  Wi-Fi なしのふり（WSL、root）: unshare -n sh -c 'ip link set lo up; python3 test_session.py ...'

要るもの: numpy・pyserial・pillow。段 day3 は投げた記録 2 本（t05・t06。環境変数 TRASHBOX_REC のフォルダ。人が写るので公開していない）も使う。終わりに、確かめたことを ○× で出す。
"""
import argparse
import json
import os
import socket
import struct
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import keep

HERE = Path(__file__).resolve().parent
REC = Path(os.environ.get('TRASHBOX_REC', HERE / 'rec'))
FAKE_IR = '10.53,-0.89,1.108,-0.689,1.826,90,1.0'  # カメラの高さ 1.1m・下向き 10°の置き方
KEYS = dict(next=28, stop=57, hit=24, miss=45, undo=14, end=18)


class Hands:
    """使う人の手。by の 1 つだけを使う。"""

    def __init__(self, by, ui, ctl, fifo):
        self.by, self.ui = by, ui
        if by == 'key':
            self.f = os.open(fifo, os.O_RDWR)  # 読む側がいなくても開ける
        if by == 'boot':
            self.s = socket.create_connection(('127.0.0.1', ctl))

    def key(self, code, val):
        os.write(self.f, struct.pack('@llHHi', 0, 0, 1, code, val) + struct.pack('@llHHi', 0, 0, 0, 0, 0))

    def press(self, cmd, seq):
        print(f'    → {self.by}: {cmd}', flush=True)
        if self.by == 'page':
            r = urllib.request.Request(self.ui + 'cmd', json.dumps(dict(cmd=cmd, seq=seq)).encode(), {'Content-Type': 'application/json'})
            j = json.load(urllib.request.urlopen(r, timeout=3))
            if not j['ok']:
                print('      受け付けない:', j['msg'])
            return j['ok']
        if self.by == 'key':
            self.key(KEYS[cmd], 1)
            time.sleep(1.2 if cmd == 'end' else 0.05)
            self.key(KEYS[cmd], 0)
            return True
        if cmd in ('hit', 'miss', 'undo'):
            return False  # BOOT では押せない
        self.s.sendall(b'long\n' if cmd == 'end' else b'short\n')
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--plan', default='demo', choices=['demo', 'day3'])
    ap.add_argument('--by', default='page', choices=['page', 'key', 'boot'])
    ap.add_argument('--out', required=True)
    ap.add_argument('--misses', action='store_true')
    ap.add_argument('--from', dest='start', default='')
    ap.add_argument('--short', action='store_true')
    ap.add_argument('--reboot', action='store_true')
    ap.add_argument('--tau', default='0.04')
    ap.add_argument('--base', type=int, default=5800, help='使う口の番号（同時に流すときに分ける）')
    ap.add_argument('--limit', type=float, default=600)
    ap.add_argument('--until', default='', help='この段に入ったら終わる')
    ap.add_argument('--slip', type=float, default=0.0, help='座標合わせのあと、1m 走るごとに向きがこの度だけずれていくふり（測り直しで直るかを見る）')
    ap.add_argument('--room', default='', help='狭い部屋: 壁 r0,r1,f0,f1（床の m。機体は -0.689,1.826）。機体も画も、そこに壁がある')
    ap.add_argument('--unseen', action='store_true', help='--room の壁が、カメラには見えない（行ってみて当たる）')
    ap.add_argument('--hide', default='', help='座標合わせの何回目の画（0 から）で、ゴミ箱が人に隠れるか（例 1,2,3）')
    ap.add_argument('--rough', default='', help='粗い座標合わせになるはずなら、どうするか: go（このまま進む）・again（1 回やり直してから進む）')
    ap.add_argument('--card', default='', help='catch.py が書く所だけを、別のフォルダにする（空きの無いカードのふり。小さい tmpfs をいっぱいにして渡す）')
    ap.add_argument('--person', default='', help='demo の投げる段に出る人（gsim.py の筋書き。aside_throw・aside_block は、よけているあいだに投げる）')
    ap.add_argument('--far', default='', help='家が、オドメトリの原点から離れた所（x,y mm）にあるふり（--from と使う。2026-12-30 夜は 934,245）')
    ap.add_argument('--sim', default='', help='sim.py へ足す引数（例: "--one 15,3"）')
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    sim_p, ctl_p, ui_p = a.base, a.base + 1, a.base + 2
    ui, fifo, off = f'http://127.0.0.1:{ui_p}/', str(out / 'keys'), out / 'off'
    off.unlink(missing_ok=True)
    if a.by == 'key' and not os.path.exists(fifo):
        os.mkfifo(fifo)
    rec = f'rec:{REC / "t05-160813"}+{REC / "t06-160829"}'
    # カメラを開く順: 置く → 床 → （座標合わせは FakeIr）→ その先
    head = [] if a.start else ['person:empty', 'person:empty']
    seq = ';'.join(head + ['person:near_away' if a.start == 'gesture' else rec if a.plan == 'day3' else f"person:{a.person or 'demo'}"])
    if a.start:
        subprocess.run([sys.executable, 'gsim.py', 'prep', '--out', str(out)], cwd=HERE, check=True, env=dict(os.environ, PYTHONUTF8='1'))
    fake_ir, far = FAKE_IR, []
    if a.far:
        sys.path.insert(0, str(HERE))
        import rim
        cal = rim.Calib.load(out / 'calib.json')
        cal.scale = rim.SCALE
        cal.set(cal.home - cal.vec([float(x) for x in a.far.split(',')]), cal.phi)
        cal.save(out / 'calib.json')
        v = FAKE_IR.split(',')
        fake_ir, far = ','.join([*v[:3], *(repr(float(x)) for x in cal.c0), *v[5:]]), [f'--odo0={a.far}']
    card = Path(a.card or out)
    log = open(card / 'catch.txt', 'w', encoding='utf-8')
    env = dict(os.environ, PYTHONUTF8='1', PYTHONUNBUFFERED='1')
    sim = subprocess.Popen([sys.executable, 'sim.py', '--port', str(sim_p), '--ctl', str(ctl_p), '--boot', '1', '--tau', a.tau,
                            '--place=-0.689,1.826,90', *([f'--room={a.room}'] if a.room else []), *far, *a.sim.split()], cwd=HERE, stdout=open(out / 'sim.txt', 'w', encoding='utf-8'), env=env)
    time.sleep(1.0)
    cmd = [sys.executable, 'catch.py', 'session', '--plan', a.plan, '--port', f'socket://localhost:{sim_p}', '--manual', '--dir', str(card),
           '--log-dir', str(card / 'log'), '--ui-port', str(ui_p), '--floor-sec', '2', '--fake-seq', seq, f'--fake-ir={fake_ir}', '--shutdown-cmd',
           f'"{Path(sys.executable).as_posix()}" -c "open(\'{off.as_posix()}\', \'w\')"']
    if a.plan == 'day3':
        cmd += ['--look', str(out / 'look')]
    if a.start:
        cmd += ['--from', a.start, '--keep-calib']
    if a.slip:
        cmd += [f'--fake-slip={a.slip}']
    if a.by == 'key':
        cmd += ['--key-dev', fifo]
    if a.room or a.hide:
        cmd += [f"--fake-room={'' if a.unseen else a.room}" + (f';hide={a.hide}' if a.hide else '')]
    p = subprocess.Popen(cmd, cwd=HERE, stdout=log, stderr=subprocess.STDOUT, env=env)
    hands = Hands(a.by, ui, ctl_p, fifo)
    ok, seen_steps, stops, t0 = {}, [], [], time.monotonic()
    n_rough = 0
    done_seq, t_step, step, menus, marks, pic = None, 0.0, None, 0, 0, False
    want_stop = {'座標合わせ', '投げる'}  # 「投げる・呼ぶ」は、来て・離れて を見たあとの 2 回目で止める
    reboot = a.reboot
    try:
        while p.poll() is None and time.monotonic() - t0 < a.limit:
            time.sleep(0.15)
            try:
                s = json.load(urllib.request.urlopen(ui + 'state.json', timeout=3))
            except OSError:
                continue
            now = s['steps'][s['step']] if s['step'] >= 0 else None
            if a.until and now == a.until:
                ok[f'「{now}」まで進んだ'] = True
                break
            if now != step:
                step, t_step = now, time.monotonic()
                seen_steps.append(step)
                print(f'[{time.monotonic() - t0:5.0f}s] 段: {step}', flush=True)
            if s['seq'] != done_seq:
                print(f"[{time.monotonic() - t0:5.0f}s]   {s['kind']}: {s['do']} ／ {s['detail'][:90]}", flush=True)
            if s['image'] and not pic:
                try:
                    j = urllib.request.urlopen(ui + 'frame.jpg', timeout=3).read()
                    (out / 'place.jpg').write_bytes(j)
                    pic = True
                    continue
                except OSError:
                    continue
            if step in want_stop and s['armed'] and s['kind'] in ('wait', 'act') and time.monotonic() - t_step > 4:  # 動いている途中で「止める」
                want_stop.discard(step)
                hands.press('stop', s['seq'])
                t1 = time.monotonic()
                while time.monotonic() - t1 < 3:
                    s2 = json.load(urllib.request.urlopen(ui + 'state.json', timeout=3))
                    if not s2['armed'] and s2['kind'] == 'press':
                        break
                    time.sleep(0.02)
                else:
                    ok['止める（' + step + '）'] = False
                    continue
                ok['止める（' + step + '）'] = True
                stops.append(time.monotonic() - t1)
                time.sleep(1.8)
                continue
            if reboot and step in ('投げる', '投げる・呼ぶ') and s['armed'] and time.monotonic() - t_step > 6:
                reboot = False
                with socket.create_connection(('127.0.0.1', ctl_p)) as c:
                    c.sendall(b'reboot\n')
                print('    （機体の電源を入れ直したふり）', flush=True)
                time.sleep(0.5)
                continue
            if s['score'] and s['armed'] and s['kind'] == 'act' and time.monotonic() - t_step > 5 and a.by != 'boot' and s['seq'] != done_seq:
                seq0 = ['miss', 'undo'] + (['miss'] * 7 if a.misses else ['miss'] + ['hit'] * 14)
                hands.press(seq0[marks], s['seq'])
                marks, done_seq = marks + 1, s['seq']
                time.sleep(0.5)
                continue
            if s['seq'] == done_seq:
                if s['kind'] == 'act' and step in ('投げる・呼ぶ', '投げる') and not s['score'] and \
                        time.monotonic() - t_step > (43 if menus == 0 and not a.short else 8):
                    done_seq = None
                    hands.press('end', s['seq'])
                    t_step = time.monotonic()
                    time.sleep(1)
                elif s['kind'] == 'act' and s['score'] and a.by == 'boot' and time.monotonic() - t_step > 15:
                    hands.press('end', s['seq'])
                    time.sleep(1)
                continue
            if s['kind'] == 'press':
                if s['do'].startswith('終わり'):
                    menus += 1
                    want_stop.add('投げる・呼ぶ')
                    hands.press('next' if menus == 1 else 'end', s['seq'])
                    t_step = time.monotonic()
                else:
                    rough = s['labels']['next'] == 'このまま進む'
                    n_rough += rough
                    if not hands.press('end' if rough and a.rough == 'again' and n_rough == 1 else 'next', s['seq']):
                        continue
            elif s['kind'] == 'end':
                ok['終わりの知らせ（' + step + '）'] = True
                print('     ', s['score'], '／', s['detail'])
                hands.press('end', s['seq'])
            done_seq = s['seq']
        if a.until:
            ok.setdefault(f'「{a.until}」まで進んだ', False)
        else:
            ok['最後まで進んだ'] = p.poll() == 0
    finally:
        for q in (p, sim):
            if q.poll() is None:
                q.terminate()
    want = dict(go=1, again=2).get(a.rough, 0)
    ok[f'粗い座標合わせの問いが {want} 回'] = n_rough == want
    if a.reboot:
        ok['機体の電源を入れ直しても、座標合わせからやり直せた'] = seen_steps.count('座標合わせ') >= 2
    ok['段を全部通った'] = bool(a.start or a.until) or set(seen_steps) >= set({'demo': ['置く', '床を測る', '座標合わせ', '投げる・呼ぶ'], 'day3': [
        '置く', '床を測る', '座標合わせ', '投げる', '呼ぶ・離れて']}[a.plan])
    if not a.start:
        ok['置く段の画'] = pic
    if a.plan == 'demo' and not a.until:
        ok['Pi を切るコマンドが流れた'] = off.exists()
        ok['もう一度が効いた'] = menus >= 2
    txt = (card / 'catch.txt').read_text(encoding='utf-8')
    ok['エラーなし'] = 'Traceback' not in txt
    evs = [json.loads(x) for f in (keep.RAM if a.card else out / 'log').rglob('*-events.jsonl') for x in f.read_text(encoding='utf-8').splitlines()]
    # 目で見る LED: 機体へ届いた色が、段と動きに合っているか
    leds = [(int(x.split()[2]), 'いる' in x) for x in (out / 'sim.txt').read_text(encoding='utf-8').splitlines() if x.startswith('sim: LED ')]
    print('\nLED の移り変わり:', ' '.join(str(n) for n, _ in leds))
    got = {n for n, _ in leds}
    want = {1, 2} | ({3} if '投げる' in seen_steps or '投げる・呼ぶ' in seen_steps else set())
    kinds = {e['kind'] for e in evs if e['ev'] == 'gesture'}
    want |= ({5} if 'come' in kinds else set()) | ({6} if 'away' in kinds else set()) | ({4} if any(e['ev'] == 'track' for e in evs) else set())
    ok['LED の色が、段と動きに合っていた'] = want <= got and all(arm for n, arm in leds if n == 3) and (5 in got) <= ('come' in kinds)
    srcs = {e['src'] for e in evs if e['ev'] == 'press'}
    if a.person in ('aside_throw', 'aside_block'):  # よけた所にいるあいだの投げ
        g = [(e['perf_us'], e['state']) for e in evs if e['ev'] == 'g_state']
        away = [(t0, next((t for t, s in g if t > t0 and s == 'off'), 1 << 62)) for t0, s in g if s == 'aside']
        ran = [e for e in evs if e['ev'] == 'track' and any(a0 < e['perf_us'] < a1 for a0, a1 in away)]
        no = [e for e in evs if e['ev'] == 'way_no']
        miss = [e['miss'] for e in evs if e['ev'] == 'throw' and any(a0 < e['perf_us'] < a1 for a0, a1 in away)]
        print('\nよけているあいだの投げ: 走った', len(ran), '・道に人がいて行かなかった', len(no) > 0, '・ずれ m', [round(m, 3) for m in miss])
        ok['よけた所から受けに行った' if a.person == 'aside_throw' else '道に人がいるので、行かなかった'] = bool(ran) if a.person == 'aside_throw' else bool(no) and not ran
        ok['そのあと家へ戻れた'] = a.person == 'aside_block' or any(t1 < 1 << 62 for _, t1 in away)
    ok[f'操作は {a.by} だけ'] = srcs == {dict(page='ページ', key='キーボード', boot='BOOT')[a.by]}
    fix = [e for e in evs if e['ev'] == 'spot']
    if '投げる' in seen_steps or '投げる・呼ぶ' in seen_steps:
        used = [e for e in fix if e.get('used')]
        home = [1000 * sum(x * x for x in e['err']) ** 0.5 for e in used if e['where'] == 'home']
        print('\n位置の測り直し: 使った', len(used), '・合わない', sum(not e['ok'] for e in fix), '・直した mm', ' '.join(
            f"{e['where'][0]}{1000 * sum(x * x for x in e['err']) ** 0.5:.0f}" for e in used))
        ok['止まるたびに位置を測り直した'] = len(used) >= 1
        run = sum(e['n'] for e in evs if e['ev'] == 'track_end')
        print('走っているあいだに直した回数:', run)
        if a.slip:  # 動くたびに大きくずれる機体でも、走りながら（C が使えるとき）か、受けた所・家で見つけて直す。走りながら直せていれば、止まってから見るずれは小さい
            big = max((1000 * sum(x * x for x in e['err']) ** 0.5 for e in used), default=0)
            ok['ずれを見つけて直した'] = (run >= 5 and big < 30 if run else big > 5) and all(x < 200 for x in home)
    print('\n機体の動き:', ' '.join(f"{e['state']}({e['why']})" for e in evs if e['ev'] == 'g_state'))
    print('止めるを押してから画面が変わるまで:', ' '.join(f'{1000 * x:.0f}ms' for x in stops))
    for k, v in ok.items():
        print('○' if v else '×', k)
    return 0 if all(ok.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
