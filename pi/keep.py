"""動かした記録で SD カードをいっぱいにしない（標準ライブラリだけ）。Pi に入れた版の名前も、ここで見る。

- 記録は ~/trashbox/log/demo/ だけに書く。合わせて KEEP_MB・KEEP_N 個まで。カードの空きが FREE_MB より少なければ、もっと減らす。
  消すのは、このフォルダの中の古い物だけ。手で流して取った記録（~/trashbox/log/・thr/・look/）には触らない。
- 1 つのファイルは proto.Later.CAP までで、あふれたら古いほうの半分を捨てる（始めたまま何日置いても増え続けない）。
- それでも空きが無いとき（ほかの物でいっぱい）は、メモリの上のフォルダに書いて動く。記録は電源を切ると消えるが、動かすことはできる。

python3 keep.py [フォルダ]    いまの大きさと、カードの空きを出す（消さない）
python3 keep.py test          一時フォルダで、上限の決まりを試す（Pi か WSL）
"""
import builtins
import hashlib
import os
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
KEEP_MB, KEEP_N, FREE_MB = 300, 400, 500  # 記録は 1 時間に 26MB ほど（2026-12-30 の実測）なので、10 時間ぶんあまり
NEED_MB = 60  # 床・座標合わせと、次の記録を書くのに要る空き
RAM = Path('/dev/shm/trashbox')


def print_safe(*a, **k):
    """print と同じ。カードがいっぱいで書けなくても止まらない（自分で動く形では、画面の代わりにカードへ書いている）。"""
    try:
        builtins.print(*a, **k)
    except OSError:
        pass


def free_mb(d):
    return shutil.disk_usage(d).free / 1e6


def files(d):
    """d の中のファイルを、古い順に (更新時刻, 大きさ, 所)。"""
    out = []
    for p in Path(d).iterdir():
        try:
            if p.is_file():
                s = p.stat()
                out.append((s.st_mtime, s.st_size, p))
        except OSError:
            pass
    return sorted(out, key=lambda q: (q[0], q[2].name))


def tidy(d, keep_mb=KEEP_MB, keep_n=KEEP_N, free=FREE_MB, hold=''):
    """記録のフォルダ d を、上限までに減らす。hold で始まる名前（いま書いている記録）は消さない。戻り値: 消した数。"""
    d = Path(d)
    if d.name != 'demo':  # 取り違えて、家の記録を消さないように
        raise ValueError(f'記録のフォルダではない: {d}')
    F = files(d)
    size, n, k = sum(q[1] for q in F), len(F), 0
    for _, s, p in F:
        if size <= keep_mb * 1e6 and n <= keep_n and free_mb(d) >= free:
            break
        if hold and p.name.startswith(hold):
            continue
        try:
            p.unlink()
        except OSError:
            continue
        size, n, k = size - s, n - 1, k + 1
    return k


def places(work, log):
    """始めに 1 回: (床と座標合わせを書く所, 記録を書く所, 知らせる文)。カードに書けなければ、メモリの上。"""
    log = Path(log) / 'demo'
    try:
        log.mkdir(parents=True, exist_ok=True)
        tidy(log)
        p = log / '.try'
        p.write_bytes(b'x' * 4096)
        p.unlink()
        if free_mb(log) >= NEED_MB:
            return Path(work), log, ''
    except OSError:
        pass
    (RAM / 'demo').mkdir(parents=True, exist_ok=True)
    try:
        shutil.copy(Path(work) / 'floor.json', RAM / 'floor.json')  # 前に求めた、Depth の距離のずれ
    except OSError:
        pass
    return RAM, RAM / 'demo', 'SD カードに空きが無い。記録を残さずに動く（電源を切ると、記録は消える）'


def version(d=HERE):
    """Pi に入れた版の名前（deploy.sh が書く VERSION）。入れたあとに中身が変わっていれば、そう付ける。無ければ空。"""
    try:
        name = (d / 'VERSION').read_text(encoding='utf-8').strip()
        for ln in (d / 'MD5').read_text(encoding='utf-8').splitlines():
            h, f = ln.split(maxsplit=1)
            if hashlib.md5((d / f.lstrip('*')).read_bytes()).hexdigest() != h:
                return f'{name}（変更あり: {f.lstrip("*")}）'
        return name
    except (OSError, ValueError):
        return ''


def test():
    import tempfile
    import time
    import proto
    ok = []

    def say(good, text):
        ok.append(good)
        print('○' if good else '×', text)

    with tempfile.TemporaryDirectory() as t:
        d = Path(t) / 'demo'
        d.mkdir()
        for i in range(30):
            (d / f'a{i:02d}').write_bytes(b'x' * 1000000)
            os.utime(d / f'a{i:02d}', (i, i))
        say(tidy(d, 10, 400, 0) == 20 and min(p.name for p in d.iterdir()) == 'a20', '古い順に、上限まで消す')
        say(tidy(d, 3, 400, 0, hold='a20') == 7 and (d / 'a20').exists(), 'いま書いている記録は残す')
        try:
            tidy(d.parent)
            say(False, 'ほかのフォルダは消さない')
        except ValueError:
            say(True, 'ほかのフォルダは消さない')
        cap, proto.Later.CAP = proto.Later.CAP, 2000
        f = proto.Later(open(str(d / 'x.csv'), 'w', newline=''))
        f.write('head\r\n')
        for i in range(300):
            f.write(f'{i},aaaaaaaaaaaaaaaa\r\n')
            time.sleep(0.0003)
        f.close()
        proto.Later.CAP = cap
        new, old = (d / 'x.csv').read_bytes(), (d / 'x.csv.old').read_bytes()
        say(new.startswith(b'head') and new.rstrip().endswith(b'299,aaaaaaaaaaaaaaaa') and max(len(new), len(old)) < 4500, '1 つのファイルの上限（見出しと、新しいほうを残す）')
        if os.path.exists('/dev/full'):
            f = proto.Later(open('/dev/full', 'w'))
            f.write('x' * 100000)
            time.sleep(0.3)
            f.write('y')
            time.sleep(0.2)
            say(f.f is None and f.th.is_alive(), 'カードに書けなくなっても止まらない')
            f.close()
    return 0 if all(ok) else 1


if __name__ == '__main__':
    if sys.argv[1:] == ['test']:
        sys.exit(test())
    d = Path(os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/trashbox/log/demo'))
    if d.is_dir():
        F = files(d)
        print(f'{d}: {len(F)} 個、{sum(q[1] for q in F) / 1e6:.0f}MB（上限 {KEEP_MB}MB・{KEEP_N} 個）')
    print(f'カードの空き {free_mb(d if d.is_dir() else Path.home()) / 1000:.1f}GB。版: {version() or "（名前なし）"}')
