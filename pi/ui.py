"""Pi が出す状態のページ（標準ライブラリだけ）。

同じネットワークのスマホで `http://<Pi の IP アドレス>:8081/` を開く。Wi-Fi が無くても、Pi につないだ画面に `http://localhost:8081/` が自分で出る（autostart/）。
いますること（大きな字）、操作のボタン、段、機体の様子、結果、最近の出来事を出し、0.5 秒ごとに `/state.json` を読み直す。
ボタンは POST `/cmd`（ctl.py の press へ）。同じことはキーボードと BOOT でもできる。置く段ではカメラの画（`/frame.jpg`、place.py）も出す。
指示が変わると音を鳴らす（スマホでは「音を出す」を一度押したあと。ブラウザは押すまで音を出させない）。ほかのプログラムも `/state.json` を読める。
ページは外のもの（字の形・部品など）を読みに行かない。Wi-Fi が無くても同じに動く。
"""
import json
import socketserver
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import keep

N_LOG = 14
N_RESULT = 40


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def server_bind(self):
        """もとの形は、ここで自分の名前を DNS に聞く（getfqdn）。Wi-Fi が無いと長く待つことがあるので、聞かない。"""
        socketserver.TCPServer.server_bind(self)
        self.server_name, self.server_port = 'localhost', self.server_address[1]


def wifi_text():
    """Pi が Wi-Fi につながっているか（本当に Wi-Fi なしで動いているかを、画面で見るため）。"""
    try:
        with open('/sys/class/net/wlan0/operstate') as f:
            return 'Wi-Fi につながっている' if f.read().strip() == 'up' else 'Wi-Fi なし'
    except OSError:
        return 'Wi-Fi なし'


class UI:
    def __init__(self, port=8081, title='06 結合'):
        self.port = port
        self.lock = threading.Lock()
        self.s = dict(title=title, steps=[], step=-1, kind='wait', do='準備中', detail='', seq=0, results=[], log=[],
                      labels=dict(next='始める・次へ', end='この段を終える'), score=None, image='')
        self.robot_fn = None  # 機体の様子の 1 行を返す関数
        self.over = None  # 割り込みの指示（中継役が切れたときなど）。解くまで、いつもの指示の代わりに出す
        self.ver = ''  # Pi に入れた版の名前（keep.version）
        self.srv = None
        self.press = None  # ボタン: press(操作, 出どころ) → (受け付けたか, 言葉)
        self.armed_fn = None  # 機体が始めているか（「止める」を目立たせる）
        self.frame_fn = None  # カメラの画（JPEG のバイト列か None）

    # ---- 書き込む ----
    def set_steps(self, steps):
        with self.lock:
            self.s['steps'] = list(steps)

    def step(self, i):
        with self.lock:
            self.s['step'] = i

    def do(self, kind, text, detail=''):
        """いますること。kind: press（「始める・次へ」を押す）・end（「この段を終える」を押す）・act（人が何かする）・
        wait（待つ）・warn（困った）・done（終わり）。"""
        with self.lock:
            if (kind, text, detail) != (self.s['kind'], self.s['do'], self.s['detail']):
                if (kind, text) != (self.s['kind'], self.s['do']):
                    self.s['seq'] += 1  # 指示が変わった（ページが音を鳴らす）
                self.s.update(kind=kind, do=text, detail=detail)

    def detail(self, text):
        with self.lock:
            self.s['detail'] = text

    def labels(self, next='始める・次へ', end='この段を終える'):
        with self.lock:
            self.s['labels'] = dict(next=next, end=end)

    def score(self, d):
        """入った・外れた の数（None なら、ボタンごと出さない）。"""
        with self.lock:
            self.s['score'] = d

    def image(self, caption, fn=None):
        """カメラの画と、その説明を出す（caption が空なら出さない）。"""
        with self.lock:
            self.s['image'], self.frame_fn = caption, fn

    def interrupt(self, kind, text, detail=''):
        """いつもの指示の上に出す（いつもの指示は裏で変わり続け、release で戻る）。"""
        with self.lock:
            self.over = (kind, text, detail)
            self.s['seq'] += 1

    def release(self):
        with self.lock:
            if self.over:
                self.over = None
                self.s['seq'] += 1  # 戻った指示でも音を鳴らす

    def result(self, text, warn=False):
        with self.lock:
            self.s['results'] = (self.s['results'] + [('⚠ ' if warn else '') + text])[-N_RESULT:]

    def log(self, text):
        with self.lock:
            self.s['log'] = (self.s['log'] + [time.strftime('%H:%M:%S ') + text])[-N_LOG:]

    def state(self):
        with self.lock:
            d = dict(self.s)
            if self.over:
                d['kind'], d['do'], d['detail'] = self.over
        try:
            d['robot'] = self.robot_fn() if self.robot_fn else ''
        except Exception as e:  # 様子を作るところで失敗しても、ページは出し続ける
            d['robot'] = f'（様子を出せない: {e.__class__.__name__}）'
        d['armed'] = bool(self.armed_fn and self.armed_fn())
        d['net'] = wifi_text() + ('・版 ' + self.ver if self.ver else '')
        d['now'] = time.strftime('%H:%M:%S')
        return d

    def command(self, body):
        """ページのボタン。前の指示を見て押したもの（seq が違う）は、始める・終える では受け付けない。止める はいつでも受ける。"""
        try:
            q = json.loads(body)
            cmd, seq = str(q['cmd']), q.get('seq')
        except (ValueError, KeyError, TypeError):
            return False, '読めない'
        with self.lock:
            now = self.s['seq']
        if cmd in ('next', 'end') and seq != now:
            return False, '画面が変わったところだったので、受け付けなかった。もう一度見てから押す'
        return self.press(cmd, 'ページ') if self.press else (False, 'まだ準備中')

    # ---- 出す ----
    def start(self):
        if not self.port:
            return False
        ui = self

        class H(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.startswith('/state.json'):
                    self.reply(json.dumps(ui.state(), ensure_ascii=False).encode('utf-8'), 'application/json; charset=utf-8')
                elif self.path in ('/', '/index.html'):
                    self.reply(PAGE.encode('utf-8'), 'text/html; charset=utf-8')
                elif self.path.startswith('/frame.jpg'):
                    fn = ui.frame_fn
                    jpg = fn() if fn else None
                    if jpg:
                        self.reply(jpg, 'image/jpeg')
                    else:
                        self.send_error(404)
                else:
                    self.send_error(404)

            def do_POST(self):
                # JSON だけ受ける（よそのページのフォームから押せないように）
                n = int(self.headers.get('Content-Length') or 0)
                if self.path != '/cmd' or not 0 < n < 1000 or 'json' not in (self.headers.get('Content-Type') or ''):
                    self.send_error(400)
                    return
                ok, msg = ui.command(self.rfile.read(n))
                self.reply(json.dumps(dict(ok=ok, msg=msg), ensure_ascii=False).encode('utf-8'), 'application/json; charset=utf-8')

            def reply(self, body, ctype):
                self.send_response(200)
                self.send_header('Content-Type', ctype)
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *a):
                pass

        for k in range(4):  # 前のプログラムが終わりきるまで、少し待つ
            try:
                self.srv = Server(('0.0.0.0', self.port), H)
                break
            except OSError as e:
                err = e
                time.sleep(1.0)
        else:
            keep.print_safe(f'状態のページを出せない（{err}）。ページなしで続ける', flush=True)
            return False
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        return True

    def stop(self):
        if self.srv:
            self.srv.shutdown()
            self.srv.server_close()
            self.srv = None


PAGE = """<!doctype html>
<html lang="ja" translate="no"><head><meta charset="utf-8"><meta name="google" content="notranslate"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>06 結合</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;background:#111;color:#eee}
#steps{display:flex;gap:4px;padding:5px;flex-wrap:wrap}
#steps span{padding:2px 7px;border-radius:4px;background:#333;font-size:.85em}
#steps span.on{background:#fff;color:#000;font-weight:bold}
#do{font-size:2.1em;font-weight:bold;padding:.4em;text-align:center;line-height:1.25}
.press,.end{background:#1565c0}.act{background:#2e7d32}.wait{background:#424242}.warn{background:#bf360c}.done{background:#6a1b9a}
#detail{font-size:1.15em;padding:.45em .8em;text-align:center;line-height:1.45}
.row{display:flex;gap:8px;padding:4px 8px}
.row button{flex:1;min-height:64px;font-size:1.15em;font-weight:bold;border:0;border-radius:8px;background:#37474f;color:#fff;padding:.3em;
 touch-action:manipulation}
.row button small{display:block;font-weight:normal;font-size:.66em;opacity:.85;margin-top:3px}
.row button:disabled{opacity:.35}
#b_next.hot,#b_end.hot{background:#1e88e5;outline:3px solid #fff}
#b_stop{background:#8e2424}#b_stop.hot{background:#e53935}
#b_end.sure{background:#f9a825;color:#000}
#b_hit{background:#2e7d32}#b_miss{background:#5d4037}#b_undo{flex:.5;min-height:0}
#score{font-size:1.3em;text-align:center;padding:.2em}
#msg{text-align:center;color:#ffcc80;min-height:1.3em}
#pic{text-align:center;padding:4px 8px}
#pic img{max-width:100%;max-height:62vh}
.box{padding:.45em .8em;border-top:1px solid #333}
h3{margin:.15em 0 .3em;font-size:.95em;color:#999}
#results div{padding:1px 0}
#log{font-family:monospace;font-size:.78em;white-space:pre-wrap;color:#bbb}
#conn{padding:4px 8px;font-size:.95em;display:none;background:#b71c1c}
#snd{font-size:1em;padding:.45em .9em}
@media (min-width:1000px) and (min-height:600px){body{font-size:clamp(16px,2.8vh,44px)}#pic img{max-height:42vh}}  /* つないだ画面: 投げる所（2m ほど）から読める大きさ */
@media (max-height:560px){body{font-size:13px}.row button{min-height:48px}#pic{padding:0}#pic img{max-height:58vh}}
</style></head><body>
<div id="conn"></div>
<div id="steps"></div>
<div id="do" class="wait">読み込み中</div>
<div id="detail"></div>
<div id="scorebox" style="display:none">
 <div id="score"></div>
 <div class="row"><button id="b_hit">○ 入った<small>キーボード O</small></button><button id="b_miss">× 外れた<small>キーボード X</small></button>
 <button id="b_undo">1 つ戻す<small>Backspace</small></button></div>
</div>
<div class="row">
 <button id="b_next"><span id="l_next"></span><small>Enter ／ BOOT を短く</small></button>
 <button id="b_end"><span id="l_end"></span><small>E を 1 秒 ／ BOOT を 3 秒</small></button>
 <button id="b_stop">止める<small>スペース ／ 動いているとき BOOT を短く</small></button>
</div>
<div id="msg"></div>
<div id="pic" style="display:none"><div id="cap"></div><img id="img" alt=""></div>
<div class="box"><h3>機体</h3><div id="robot"></div>
<small>「止める」が効かないとき: Pi から中継役の USB を抜く、または機体の SW1 を切る</small></div>
<div class="box"><h3>結果</h3><div id="results"></div></div>
<div class="box"><h3>最近の出来事</h3><div id="log"></div></div>
<div class="box"><button id="snd">音を出す（指示が変わったら鳴らす）</button> <span id="now"></span></div>
<script>
let seq = -1, ac = null, fails = 0, sure = 0, hasPic = false;
const $ = id => document.getElementById(id), old = {};
function sound() {
  ac = ac || new (window.AudioContext || window.webkitAudioContext)();
  ac.resume(); if (ac.state === 'running') $('snd').textContent = '音を出す: 入れた';
}
$('snd').onclick = () => { sound(); beep(); $('snd').textContent = '音を出す: 入れた'; };
const HERE = ['localhost', '127.0.0.1'].includes(location.hostname);  // Pi につないだ画面
if (HERE) try { sound(); } catch (e) {}
function beep() {
  if (!ac || ac.state !== 'running') return;
  const o = ac.createOscillator(), g = ac.createGain();
  o.frequency.value = 880; g.gain.value = 0.25; o.connect(g); g.connect(ac.destination);
  o.start(); o.stop(ac.currentTime + 0.25);
}
function esc(s) { return String(s).replace(/[&<>]/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;'}[c])); }
function put(id, v, html) {  // 変わったときだけ書き換える（Pi の画面で、描き直しに力を使わない）
  if (old[id] === v) return;
  old[id] = v;
  if (html) $(id).innerHTML = v; else $(id).textContent = v;
}
async function send(cmd) {
  try {
    const r = await fetch('/cmd', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({cmd, seq})});
    const j = await r.json();
    put('msg', j.ok ? '' : j.msg);
  } catch (e) { put('msg', '届かなかった。キーボードか BOOT で押す'); }
  $('b_' + cmd).blur();
}
for (const c of ['next', 'stop', 'hit', 'miss', 'undo']) $('b_' + c).onclick = () => send(c);
$('b_end').onclick = () => {
  if (Date.now() < sure) { sure = 0; send('end'); } else { sure = Date.now() + 4000; setTimeout(() => { if (Date.now() >= sure) paint(); }, 4100); }
  paint();
};
let last = null;
function paint() {
  if (!last) return;
  const s = last, on = Date.now() < sure;
  put('l_next', s.labels.next); put('l_end', on ? 'もう一度押す' : s.labels.end);
  $('b_next').disabled = s.kind !== 'press'; $('b_next').className = s.kind === 'press' ? 'hot' : '';
  $('b_end').className = on ? 'sure' : s.kind === 'end' ? 'hot' : '';
  $('b_stop').className = s.armed ? 'hot' : '';
}
async function tick() {
  try {
    const r = await fetch('/state.json', {cache: 'no-store'});
    const s = await r.json();
    fails = 0; $('conn').style.display = 'none';
    if (s.seq !== seq) { if (seq >= 0) { beep(); if (navigator.vibrate) navigator.vibrate(200); } seq = s.seq; sure = 0; put('msg', ''); }
    last = s;
    put('do', s.do); if ($('do').className !== s.kind) $('do').className = s.kind;
    put('detail', s.detail);
    put('steps', s.steps.map((x, i) => `<span class="${i == s.step ? 'on' : ''}">${i + 1}. ${esc(x)}</span>`).join(''), 1);
    $('scorebox').style.display = s.score ? '' : 'none';
    if (s.score) put('score', s.score);
    paint();
    hasPic = !!s.image; $('pic').style.display = hasPic ? '' : 'none'; put('cap', s.image, 1);
    put('robot', s.robot || '');
    put('results', s.results.slice().reverse().map(x => `<div>${esc(x)}</div>`).join(''), 1);
    put('log', s.log.join('\\n'));
    put('now', 'Pi の時計 ' + s.now + '・' + s.net);
  } catch (e) {
    if (++fails > 3) {
      $('conn').textContent = HERE ? 'プログラムが動いていない（起動しているところか、Pi を切っているところ）'
        : 'Pi のプログラムとつながっていない（終わったか、Wi-Fi が届いていない）。下は最後に読めた様子';
      $('conn').style.display = 'block';
    }
  }
  setTimeout(tick, 500);
}
let pk = 0;
function pic() {  // 前の 1 枚が届いてから次を頼む
  if (!hasPic) { setTimeout(pic, 500); return; }
  $('img').src = '/frame.jpg?' + (++pk);
}
$('img').onload = () => setTimeout(pic, 200);
$('img').onerror = () => setTimeout(pic, 1000);
tick(); pic();
</script></body></html>
"""
