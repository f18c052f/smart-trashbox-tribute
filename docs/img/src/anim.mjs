// 身ぶりの動く絵。node anim.mjs <一時フォルダ> でコマを並べた SVG と sheets.json を書き、anim.py が ../come.gif にする
import { writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { inset } from './hand.mjs';
const W = 720, H = 520, FPS = 12.5, COLS = 10;
let S, A, B, OX, OY; // 縮尺と見る向き（side なら横から、でなければ斜め前の上から）
const view = side => { [S, A, B, OX, OY] = side ? [205, 0.35, 0.3, 200, 390] : [178, 0.92, 0.62, 350, 312]; };
const pr = ([x, y, z]) => [OX + S * (x * Math.cos(A) - y * Math.sin(A)), OY + S * (-z * Math.cos(B) + (x * Math.sin(A) + y * Math.cos(A)) * Math.sin(B))];
const sm = (t, a, b) => { const x = Math.min(1, Math.max(0, (t - a) / (b - a))); return x * x * (3 - 2 * x); };
const mix = (p, q, k) => p.map((v, i) => v + (q[i] - v) * k);
const line = (P, c, w) => `<polyline points="${P.map(p => pr(p).map(v => v.toFixed(1)).join()).join(' ')}" fill="none" stroke="${c}" stroke-width="${w}" stroke-linecap="round" stroke-linejoin="round"/>`;
const SH = [0, 0.2, 1.38], LEN = 0.62, rest = [0.05, 0.27, 0.78], chest = [0.2, 0.08, 1.27];
const dir = (az, el) => [SH[0] + LEN * Math.cos(el) * Math.cos(az), SH[1] + LEN * Math.cos(el) * Math.sin(az), SH[2] + LEN * Math.sin(el)];
const aim = bx => [Math.atan2(-0.2, bx), Math.atan2(0.3 - SH[2], Math.hypot(bx, 0.2))];
function elbow(T) { // 上腕 0.31・前腕 0.33。ひじは下・外へ
  const v = T.map((a, i) => a - SH[i]), d = Math.min(Math.hypot(...v), 0.639), u = v.map(a => a / Math.hypot(...v));
  const a = (0.31 ** 2 - 0.33 ** 2 + d * d) / (2 * d), h = Math.sqrt(Math.max(0, 0.31 ** 2 - a * a)), q = [-0.5, 0.3, -1], k = q[0] * u[0] + q[1] * u[1] + q[2] * u[2];
  const p = q.map((b, i) => b - k * u[i]), n = Math.hypot(...p);
  return SH.map((s, i) => s + u[i] * a + p[i] / n * h);
}
const ell = (p, rx, ry, f, o = '') => { const [x, y] = pr(p); return `<ellipse cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" rx="${rx * S}" ry="${ry * S}" fill="${f}" ${o}/>`; };
function bin(x, g) {
  const c = g ? '#dee2e6' : '#2b2f33', [x0, y0] = pr([x, 0, 0.1]), [x1, y1] = pr([x, 0, 0.37]), r = 0.1 * S, R = 0.135 * S, k = Math.sin(B);
  return ell([x, 0, 0.05], 0.17, 0.17 * k + 0.03, g ? '#e9ecef' : '#868e96') + `<path d="M${x1 - R},${y1} L${x0 - r},${y0} A${r},${r * k} 0 0 0 ${x0 + r},${y0} L${x1 + R},${y1} z" fill="${c}"/>` + ell([x, 0, 0.37], 0.135, 0.135 * k, g ? '#f1f3f5' : '#495057', `stroke="${c}" stroke-width="4"`);
}
function man(T, pointing) {
  const b = '#4a6580', E = elbow(T), v = T.map((a, i) => a - E[i]), n = Math.hypot(...v), P = k => T.map((a, i) => a + v[i] / n * k);
  return line([[0, -0.21, 1.36], [0.02, -0.27, 1.05], [0.05, -0.25, 0.78]], '#3b5168', 19)
    + line([[0, -0.09, 0.03], [0, -0.09, 0.88]], '#3b5168', 25) + line([[0, 0.09, 0.03], [0, 0.09, 0.88]], b, 25)
    + line([[0, -0.1, 0.92], [0, -0.1, 1.32], [0, 0.1, 1.32], [0, 0.1, 0.92], [0, -0.1, 0.92], [0, 0.1, 1.32]], b, 34)
    + ell([0.02, 0, 1.62], 0.105, 0.125, b) + ell([0.12, 0.02, 1.61], 0.022, 0.022, '#fff')
    + line([SH, E, T], '#e8590c', 18) + (pointing ? line([T, P(0.13)], '#a0522d', 10) + line([T, P(0.13)], '#ffd8b5', 6) : '') + ell(T, 0.05, 0.05, '#ffd8b5', 'stroke="#a0522d" stroke-width="2"');
}
const ring = (T, k) => { if (k <= 0 || k >= 1) return ''; const [x, y] = pr(T), R = 30, a = 2 * Math.PI * k - Math.PI / 2; return `<path d="M${x},${y - R} A${R},${R} 0 ${k > 0.5 ? 1 : 0} 1 ${x + R * Math.cos(a)},${y + R * Math.sin(a)}" fill="none" stroke="#1971c2" stroke-width="7"/>`; };
const cam = () => { const [x, y] = pr([0.45, 1.05, 0]); return `<rect x="${x - 22}" y="${y - 12}" width="44" height="24" rx="5" fill="#5f3dc4"/><rect x="${x - 8}" y="${y - 20}" width="16" height="9" fill="#5f3dc4"/><text x="${x + 32}" y="${y + 8}" font-size="19" font-weight="bold" fill="#5f3dc4">カメラ</text>`; };
const can = p => { const [x, y] = pr(p); return `<rect x="${x - 8}" y="${y - 13}" width="16" height="26" rx="4" fill="#f59f00"/>`; };
const trail = P => P.length < 2 ? '' : `<polyline points="${P.map(p => pr(p).map(v => v.toFixed(1)).join()).join(' ')}" fill="none" stroke="#ffa94d" stroke-width="12" stroke-linecap="round" stroke-linejoin="round" opacity="0.65"/>`;
const HOME = 1.45, NEAR = 0.5, over = dir(-0.25, -0.75);
const point = bx => dir(...aim(bx)), swept = (bx, k, up = 0) => { const [a, e] = aim(bx); return dir(a + (1.4 - a) * k, e + up * k); };
const rot = 38;
const clips = {
  come: { title: 'ゴミ箱を呼ぶ', move: [2.2, 2.7], sec: 7.6, f(t) {
    const T = t < 2.2 ? mix(rest, point(HOME), sm(t, 0.3, 0.8)) : t < 5.3 ? mix(mix(point(HOME), chest, sm(t, 2.2, 2.7)), rest, sm(t, 3.4, 3.9)) : mix(rest, over, sm(t, 5.4, 5.9));
    const bx = HOME + (NEAR - HOME) * sm(t, 3.0, 5.3), drop = sm(t, 6.1, 6.45);
    const c = t < 2.2 ? '① 人さし指でゴミ箱を指して、1 秒止める' : t < 3.2 ? '② その手を、胸元へ引き寄せる' : t < 5.4 ? '③ ゴミ箱がゆっくり近づいてくる' : '④ 目の前（約 50cm）で止まるので、ゴミを入れる';
    return { T, bx, pt: t > 0.5 && t < 2.3, ring: (t - 0.9) / 1.2, c, can: t > 5.4 && drop < 1 ? mix(mix(T, [NEAR, 0, T[2] - 0.08], 0.8), [NEAR, 0, 0.36], drop) : null, hand: t < 2.2 ? ['point', rot, '人さし指で指す'] : t < 3.4 ? ['fist', 0, '手前へ引く', -1] : null };
  } },
};
const out = process.argv[2], info = [];
for (const [name, k] of Object.entries(clips)) {
  view(name === 'come');
  const n = Math.round(k.sec * FPS), rows = Math.ceil(n / COLS), g = [];
  for (let i = 0; i < n; i++) {
    const t = i / FPS, s = k.f(t), tr = [];
    if (k.move && t > k.move[0] && t < k.move[1] + 0.7) for (let q = k.move[0]; q <= Math.min(t, k.move[1]); q += 0.02) tr.push(k.f(q).T);
    const b = bin(s.bx), h = s.hand;
    g.push(`<svg x="${(i % COLS) * W}" y="${Math.floor(i / COLS) * H}" width="${W}" height="${H}" viewBox="0 0 ${W} ${H}"><rect width="${W}" height="${H}" fill="#f8f9fa"/>
<text x="24" y="48" font-size="34" font-weight="bold" fill="#212529">${k.title}</text>${s.cam ? cam() : ''}${ell([0, 0, 0], 0.26, 0.12, '#dfe3e8')}${b}${s.can ? can(s.can) : ''}${trail(tr)}${man(s.T, s.pt)}${ring(s.T, s.ring)}
${h ? inset(600, 120, 88, h[0], h[1], h[2], h[3]) : ''}<rect y="${H - 58}" width="${W}" height="58" fill="#212529"/><text x="${W / 2}" y="${H - 20}" font-size="26" font-weight="bold" fill="#fff" text-anchor="middle">${s.c}</text></svg>`);
  }
  writeFileSync(join(out, `${name}.svg`), `<svg xmlns="http://www.w3.org/2000/svg" width="${COLS * W}" height="${rows * H}" font-family="'Yu Gothic UI','Meiryo',sans-serif">${g.join('')}</svg>`);
  info.push({ name, n, cols: COLS, rows, w: W, h: H, ms: 1000 / FPS });
}
writeFileSync(join(out, 'sheets.json'), JSON.stringify(info));
