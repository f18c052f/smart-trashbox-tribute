// 身ぶりの説明の絵。node gestures.mjs で ../gestures.svg を書き出す。
// 寸法は本物に合わせる: 人 1.7m、腕 0.65m、ゴミ箱のてっぺん 0.37m。1m = S px
import { writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { inset } from './hand.mjs';

const S = 150, W = 1200, PW = 376, GAP = 16, M = 20;
const C = { body: '#4a6580', ghost: '#c3ced9', arm: '#e8590c', ghostArm: '#f6c3a5', bin: '#2b2f33', floor: '#b8b0a4', move: '#1971c2', ok: '#2b8a3e', ng: '#c92a2a', text: '#212529', sub: '#5c636a' };
const out = [];
const add = s => out.push(s);
const text = (x, y, s, size = 22, o = {}) => add(`<text x="${x}" y="${y}" font-size="${size}" fill="${o.fill || C.text}" text-anchor="${o.anchor || 'middle'}"${o.bold ? ' font-weight="bold"' : ''}>${s}</text>`);
const line = (p, col, w, o = '') => add(`<polyline points="${p.map(q => q.map(v => v.toFixed(1)).join(',')).join(' ')}" fill="none" stroke="${col}" stroke-width="${w}" stroke-linecap="round" stroke-linejoin="round" ${o}/>`);
const arrow = (d, col = C.move, w = 6) => add(`<path d="${d}" fill="none" stroke="${col}" stroke-width="${w}" marker-end="url(#${col === C.arm ? 'ha' : 'hm'})"/>`);

function panel(x, y, h, cap, badge) {
  add(`<rect x="${x}" y="${y}" width="${PW}" height="${h}" rx="12" fill="#fff" stroke="#ced4da" stroke-width="2"/>`);
  cap.forEach((s, i) => text(x + PW / 2, y + h - 16 - 28 * (cap.length - 1 - i), s, i ? 19 : 21, { bold: !i, fill: i ? C.sub : C.text }));
  if (badge) { const ok = badge === 'ok'; add(`<circle cx="${x + 34}" cy="${y + 34}" r="20" fill="${ok ? C.ok : C.ng}"/>`); text(x + 34, y + 43, ok ? '○' : '×', 26, { fill: '#fff', bold: true }); }
}

// 横から見た人（右向き）。px は胴の軸の x、fy は床の y。arm は肩からの [前, 高さ] の点（m）
function person(px, fy, arm, o = {}) {
  const b = o.ghost ? C.ghost : C.body, d = o.left ? -1 : 1, P = (f, h) => [px + d * f * S, fy - h * S];
  line(o.walk ? [P(-0.24, 0.04), P(-0.06, 0.45), P(0, 0.88), P(0.12, 0.46), P(0.24, 0.02)] : [P(-0.05, 0.02), P(-0.03, 0.45), P(0, 0.88), P(0.05, 0.45), P(0.06, 0.02)], b, 17);
  line([P(0, 0.9), P(0, 1.36)], b, 32);
  const [hx, hy] = P(0.02, 1.6);
  add(`<circle cx="${hx}" cy="${hy}" r="18" fill="${b}"/>`);
  line([[hx + d * 17, hy - 2], [hx + d * 23, hy + 3]], b, 6); // 鼻（向き）
  if (arm) line([[0, 1.34], ...arm].map(q => P(...q)), o.armCol || C.arm, 13);
}
function bin(cx, fy, o = {}) {
  const c = o.ghost ? '#d5d8db' : C.bin, k = o.ghost ? '#e3e5e7' : '#868e96';
  add(`<rect x="${cx - 0.17 * S}" y="${fy - 0.11 * S}" width="${0.34 * S}" height="${0.055 * S}" rx="3" fill="${k}"/>`);
  for (const w of [-0.11, 0.11]) add(`<circle cx="${cx + w * S}" cy="${fy - 0.035 * S}" r="${0.035 * S}" fill="${k}"/>`);
  add(`<path d="M${cx - 0.13 * S},${fy - 0.37 * S} h${0.26 * S} l${-0.03 * S},${0.26 * S} h${-0.2 * S} z" fill="${c}"/>`);
}
const floor = (x, fy) => line([[x + 14, fy], [x + PW - 14, fy]], C.floor, 4);
const can = (x, y) => add(`<rect x="${x - 6}" y="${y - 10}" width="12" height="20" rx="3" fill="#f59f00"/>`);
const POINT = [[0.5, 0.94]], CHEST = [[-0.1, 1.08], [0.2, 1.22]], REST = [[-0.02, 1.02], [0.03, 0.74]];

// 真上から見た人（右向き）とゴミ箱。画の下がカメラ側
function topPerson(cx, cy) {
  add(`<ellipse cx="${cx}" cy="${cy}" rx="21" ry="38" fill="${C.body}"/><circle cx="${cx + 3}" cy="${cy}" r="17" fill="#6c88a5"/><path d="M${cx + 19},${cy - 6} l9,6 l-9,6 z" fill="#6c88a5"/>`);
}
const topBin = (cx, cy, g) => add(`<circle cx="${cx}" cy="${cy}" r="${0.17 * S}" fill="${g ? '#e3e5e7' : '#868e96'}"/><circle cx="${cx}" cy="${cy}" r="${0.125 * S}" fill="${g ? '#d5d8db' : C.bin}"/>`);
function camera(cx, cy) {
  add(`<rect x="${cx - 20}" y="${cy - 9}" width="40" height="20" rx="4" fill="#5f3dc4"/><rect x="${cx - 7}" y="${cy - 16}" width="14" height="8" fill="#5f3dc4"/>`);
  text(cx + 30, cy + 8, 'カメラ', 18, { anchor: 'start', fill: '#5f3dc4', bold: true });
}

const X = [0, 1, 2].map(i => M + i * (PW + GAP));
let y = 26;
const title = (name, what, view) => {
  text(M, y + 30, name, 34, { anchor: 'start', bold: true });
  text(M + name.length * 34 + 16, y + 29, what, 22, { anchor: 'start' });
  text(W - M, y + 29, view, 19, { anchor: 'end', fill: C.sub });
  y += 48;
};

// ---- 呼ぶ ----
title('ゴミ箱を呼ぶ', '指さして、その手を引き寄せる', '横から見た図');
{
  const H = 366, fy = y + 286, px = X.map(x => x + 78);
  panel(X[0], y, H, ['① ゴミ箱を指して、1 秒止める', 'ゴミ箱に近いほうの腕で']);
  floor(X[0], fy); person(px[0], fy, POINT); bin(px[0] + 1.35 * S, fy);
  line([[px[0] + 0.55 * S, fy - 0.9 * S], [px[0] + 1.2 * S, fy - 0.42 * S]], C.arm, 3, 'stroke-dasharray="4 9"');
  add(inset(X[0] + 292, y + 84, 66, 'point', 38, '人さし指で指す'));
  panel(X[1], y, H, ['② その手を胸元へ引き寄せる', '「おいで」と手招きする感じ']);
  floor(X[1], fy); line([[px[1], fy - 1.34 * S], [px[1] + 0.5 * S, fy - 0.94 * S]], C.ghostArm, 13); person(px[1], fy, CHEST); bin(px[1] + 1.35 * S, fy);
  arrow(`M${px[1] + 0.6 * S},${fy - 1.0 * S} Q${px[1] + 0.62 * S},${fy - 1.3 * S} ${px[1] + 0.34 * S},${fy - 1.27 * S}`, C.arm);
  add(inset(X[1] + 292, y + 84, 66, 'fist', 0, '手前へ引く', -1));
  panel(X[2], y, H, ['③ ゴミ箱が近づき、目の前で止まる', 'そのままゴミを入れられる']);
  floor(X[2], fy); bin(px[2] + 1.35 * S, fy, { ghost: true }); person(px[2], fy, [[0.5, 0.93]]); bin(px[2] + 0.55 * S, fy); can(px[2] + 0.54 * S, fy - 0.72 * S);
  arrow(`M${px[2] + 1.15 * S},${fy - 0.2 * S} H${px[2] + 0.84 * S}`);
  text(px[2] + 1.22 * S, fy - 0.72 * S, '約 50cm で止まる', 19, { bold: true, fill: C.move });
  y += H + 30;
}

// ---- どかす ----
title('ゴミ箱をどかす', '80cm より近くにいるときに、腕を大きく横へ払う', '真上から見た図');
{
  const H = 340, cy = y + 88, px = X.map(x => x + 70), sh = [4, 34], L = 0.62 * S;
  const cap = [['① ゴミ箱のほうへ、手を前へ出す', 'カメラに近いほうの腕で。手の形は何でもよい'], ['② 腕を伸ばしたまま、大きく横へ払う', 'カメラのほうへ、体の横まで'], ['③ ゴミ箱が約 70cm 離れる', '5 秒たつと、元の場所へ戻る']];
  X.forEach((x, i) => { panel(x, y, H, cap[i]); camera(x + PW / 2 - 24, y + H - 84); });
  const arm = (i, a, col) => line([[px[i] + sh[0], cy + sh[1]], [px[i] + sh[0] + L * Math.cos(a), cy + sh[1] + L * Math.sin(a)]], col, 13);
  const a0 = -0.2, a1 = 1.35, bx = 0.65 * S;
  arm(0, a0, C.arm); topPerson(px[0], cy); topBin(px[0] + bx, cy);
  arm(1, a0, C.ghostArm); arm(1, a1, C.arm); topPerson(px[1], cy); topBin(px[1] + bx, cy);
  const R = L + 20, p = a => `${px[1] + sh[0] + R * Math.cos(a)},${cy + sh[1] + R * Math.sin(a)}`;
  arrow(`M${p(0.0)} A${R},${R} 0 0 1 ${p(1.02)}`, C.arm);
  topPerson(px[2], cy); topBin(px[2] + 0.65 * S, cy, true); topBin(px[2] + 1.35 * S, cy); arrow(`M${px[2] + 0.86 * S},${cy} H${px[2] + 1.05 * S}`);
  y += H + 30;
}

// ---- 戻す ----
title('呼んだゴミ箱を元の場所へ戻す', '左の 2 つのどちらでもよい', '真上から見た図');
{
  const H = 340, cy = y + 88, L = 0.62 * S, px = [X[0] + 110, X[1] + 200, X[2] + 110];
  const cap = [['腕を大きく横へ払う', '半歩下がってから払ってもよい'], ['1.2m より遠くへ離れる', '5 秒たつと、自分で戻る'], ['カメラと反対側へ払うと、見えない', 'カメラに近いほうの腕で払う']];
  X.forEach((x, i) => { panel(x, y, H, cap[i], i === 2 ? 'ng' : 'ok'); camera(x + PW / 2 - 24, y + H - 84); });
  const arm = (i, sg, a, col) => line([[px[i] + 4, cy + sg * 34], [px[i] + 4 + L * Math.cos(a), cy + sg * (34 + L * Math.sin(a))]], col, 13);
  const sweep = (i, sg) => { const R = L + 20, p = a => `${px[i] + 4 + R * Math.cos(a)},${cy + sg * (34 + R * Math.sin(a))}`; arrow(`M${p(0.15)} A${R},${R} 0 0 ${sg > 0 ? 1 : 0} ${p(sg > 0 ? 1.02 : 0.5)}`, C.arm); };
  topBin(px[0] + 0.5 * S, cy); arm(0, 1, -0.2, C.ghostArm); arm(0, 1, 1.35, C.arm); topPerson(px[0], cy); sweep(0, 1); arrow(`M${px[0] + 0.72 * S},${cy} H${px[0] + 1.15 * S}`);
  topBin(px[1] + 0.5 * S, cy); arrow(`M${px[1] + 0.72 * S},${cy} H${px[1] + 0.92 * S}`);
  add(`<g opacity="0.3">`); topPerson(px[1], cy); add(`</g>`); add(`<g transform="translate(${2 * (px[1] - 0.75 * S)},0) scale(-1,1)">`); topPerson(px[1] - 0.75 * S, cy); add(`</g>`); arrow(`M${px[1] - 0.2 * S},${cy} H${px[1] - 0.46 * S}`);
  topBin(px[2] + 0.5 * S, cy); arm(2, -1, -0.2, C.ghostArm); arm(2, -1, 0.5, C.arm); topPerson(px[2], cy);
  y += H + 20;
}

const head = c => `<path d="M0,0 L10,5 L0,10 z" fill="${c}"/>`;
const mk = (id, c) => `<marker id="${id}" viewBox="0 0 10 10" refX="4" refY="5" markerWidth="4" markerHeight="4" orient="auto">${head(c)}</marker>`;
const svg = `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${W} ${y}" width="${W}" height="${y}" font-family="'Yu Gothic UI','Meiryo','Noto Sans JP',sans-serif">
<defs>${mk('hm', C.move)}${mk('ha', C.arm)}</defs><rect width="${W}" height="${y}" fill="#f1f3f5"/>
${out.join('\n')}
</svg>
`;
const dir = join(dirname(fileURLToPath(import.meta.url)), '..');
writeFileSync(join(dir, 'gestures.svg'), svg);
console.log(`gestures.svg ${W}x${y}`);
