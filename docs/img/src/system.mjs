// 全体の構成の絵。node system.mjs で ../system.svg を書き出す。部品の絵は、実物の形をまねて描いた物（ロゴは使わない）
import { writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const W = 960, H = 470;
const rect = (x, y, w, h, fill, o = '') => `<rect x="${x}" y="${y}" width="${w}" height="${h}" fill="${fill}" ${o}/>`;
const circ = (x, y, r, fill, o = '') => `<circle cx="${x}" cy="${y}" r="${r}" fill="${fill}" ${o}/>`;
const text = (x, y, s, size, o = '') => `<text x="${x}" y="${y}" font-size="${size}" ${o}>${s}</text>`;
const range = n => [...Array(n).keys()];
const g = (x, y, s, k = 1) => `<g transform="translate(${x},${y}) scale(${k})">${s}</g>`;

// どれも、絵の中心の上端を (0, 0) に置く
const camera = [
  `<path d="M0,40V66M0,64L-26,104M0,64L26,104M0,64V104" stroke="#495057" stroke-width="5" stroke-linecap="round" fill="none"/>`, circ(0, 62, 6, '#343a40'),
  rect(-68, 4, 136, 38, '#ced4da', 'rx="19" stroke="#868e96" stroke-width="1.5"'), rect(-61, 10, 122, 26, '#212529', 'rx="13"'),
  ...[[-46, 8.5], [-19, 6], [17, 8.5], [45, 7]].map(([x, r]) => circ(x, 23, r, '#0b0d0f', 'stroke="#5c6770" stroke-width="1.5"') + circ(x - r * 0.3, 23 - r * 0.3, r * 0.28, '#74c0fc')),
].join('');
const pi = [
  rect(-82, 0, 158, 106, '#2b8a4b', 'rx="7" stroke="#1b5e33" stroke-width="1.5"'),
  ...[[-74, 8], [-74, 98], [30, 8], [30, 98]].map(([x, y]) => circ(x, y, 4.5, '#e9c46a') + circ(x, y, 2.4, '#f1f6fc')),
  rect(-66, 4, 88, 12, '#212529', 'rx="1"'), ...range(20).flatMap(i => [6.5, 11].map(y => rect(-63.8 + i * 4.3, y, 2.2, 2.2, '#e9c46a'))),
  rect(-46, 34, 34, 34, '#dee2e6', 'rx="2" stroke="#868e96"'), rect(-4, 36, 24, 30, '#212529', 'rx="1"'), rect(-76, 32, 16, 13, '#adb5bd', 'rx="1"'),
  rect(-70, 97, 18, 12, '#ced4da', 'rx="3" stroke="#868e96"'), rect(-42, 98, 15, 10, '#ced4da', 'rx="1" stroke="#868e96"'), rect(-20, 98, 15, 10, '#ced4da', 'rx="1" stroke="#868e96"'),
  ...[[6, '#1c7ed6'], [39, '#343a40']].map(([y, c]) => rect(44, y, 40, 27, '#dee2e6', 'rx="2" stroke="#868e96"') + rect(76, y + 4, 6, 8, c) + rect(76, y + 15, 6, 8, c)),
  rect(46, 72, 36, 28, '#dee2e6', 'rx="2" stroke="#868e96"') + rect(75, 78, 6, 16, '#343a40'),
].join('');
const esp = [
  rect(-68, 0, 136, 66, '#212529', 'rx="4" stroke="#000"'),
  ...range(19).flatMap(i => [2.5, 59.5].map(y => rect(-62 + i * 6.7, y, 3.6, 4, '#e9c46a'))),
  rect(-60, 12, 58, 42, '#343a40'), rect(-46, 14, 42, 38, '#dee2e6', 'rx="1.5" stroke="#868e96"'), `<path d="M-57,16h7v7h-7v7h7v7h-7v7h7v6" stroke="#e9c46a" stroke-width="1.8" fill="none"/>`,
  rect(12, 26, 14, 14, '#0b0d0f'), rect(56, 23, 17, 20, '#ced4da', 'rx="2" stroke="#868e96"'),
  ...[12, 46].map(y => rect(40, y, 9, 8, '#ced4da') + circ(44.5, y + 4, 2.4, '#343a40')),
].join('');
const robot = [
  `<path d="M-50,0H50L41,100H-41Z" fill="#3b4148" stroke="#212529" stroke-width="2"/>`, rect(-54, -5, 108, 9, '#495057', 'rx="4"'), `<path d="M-34,14L-28,92" stroke="#6c757d" stroke-width="5" stroke-linecap="round"/>`,
  rect(-46, 100, 92, 6, '#dee2e6', 'stroke="#868e96"'), rect(-40, 106, 7, 20, '#dee2e6', 'stroke="#868e96"'), rect(33, 106, 7, 20, '#dee2e6', 'stroke="#868e96"'),
  rect(-26, 113, 52, 9, '#2b8a4b'), rect(-46, 126, 92, 6, '#dee2e6', 'stroke="#868e96"'), rect(-30, 132, 60, 14, '#adb5bd'),
  ...[-46, 46].map(x => circ(x, 141, 14, '#343a40') + circ(x, 141, 4, '#ced4da') + range(8).map(i => circ(x + 10.5 * Math.cos(i * Math.PI / 4), 141 + 10.5 * Math.sin(i * Math.PI / 4), 2.3, '#868e96')).join('')),
].join('');

const X = [118, 336, 552, 838], NAME = 252;
const title = (i, a, b) => text(X[i], NAME, a, 18, 'font-weight="700" text-anchor="middle"') + text(X[i], NAME + 21, b, 13, 'text-anchor="middle" fill="#495057"');
const list = (x, y, rows) => rows.map((s, i) => text(x, y + i * 22, s, 13.5)).join('');
const arrow = (x1, x2, y, both) => `<path d="M${x1},${y}H${x2}" stroke="#1c2126" stroke-width="2.4" marker-end="url(#a)" ${both ? 'marker-start="url(#a)"' : ''}/>`;
const label = (x, y, rows) => rows.map((s, i) => text(x, y + i * 16, s, 12.5, `text-anchor="middle" ${i ? 'fill="#495057"' : 'font-weight="700"'}`)).join('');

const svg = `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${W} ${H}" font-family="'Yu Gothic UI','Hiragino Sans','Noto Sans JP',sans-serif" fill="#1c2126">
<defs><marker id="a" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M0,0L10,5L0,10z" fill="#1c2126"/></marker></defs>
${rect(0, 0, W, H, '#fff')}
${rect(10, 44, 642, 414, '#f1f6fc', 'rx="12" stroke="#bcd3ea"')}${rect(728, 44, 222, 414, '#fdf3ea', 'rx="12" stroke="#efcfae"')}
${text(331, 30, '部屋に固定する装置', 17, 'font-weight="700" text-anchor="middle" fill="#1864ab"')}${text(839, 30, '走るゴミ箱', 17, 'font-weight="700" text-anchor="middle" fill="#c2500a"')}
${g(X[0], 92, camera)}${g(X[1], 88, pi)}${g(X[2], 108, esp, 0.95)}${g(X[3], 74, robot)}
${arrow(194, 246, 141)}${label(220, 113, ['USB'])}
${arrow(428, 480, 141, true)}${label(454, 113, ['USB'])}
<g fill="none" stroke="#1864ab" stroke-width="3" stroke-linecap="round">${[10, 20, 30].map(r => `<path d="M${630 + r * 0.7},${141 - r * 0.72}A${r},${r} 0 0 1 ${630 + r * 0.7},${141 + r * 0.72}"/>`).join('')}<path d="M664,141H758" stroke-width="2.4" stroke-dasharray="2 7"/></g>
${label(690, 88, ['無線'])}${label(690, 176, ['1 秒に 60 回'])}
${title(0, 'カメラ', 'RealSense D435')}${title(1, '小型コンピュータ', 'Raspberry Pi 4')}${title(2, '無線の中継', 'ESP32')}${title(3, 'ロボット', 'ESP32 と 3 個のモータ')}
${list(34, 308, ['投げた物とゴミ箱を', '1 秒に 90 回撮る', '・距離が分かる画像', '・左右の赤外線画像'])}
${list(238, 308, ['① 飛んでいる物を見つける', '② 落ちる場所と時刻を予測', '③ ゴミ箱の位置を測る', '④ ゴミ箱の行き先を決める', '⑤ 手招きなどの身ぶりを', '　 見分ける'])}
${list(478, 308, ['決まった行き先を', 'ゴミ箱へ無線で送り、', 'ゴミ箱の様子を', '受け取る'])}
${list(746, 308, ['⑥ 行き先まで走る', '⑦ 通信が途切れたら、', '　 自分で止まる', '⑧ 電池と車輪の異常を', '　 見張る'])}
</svg>
`;
writeFileSync(join(dirname(fileURLToPath(import.meta.url)), '..', 'system.svg'), svg);
console.log(`system.svg ${W}x${H}`);
