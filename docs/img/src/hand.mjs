// 身ぶりの絵で使う、手の拡大図（gestures.mjs と anim.mjs が使う）。kind: 'point' 人さし指で指す・'fist' 軽くにぎる
const SKIN = '#ffd8b5', EDGE = '#a0522d';
export function hand(cx, cy, scale, kind, rot = 0) {
  const L = (x1, y1, x2, y2, w) => [EDGE, SKIN].map((c, i) => `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${c}" stroke-width="${i ? w : w + 5}" stroke-linecap="round"/>`).join('');
  const palm = `<rect x="-34" y="-24" width="50" height="60" rx="16" fill="${SKIN}" stroke="${EDGE}" stroke-width="2.5"/>`;
  const arm = `<line x1="-92" y1="8" x2="-34" y2="6" stroke="#e8590c" stroke-width="42" stroke-linecap="butt"/>` + L(-46, 6, -30, 6, 28);
  const index = kind === 'point' ? L(6, -14, 70, -14, 14) : L(6, -14, 22, -14, 14);
  return `<g transform="translate(${cx},${cy}) rotate(${rot}) scale(${scale})">${arm}${palm}${index}${L(6, 2, 23, 2, 13)}${L(4, 17, 20, 17, 13)}${L(0, 31, 13, 31, 11)}${L(-14, -14, 8, -3, 13)}</g>`;
}
// move: -1 なら手の下に左向きの矢印（引く・払う）を付ける
export function inset(cx, cy, r, kind, rot, label, move) {
  const k = r / 100, ax = cx + 55 * k, ay = cy + 72 * k;
  const arrow = move ? `<path d="M${ax},${ay} H${ax - 88 * k}" stroke="#1971c2" stroke-width="${9 * k}" fill="none"/><path d="M${ax - 112 * k},${ay} l${28 * k},${-15 * k} v${30 * k} z" fill="#1971c2"/>` : '';
  return `<circle cx="${cx}" cy="${cy}" r="${r}" fill="#fff9db" stroke="#e8590c" stroke-width="3"/>` + hand(cx, cy - (move ? 14 * k : 0), k * (move ? 0.85 : 1), kind, rot) + arrow
    + `<text x="${cx}" y="${cy + r + 21}" font-size="17" font-weight="bold" fill="#e8590c" text-anchor="middle">${label}</text>`;
}
