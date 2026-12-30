// エンコーダの 2 本の信号（黄・緑）のうち 1 本が変わらなくなっても、残りの 1 本で数え続ける。
//   robot.ino と、開発PC の試し（../drive_sim/drive_sim.cpp）の両方で使う。ESP32 の物は使わない。
//
// 2 本で数える count は、1 本が変わらないあいだ、同じ 2 つの値を行き来するだけになる（輪は回っているのに進まない）。
// 残った 1 本の変わり目は本当の count の半分なので、2 倍して、向きを付けて足す。向きは 1 本では分からない:
//   数え始めは、直前まで回っていたらその向き、止まっていたら輪に出している目標の速さの向き。途中で目標の向きが変わったら、遅くなった所で合わせる。
//   （前は、出している力の向きだけで決めていた。3 輪は床を通して押し合うので、力と逆へ回ることがあり、位置が大きくずれた。2026-12-28）
// 止まった輪がセンサの境目で震えても同じ形になるので、回っている証拠（直前まで回っていた・力を出していて変わり目が続く）があるときだけ足す。
// 止まっていた所から数え始めて、出している強さのわりに遅すぎれば、軸が止められて震えているとみなして取り消す（ロック保護が働くように）。

#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

const uint32_t ONE_TICK_MS = 10;       // 見る間隔
const float ONE_MOVING_CPS = 300.0f;   // 「直前まで回っていた」とみなす速さ（約 7cm/s）
const uint32_t ONE_SURE_MS = 60;       // それがこの時間より新しいとき
const uint32_t ONE_DIR_MS = 20;        // これより新しければ、目標の向きより、回っていた向きを使う
const float ONE_WANT_CPS = 60.0f;      // 目標の速さ（ならした値）がこれ以上なら、向きがあるとみなす
const float ONE_WANT_MS = 10.0f;       // 目標の速さをならす時間（輪が目標に遅れる分）
const float ONE_FLIP_CPS = 250.0f;     // 目標と向きが違うとき、この速さより遅くなったら、向きを変える
const uint32_t ONE_FLIP_MS = 130;       // 遅くならなくても、これだけ続いたら変える
const int32_t ONE_MIN_MOVING = 6;      // 回っていた輪: 進まないまま、本当の count がこれだけたまったら 1 本と決める（約 1.4mm）
const int32_t ONE_MIN_REST = 16;       // 止まっていた輪（力を出しているときだけ。約 3.6mm）
const uint32_t ONE_REST_MS = 100;      // 止まっていた輪は、この時間のうちにたまったとき
const uint32_t ONE_QUIET_MS = 50;      // 変わり目がこれだけ来なければ、止まったとみなす
const uint32_t ONE_COAST_MS = 500;     // 力を出さなくなってから、足すのを続ける長さ
const int ONE_JAM_OUT = 800;           // 止まっていた所から数え始めて、強さ（千分率）がこれ以上のまま、
const uint32_t ONE_JAM_MS = 300;       // これだけ続いても、
const float ONE_JAM_CPS = 700.0f;      // 一度もこれより速くならなければ、回っていないとみなして取り消す（ふつうは 2000 を超える）
const uint32_t ONE_BLOCK_MS = 1500;    // 取り消したら、これだけ止まっていた所からは数え始めない（ロック保護の 1 秒より長く）
const float ONE_MAX_CPS = 10000.0f;    // これより速い分は雑音とみなして足さない（最高速は約 7000）
const int32_t ONE_STEP = 8;            // 1 回（10ms）で速くなれる count（約 18m/s² ぶん）。1 本で数えているとき、これより急に増えた分は雑音とみなす
const int32_t ONE_PART = 4;            // 1 回のうちの一部だけ途切れたとみなす、足りない count

struct OneLine {
  // いまの様子
  bool on;           // 1 本で数えている
  int8_t dir;        // そのときの向き
  // 進まなくなってからの数
  int32_t raw, lo, hi;     // 2 本で数えた count と、その幅
  int32_t acc, net;        // たまった本当の count（1 本の変わり目 × 2）、2 本で数えた分
  uint32_t t0, tEdge;      // たまり始め、最後の変わり目
  // 確かに回っていたときの速さ
  float v;
  uint32_t tSure;
  // 力
  uint32_t tDrive;
  float want;              // 目標の速さ（ならした値）
  uint32_t tAgree;         // 目標と向きが最後に合っていた時刻
  float vAvg;              // 数え始めてからの速さ（ならした値）
  uint32_t tEasy;          // 強さが ONE_JAM_OUT より小さかった最後の時刻
  uint32_t tBlock;         // 取り消した時刻
  bool block;
  // この 1 回の記録（終わったら ended が true になる。使う側が false に戻す）
  bool ended, fromRest;
  uint32_t tOn, ms;
  int32_t added;     // 足した count（向き付き）
  int32_t ea, eb;    // 黄だけの変わり目、残り（緑）の変わり目。黄だけを数えていない輪は 0 と合計
  float vStart;
};

inline void oneEnd(OneLine& s, uint32_t now) {
  if (!s.on) return;
  s.on = false;
  s.ended = true;
  s.ms = now - s.tOn;
}

inline void oneBegin(OneLine& s, int dir, bool fromRest, float vStart, uint32_t tOn) {
  s.on = true;
  s.dir = (int8_t)dir;
  s.fromRest = fromRest;
  s.vStart = vStart;
  s.tOn = tOn;
  s.added = s.ea = s.eb = 0;
  s.vAvg = 0;
  s.tEasy = tOn;
  s.tAgree = tOn;
}

inline void oneClear(OneLine& s, uint32_t now) {
  s.lo = s.hi = s.raw;
  s.acc = s.net = 0;
  s.t0 = now;
}

// ONE_TICK_MS ごと。dRaw = 2 本で数えた count の増えた分（向き付き）、edges = 2 本の変わり目の合計、edgesA = 黄だけの変わり目（数えていなければ −1）、
// out = 出している強さ（千分率、向き付き。出していなければ 0）、tgt = 輪に出している目標の速さ（count/s、向き付き）。total に足す分を返す（dRaw は別に足してある）
inline int32_t oneStep(OneLine& s, int32_t dRaw, int32_t edges, int32_t edgesA, int out, float tgt, uint32_t now, uint32_t dtMs) {
  if (dtMs == 0) dtMs = 1;
  const int drive = out > 0 ? 1 : (out < 0 ? -1 : 0);
  const int32_t mag = abs(dRaw);
  const int32_t ea = edgesA >= 0 ? edgesA : 0;
  int32_t eb = edges - ea;
  if (eb < 0) eb = 0;  // 読む順のずれ
  // 本当の count。黄だけの変わり目が分かる輪は、多いほうの 2 倍。分からない輪は、2 本で数えた分に、足りない分の 2 倍を足した数
  int32_t real = (edgesA >= 0) ? 2 * (ea > eb ? ea : eb) : 2 * edges - mag;
  if (real < mag) real = mag;
  const int32_t cap = (int32_t)(ONE_MAX_CPS * dtMs / 1000.0f);
  if (real > cap) real = cap > mag ? cap : mag;
  const int32_t extra = real - mag;  // ふつうに回っていれば 0（読む順のずれで 1〜2）

  if (edges > 0) s.tEdge = now;
  if (drive != 0) s.tDrive = now;
  s.want += (tgt - s.want) * dtMs / (ONE_WANT_MS + dtMs);
  const int want = s.want >= ONE_WANT_CPS ? 1 : (s.want <= -ONE_WANT_CPS ? -1 : 0);

  int32_t corr = 0;
  s.raw += dRaw;
  if (s.raw < s.lo) s.lo = s.raw;
  if (s.raw > s.hi) s.hi = s.raw;
  const bool moving = fabsf(s.v) >= ONE_MOVING_CPS && now - s.tSure <= ONE_SURE_MS;

  if (s.on) {
    if (want == 0 || want == s.dir) {
      s.tAgree = now;
    } else if (real * 1000.0f / dtMs < ONE_FLIP_CPS || now - s.tAgree >= ONE_FLIP_MS) {
      s.dir = (int8_t)want;
      s.tAgree = now;
    }
  }

  if (s.hi - s.lo > 1) {
    // 2 本で数えて進んだ。1 回のうちの一部だけ途切れたときは、進んだ分が直前の速さに足りず、足りない分が変わり目に出ている
    // （変わり目が多いだけなら雑音。進んだ分は足りている）
    const float want = fabsf(s.v) * dtMs / 1000.0f;
    const int sv = s.on ? s.dir : (s.v > 0 ? 1 : -1);
    const bool part = moving && extra >= ONE_PART && want - mag >= ONE_PART && dRaw * sv >= 0;
    oneClear(s, now);
    if (part) {
      if (!s.on) oneBegin(s, sv, false, s.v, now - dtMs);
      const int32_t room = (int32_t)want + ONE_STEP - mag;
      corr = sv * (extra < room ? extra : room);
      s.added += corr;
      if (ea > mag / 2) s.ea += ea - mag / 2;  // ふつうに数えた分は除く
      if (eb > mag / 2) s.eb += eb - mag / 2;
      s.tSure = now;
    } else {
      oneEnd(s, now);
      if (extra >= ONE_PART) s.acc = extra;  // 止まった所から回りだして、途中で途切れたのかもしれない。続きが来たら、さかのぼって足す
      if (mag >= 2 && extra <= 2) {
        s.v = dRaw * 1000.0f / dtMs;
        s.tSure = now;
      }
    }
  } else if (s.on) {
    const int32_t room = (int32_t)(fabsf(s.v) * dtMs / 1000.0f) + ONE_STEP;
    if (real > room) real = room;
    corr = s.dir * real - dRaw;
    s.added += corr;
    s.ea += ea, s.eb += eb;
    s.v = s.dir * real * 1000.0f / dtMs;  // 戻ったあと、すぐまた途切れても続けられるように
    s.tSure = now;
    s.vAvg += (fabsf(s.v) - s.vAvg) * dtMs / (50.0f + dtMs);
    if (abs(out) < ONE_JAM_OUT) s.tEasy = now;
    if (s.vAvg >= ONE_JAM_CPS) s.fromRest = false;  // 確かに回っている
    if (s.fromRest && now - s.tEasy >= ONE_JAM_MS) {
      corr -= s.added;
      s.added = 0;
      s.block = true;
      s.tBlock = now;
      s.v = 0;
      oneEnd(s, now);
      oneClear(s, now);
    }
  } else {
    s.acc += real;
    s.net += dRaw;
    int d = 0;
    bool rest = false;
    if (moving && s.acc >= ONE_MIN_MOVING) {
      const int sv = s.v > 0 ? 1 : -1;
      d = (now - s.tSure <= ONE_DIR_MS || want == 0) ? sv : want;
    } else if (drive != 0 && !s.block && s.acc >= ONE_MIN_REST && now - s.t0 <= ONE_REST_MS) {
      d = want != 0 ? want : drive;
      rest = true;
    }
    if (d != 0) {
      oneBegin(s, d, rest, moving ? s.v : 0, s.t0);
      corr = d * s.acc - s.net;
      s.added = corr;
      s.ea = ea, s.eb = eb;
      s.v = d * real * 1000.0f / dtMs;
      s.tSure = now;
    } else if (now - s.t0 > ONE_REST_MS) {  // 遅い震えはためない
      s.acc /= 2;
      s.t0 = now - ONE_REST_MS / 2;
    }
  }

  if (s.block && now - s.tBlock > ONE_BLOCK_MS) s.block = false;
  if (now - s.tEdge > ONE_QUIET_MS) {  // 止まった
    oneEnd(s, now);
    oneClear(s, now);
    s.v = 0;
  }
  if (s.on && drive == 0 && now - s.tDrive > ONE_COAST_MS) {  // 力を出していないのに続く = 震え
    oneEnd(s, now);
    oneClear(s, now);
    s.v = 0;
  }
  return corr;
}
