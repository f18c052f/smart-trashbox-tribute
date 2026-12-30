// robot の走りの試し（run.sh から流す）。本物の制御のコード（robot.ino から取り出した fw.inc）と oneline.h を、作り物の 3 輪の機体で動かす。
// 機体: 輪ごとにモータの力（強さ − 効かない分 De − 逆起電力 B）と摩擦 Fc、床とは滑りの限界 mu までの力でつながる。質量 1 とみなす（力 = mm/s²）。
// エンコーダ: 黄・緑の信号を作り、PCNT と同じ規則で数える。輪は床を通して押し合うので、輪 1 個ずつの試しでは見つからない誤りが出る（2026-12-28）。
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#include <vector>
#include "oneline.h"
using std::max;
using std::min;
typedef int pcnt_unit_t;
template <class T> T constrain(T v, T a, T b) { return v < a ? a : v > b ? b : v; }
struct { template <class... A> void printf(const char*, A...) {} } Serial;
#include "fw.inc"

struct Par { double K, B, De, Fc, Fs, mr, jr, mu; };  // モータの力の傾き、逆起電力、効かない強さ、摩擦、動き出しの摩擦の倍率、輪の重さ、回りにくさ、滑りの限界
enum Fault { NONE, G_H, G_L, Y_H, Y_L };              // 緑・黄が H・L のまま
const char* const FN[] = {"なし", "緑H", "緑L", "黄H", "黄L"};

double CGH = 0, CGX = 0, CGY = 0;  // 重心の高さとずれ（mm）
struct Plant {
  double ax = 0, ay = 0;
  double x = 0, y = 0, th = 0, b[3] = {0, 0, 0}, vw[3] = {0, 0, 0}, ang[3] = {0, 0, 0};
  int locked = -1;  // 軸が止められた輪
  void step(const Par& p, double dt, double volt) {
    double T[3][3], Ft[3], C = 0.3 * p.mr / dt;
    for (int k = 0; k < 3; k++) T[k][0] = -SN[k], T[k][1] = CS[k], T[k][2] = 1;
    for (int k = 0; k < 3; k++) {
      Wheel& w = wheels[k];
      double v = vw[k], F = 0, Vr = volt / 11.5 * pwmScale;
      if (w.out > 0) F = w.dir * p.K * max(0.0, w.out / 1000.0 * Vr - p.De - p.B * w.dir * v);
      else if (w.braking) F = -p.K * p.B * v * brakeOut[k] / 1000.0;
      double vb = T[k][0] * b[0] + T[k][1] * b[1] + T[k][2] * b[2];
      double rx = CS[k], ry = SN[k];  // 輪の接地点の向き
      double nk = 1.0 / 3 + 2.0 / 3 / ROBOT_R_MM * (CGX * rx + CGY * ry) - 2.0 / 3 * CGH / ROBOT_R_MM * (ax * rx + ay * ry) / 9800;  // 輪が受ける重さの割合
      double lim = CGH > 0 ? p.mu * max(0.0, nk) : p.mu / 3;
      double ft = constrain(C * (v - vb), -lim, lim), net = F - ft;
      Ft[k] = ft;
      if (k == locked || (fabs(v) < 8 && fabs(net) < p.Fc * p.Fs)) { vw[k] = 0; continue; }
      net -= copysign(p.Fc, fabs(v) < 8 ? net : v);
      double nv = v + net / p.mr * dt;
      if (v * nv < 0 && fabs(F - ft) < p.Fc) nv = 0;
      vw[k] = nv;
      ang[k] += nv * dt;
    }
    double f[3] = {0, 0, 0};
    for (int k = 0; k < 3; k++) for (int i = 0; i < 3; i++) f[i] += T[k][i] * Ft[k];
    ax += (f[0] - ax) * min(1.0, dt / 0.01), ay += (f[1] - ay) * min(1.0, dt / 0.01);
    b[0] += dt * (f[0] + b[2] / ROBOT_R_MM * b[1]);
    b[1] += dt * (f[1] - b[2] / ROBOT_R_MM * b[0]);
    b[2] += dt * (f[2] - (CGX * f[1] - CGY * f[0]) / ROBOT_R_MM) / p.jr;  // 重心のずれが機体を回す分
    x += dt * (cos(th) * b[0] - sin(th) * b[1]);
    y += dt * (sin(th) * b[0] + cos(th) * b[1]);
    th += dt * b[2] / ROBOT_R_MM;
  }
};

struct Pcnt {
  bool a = false, b = false;
  int32_t q = 0, e = 0, ea = 0;
  void put(bool na, bool nb) {
    if (na != a) { a = na; int s = na ? -1 : 1; q += b ? s : -s; e++; ea++; }
    if (nb != b) { b = nb; int s = nb ? 1 : -1; q += a ? s : -s; e++; }
  }
};
void sig(long n, Fault f, bool& a, bool& b) {
  int m = ((n % 4) + 4) % 4;
  a = (m == 1 || m == 2), b = (m == 2 || m == 3);
  if (f == G_H) b = true;
  if (f == G_L) b = false;
  if (f == Y_H) a = true;
  if (f == Y_L) a = false;
}

struct Cut { double t0, t1; int k; Fault f; };  // 途切れ

struct Rob {
  Plant q;
  Pcnt pc[3];
  OneLine one[3];
  long n[3];
  int32_t lq[3] = {}, le[3] = {}, lea[3] = {}, raw[3] = {}, edgeAcc[3] = {};
  uint32_t lastOne = 0, lastCtl = 0, lastWatch = 0;
  double nextLoop = 0, t = 0, glitch = 0, shake = 0;
  std::vector<Cut> cuts;
  int splits = 0, locks = 0, ons = 0;
  double tLock = -1;
  std::mt19937 g;
  Rob(unsigned seed) : g(seed) {
    memset(wheels, 0, sizeof wheels), memset(spd, 0, sizeof spd), memset(one, 0, sizeof one);
    histI = 0, stopHoldUntil = 0, vcx = vcy = vcw = 0, odo = {0, 0, 0, 0};
    for (Wheel& w : wheels) w.dir = 1;
    computeMinv();
    for (int k = 0; k < 3; k++) {
      q.ang[k] = (g() % 4000 / 1000.0 + 0.1) * mmPerCount;
      n[k] = (long)floor(q.ang[k] / mmPerCount);
      sig(n[k], NONE, pc[k].a, pc[k].b);
    }
  }
  void go(double x, double y, int level, int kpos = 0) { cur.kind = K_GOTO, cur.kpos = kpos, tgtX = x, tgtY = y, curLevel = level; }
  void run(const Par& p, double T, double volt, double dt = 1e-4) {
    vFilt = volt, pwmScale = volt > 12 ? 12 / volt : 1;
    for (double t1 = t + T; t < t1; t += dt) {
      q.step(p, dt, volt);
      for (int k = 0; k < 3; k++) {
        Fault f = NONE;
        for (const Cut& c : cuts) if (c.k == k && t >= c.t0 && t < c.t1) f = c.f;
        double pos = q.ang[k] / mmPerCount;
        if (k == q.locked && shake > 0) pos = floor(pos) + 0.6 * sin(2 * M_PI * shake * t);  // センサの境目で震える
        long nn = (long)floor(pos);
        bool a, b;
        while (n[k] != nn) n[k] += nn > n[k] ? 1 : -1, sig(n[k], f, a, b), pc[k].put(a, b);
        sig(n[k], f, a, b), pc[k].put(a, b);
        if (glitch > 0 && g() % 1000000 < glitch * dt * 1e6) { bool x = g() & 1; pc[k].put(a ^ x, b ^ !x), pc[k].put(a, b); }
      }
      if (t >= nextLoop) loop();
    }
  }
  void loop() {  // ファームの loop（1〜2ms ごと。たまに 15ms かかる）
    nextLoop = t + (g() % 1000 < 3 ? 0.015 : 0.001 + g() % 1000 * 1e-6);
    uint32_t now = 1000 + (uint32_t)(t * 1000);
    for (int k = 0; k < 3; k++) {
      int32_t d = pc[k].q - lq[k];
      lq[k] = pc[k].q, wheels[k].total += d, raw[k] += d;
    }
    if (now - lastOne >= ONE_TICK_MS) {
      for (int k = 0; k < 3; k++) {
        int32_t e = pc[k].e - le[k], ea = pc[k].ea - lea[k];
        le[k] = pc[k].e, lea[k] = pc[k].ea, edgeAcc[k] += e;
        // 輪1 は、黄だけの変わり目を数えていない
        wheels[k].total += oneStep(one[k], raw[k], e, k == 1 ? -1 : ea, wheels[k].dir * wheels[k].out, spd[k].tgt, now, now - lastOne);
        raw[k] = 0;
        if (one[k].ended) one[k].ended = false, ons++;
      }
      lastOne = now;
    }
    for (Wheel& w : wheels) w.winMin = min(w.winMin, w.total), w.winMax = max(w.winMax, w.total);
    odoUpdate();
    if (now - lastCtl >= CTL_MS) {
      float d = min((now - lastCtl) / 1000.0f, 0.05f);
      lastCtl = now;
      updateSpeeds(now);
      autoStep(now, d);
    }
    if (now - lastWatch >= 100) watch(now);
  }
  void watch(uint32_t now) {  // 0.1 秒ごとの見張り
    int32_t span = now - lastWatch;
    lastWatch = now;
    for (int k = 0; k < 3; k++) {
      Wheel& w = wheels[k];
      int32_t prevCount = w.winCount;
      w.winCount = w.total - w.lastTotal, w.lastTotal = w.total, w.winEdges = edgeAcc[k], edgeAcc[k] = 0;
      int32_t winSpan = w.winMax - w.winMin;
      w.winMin = w.winMax = w.total, w.cps = w.winCount * 1000 / span;
#include "split.inc"
    }
    for (int k = 0; k < 3; k++) spd[k].integWin = spd[k].integ;
    for (int k = 0; k < 3; k++) {
      Wheel& w = wheels[k];
      if (w.deadRuns >= SPLIT_STOP_RUNS) {  // 1 本で数えることもできないまま続いた。ファームは止めて休む
        splits++, w.deadRuns = 0;
        if (tLock < 0) tLock = t;
      }
#include "slow.inc"
      if (w.out >= LOCK_DUTY && slow && !turning) {
        if (w.lockSince == 0) w.lockSince = now;
        if (now - w.lockSince >= LOCK_MS) {
          locks++, w.lockSince = 0;
          if (tLock < 0) tLock = t;
        }
      } else {
        w.lockSince = 0;
      }
    }
  }
  double err() { return hypot(q.x - odo.x, q.y - odo.y); }  // 本当の位置とオドメトリの差
  double errDeg() { return fabs(q.th - odo.th) * 57.3; }
};

std::vector<Par> pars() {
  std::vector<Par> P;
  std::ifstream f("pars.txt");
  Par p;
  while (f >> p.K >> p.B >> p.De >> p.Fc >> p.Fs >> p.mr >> p.jr >> p.mu) P.push_back(p);
  if (P.empty()) puts("pars.txt が無い"), exit(1);
  return P;
}
Par jitter(Par q, std::mt19937& z) {  // 合わせた値からのゆらぎ
  auto J = [&](double w) { return 1 + w * ((z() % 2001) / 1000.0 - 1); };
  q.K *= J(0.15), q.B *= J(0.1), q.De *= J(0.12), q.Fc *= J(0.25), q.mu *= J(0.12);
  return q;
}
double at(std::vector<double> v, double q) { std::sort(v.begin(), v.end()); return v[min(v.size() - 1, (size_t)(q * v.size()))]; }
const char* ok(bool x) { return x ? "○" : "×"; }

// 家から 10〜50cm 先へ 1 回。本当の位置が 38mm 以内に入って出なくなるまでの時間（缶はゴミ箱の縁にこの幅までなら入る）
void go(const std::vector<Par>& P) {
  puts("== 1 回の動き（10〜50cm、12 方向、機体の値 5 組とゆらぎ）");
  const double LIM[4] = {2.2, 0.85, 0.72, 0.72};
  for (int lv : {0, 1, 2, 3}) {
    std::vector<double> T, over, head, drift;
    double T50 = 0;
    int late = 0;
    const double tEnd = lv == 0 ? 3.2 : 1.8;
    for (size_t i = 0; i < P.size(); i++) for (int d = 0; d < 5; d++) for (int a = 0; a < 12; a++) {
      double dist = 100 + 100 * d, an = 2 * M_PI * (a + .37 * d) / 12, gx = dist * cos(an), gy = dist * sin(an);
      std::mt19937 z(977 * i + 31 * d + a);
      Par p = jitter(P[i], z);
      Rob r(a + 1);
      r.go(gx, gy, lv);
      double set = 0, ov = 0, hd = 0;
      while (r.t < tEnd) {
        r.run(p, 0.01, 11.3 + 0.3 * (a % 3), 2e-4);
        if (hypot(r.q.x - gx, r.q.y - gy) > 38) set = r.t + 0.01;
        ov = max(ov, r.q.x * cos(an) + r.q.y * sin(an) - dist), hd = max(hd, fabs(r.q.th) * 57.3);
      }
      T.push_back(set), over.push_back(ov), head.push_back(hd), drift.push_back(r.err());
      late += set >= tEnd - 0.01;
      if (d == 4) T50 += set / 60;
    }
    double s = 0;
    for (double x : T) s += x / T.size();
    // 段 3 は、受けに行く速さのために少しの滑りを許した段（2026-12-29）
    bool good = s < LIM[lv] && late <= (lv == 3 ? 12 : 0) && at(over, 1) < 60 && at(head, 1) < 10 && at(drift, 0.9) < (lv == 3 ? 30 : 10);
    printf("%s 段 %d: 着くまで 平均 %.2f 秒（50cm は %.2f 秒）、着かない %d/%zu、行き過ぎ 最大 %.0fmm、向きの振れ 最大 %.0f°、オドメトリのずれ 9割 %.1f 最大 %.1fmm\n",
           ok(good), lv, s, T50, late, T.size(), at(over, 1), at(head, 1), at(drift, 0.9), at(drift, 1));
  }
}

// 目標が途中で動く往復を 6 回（投げる段のように、休まず続ける）。終わりの、本当の位置とオドメトリの差
struct Sum { std::vector<double> e, h; int splits = 0, locks = 0, ons = 0; };
template <class Mk> Sum trips(const std::vector<Par>& P, int seeds, int level, double glitch, Mk mk) {
  Sum S;
  for (int s = 0; s < seeds; s++) for (size_t i = 0; i < P.size(); i++) {
    int id = s * P.size() + i;
    std::mt19937 z(id * 7 + 3);
    Par p = jitter(P[i], z);
    Rob r(id + 1);
    r.glitch = glitch;
    r.cuts = mk(z, id);
    r.go(0, 0, level);
    r.run(p, 0.3, 11.8);
    for (int k = 0; k < 6; k++) {
      double an = (z() % 6283) / 1000., d = 100 + z() % 600, x = d * cos(an), y = d * sin(an);
      r.go(x, y, level), r.run(p, 0.12 + (z() % 200) / 1000., 11.8);
      r.go(x + z() % 300 - 150., y + z() % 300 - 150., level), r.run(p, 0.5 + (z() % 1000) / 1000., 11.8);
      r.go(0, 0, level), r.run(p, 0.6 + (z() % 1000) / 1000., 11.8);
    }
    S.e.push_back(r.err()), S.h.push_back(r.errDeg()), S.splits += r.splits, S.locks += r.locks, S.ons += r.ons;
  }
  return S;
}
void line(const char* name, const Sum& S, double limMid, double limMax) {
  bool good = at(S.e, 0.5) < limMid && at(S.e, 1) < limMax && S.splits == 0 && S.locks == 0;
  printf("%s %-34s ずれ 中央 %4.0f 9割 %4.0f 最大 %4.0fmm、向き 中央 %.1f 最大 %.0f° | 1 本数え %4d、誤って休む %d・ロック %d\n", ok(good), name, at(S.e, 0.5),
         at(S.e, 0.9), at(S.e, 1), at(S.h, 0.5), at(S.h, 1), S.ons, S.splits, S.locks);
}
std::vector<Cut> noCut(std::mt19937&, int) { return {}; }

void moveTest(const std::vector<Par>& P) {
  puts("== 目標が途中で動く往復 6 回、信号は正常");
  line("段 1", trips(P, 12, 1, 0, noCut), 15, 80);
  line("段 2", trips(P, 24, 2, 0, noCut), 15, 80);
  line("段 2、雑音 10 回/秒", trips(P, 12, 2, 10, noCut), 40, 150);
  line("段 3", trips(P, 24, 3, 0, noCut), 60, 300);  // 本物は 1 回ごとに本当の位置を測り直すので、6 回ぶんたまることはない
}

void faultTest(const std::vector<Par>& P) {
  puts("== 同じ往復で、輪の信号が 1 本途切れる（段 2）");
  char b[96];
  for (int k : {2, 1}) for (Fault f : {G_H, G_L, Y_H, Y_L}) {
    snprintf(b, sizeof b, "輪%d %s ずっと", k, FN[f]);
    line(b, trips(P, 6, 2, 0, [&](std::mt19937&, int) { return std::vector<Cut>{{0, 1e9, k, f}}; }), 60, 220);
  }
  for (Fault f : {G_H, Y_L}) {
    snprintf(b, sizeof b, "輪2 %s ときどき（0.02〜0.6 秒）", FN[f]);
    line(b, trips(P, 6, 2, 0, [&](std::mt19937& g, int) {
      std::vector<Cut> c;
      for (double t = g() % 1000 / 1000.; t < 25;) {
        double L = 0.02 * pow(30, g() % 1000 / 1000.);
        c.push_back({t, t + L, 2, f}), t += L + 0.3 + 1.4 * (g() % 1000 / 1000.);
      }
      return c;
    }), 60, 220);
    snprintf(b, sizeof b, "輪2 %s 細かく続く（1〜20ms）", FN[f]);
    line(b, trips(P, 6, 2, 0, [&](std::mt19937& g, int) {
      std::vector<Cut> c;
      for (double t = 0.3; t < 25;) {
        double L = 0.001 + 0.019 * (g() % 1000 / 1000.);
        c.push_back({t, t + L, 2, f}), t += L + 0.005 + 0.06 * (g() % 1000 / 1000.);
      }
      return c;
    }), 90, 300);
  }
  line("輪2 緑H ずっと、段 3", trips(P, 6, 3, 0, [&](std::mt19937&, int) { return std::vector<Cut>{{0, 1e9, 2, G_H}}; }), 90, 350);
  line("輪2 緑H ずっと、段 0", trips(P, 4, 0, 0, [&](std::mt19937&, int) { return std::vector<Cut>{{0, 1e9, 2, G_H}}; }), 60, 220);
}

void lockTest(const std::vector<Par>& P) {
  puts("== 輪の軸が止められた（ロック保護か途切れの見張りが、3 秒以内に止めるか）");
  for (double hz : {0.0, 40.0, 150.0}) for (int k : {0, 1, 2}) {
    double worst = 0;
    int miss = 0;
    for (const Par& p : P) {
      Rob r(5);
      r.q.locked = k, r.shake = hz;
      r.go(k == 1 ? 500 : 0, k == 1 ? 0 : 500, 2);
      while (r.t < 3 && r.tLock < 0) r.run(p, 0.05, 11.8);
      if (r.tLock < 0) miss++; else worst = max(worst, r.tLock);
    }
    printf("%s 輪%d、震え %.0fHz: いちばん遅くて %.1f 秒、働かない %d/%zu\n", ok(miss == 0), k, hz, worst, miss, P.size());
  }
}

int main(int argc, char** argv) {
  auto P = pars();
  std::string w = argc > 1 ? argv[1] : "go";
  if (w == "go") go(P);
  if (w == "move") moveTest(P);
  if (w == "fault") faultTest(P);
  if (w == "lock") lockTest(P);
  puts("終わり");
}
