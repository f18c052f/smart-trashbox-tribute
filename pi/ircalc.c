/* irpt.py の measure_np（shape・_fill・match）・fit_np と、detect.py の state_at・cross・spread、rim.py・spot.py の輪郭の当てはめと同じ計算を C で書いた物（2026-12-29）。
 * なぜ: Pi では numpy の小さな計算が遅く、1 枚に 10ms を超えて画を取りこぼした。C にすると、1 点を測るのは 4ms → 0.5ms、当てはめは 4.3ms → 0.2ms。
 * ゴミ箱の輪郭の当てはめは 1 秒 → 0.05 秒ほどになり、走っているあいだも位置を測れる。
 * 式と値は Python の側に合わせる（値は引数で受け取る）。どちらかを直したら、もう片方も直し、Pi で python3 irpt.py check <記録> と python3 spot.py check を流す（同じ答えになるか）。
 * ビルドは irpt.py が自分でする（gcc があるとき。無ければ numpy の版で動く）。 */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MW 104              /* 窓の幅・高さの上限（52 × 2） */
#define MP 160              /* 右の画で左へ余分に取る幅の上限 */
#define MR (MW * MW / 2 + MW)

typedef struct { double thr, low, rad, qual; int area0, area1; } par_t;

static int find(int *p, int a) { while (p[a] != a) { p[a] = p[p[a]]; a = p[a]; } return a; }

/* 差の画 d（h×w）から、(cx, cy) に近い物の形を m に。戻り値: 1 = 取れた、0 = 無い、-1 = 無いが、窓の縁に触れる塊があった */
static int shape(const float *d, int h, int w, double cx, double cy, const par_t *q, uint8_t *m) {
    static uint8_t a[(MW + 2) * (MW + 2)], b[(MW + 2) * (MW + 2)];
    static float s3[MW * MW];
    static int rl[MR], x0[MR], x1[MR], par[MR], core[MR], area[MR], edge[MR], done[MR], first[MW + 1];
    const int W2 = w + 2;
    for (int y = 0; y < h; y++)       /* 縦に 3 つの和 */
        for (int x = 0; x < w; x++)
            s3[y * w + x] = d[y * w + x] + (y ? d[(y - 1) * w + x] : 0) + (y < h - 1 ? d[(y + 1) * w + x] : 0);
    memset(a, 0, (size_t)(h + 2) * W2);
    memset(b, 0, (size_t)(h + 2) * W2);
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            const float *r = s3 + y * w, v = fabsf(d[y * w + x]);
            float s = r[x] + (x ? r[x - 1] : 0) + (x < w - 1 ? r[x + 1] : 0);
            a[(y + 1) * W2 + x + 1] = (fabsf(s) > 9 * q->low && v > q->low / 2) || v > q->thr;
        }
    for (int y = 1; y <= h; y++)
        for (int x = 1; x <= w; x++) {
            const uint8_t *p = a + y * W2 + x;
            b[y * W2 + x] = p[0] + p[-1] + p[1] + p[-W2] + p[W2] >= 3;
        }
    for (int y = 1; y <= h; y++)
        for (int x = 1; x <= w; x++) {
            const uint8_t *p = b + y * W2 + x;
            m[(y - 1) * w + x - 1] = p[0] | (p[-W2] & p[W2]) | (p[-1] & p[1]);
        }
    int n = 0;                        /* 行ごとの連なりを、上下でつなぐ */
    for (int y = 0; y < h; y++) {
        first[y] = n;
        for (int x = 0; x < w;) {
            if (!m[y * w + x]) { x++; continue; }
            int s = x, c = 0;
            for (; x < w && m[y * w + x]; x++)
                c += fabsf(d[y * w + x]) > q->thr && (x - cx) * (x - cx) + (y - cy) * (y - cy) <= q->rad * q->rad;
            rl[n] = y; x0[n] = s; x1[n] = x; par[n] = n; core[n] = c; area[n] = x - s;
            edge[n] = y == 0 || y == h - 1 || s == 0 || x == w;
            done[n++] = 0;
        }
    }
    first[h] = n;
    for (int y = 0; y < h - 1; y++)
        for (int i = first[y], j = first[y + 1]; i < first[y + 1] && j < first[y + 2 > h ? h : y + 2];) {
            if (x0[i] < x1[j] && x0[j] < x1[i]) {
                int p = find(par, i), r = find(par, j);
                if (p != r) par[p > r ? p : r] = p < r ? p : r;
            }
            if (x1[i] < x1[j]) i++; else j++;
        }
    for (int i = 0; i < n; i++) {
        int r = par[i] = find(par, i);
        if (r != i) { core[r] += core[i]; area[r] += area[i]; edge[r] |= edge[i]; }
    }
    int bd = 0;
    for (;;) {                        /* 芯の多い順に見る */
        int k = -1;
        for (int i = 0; i < n; i++)
            if (par[i] == i && !done[i] && (k < 0 || core[i] > core[k])) k = i;
        if (k < 0 || core[k] < 10) return bd ? -1 : 0;
        done[k] = 1;
        if (!edge[k] && area[k] >= q->area0 && area[k] <= q->area1) {
            memset(m, 0, (size_t)h * w);
            for (int i = 0; i < n; i++)
                if (par[i] == k) memset(m + rl[i] * w + x0[i], 1, (size_t)(x1[i] - x0[i]));
            return 1;
        }
        bd |= edge[k];
    }
}

static void cubic(double f, float *a) {
    double f2 = f * f, f3 = f2 * f;
    a[0] = (float)((-f + 2 * f2 - f3) / 2); a[1] = (float)((2 - 5 * f2 + 3 * f3) / 2);
    a[2] = (float)((f + 4 * f2 - 3 * f3) / 2); a[3] = (float)((f3 - f2) / 2);
}

static void slope(double f, float *a) {
    double f2 = f * f;
    a[0] = (float)((-1 + 4 * f - 3 * f2) / 2); a[1] = (float)((-10 * f + 9 * f2) / 2);
    a[2] = (float)((1 + 8 * f - 9 * f2) / 2); a[3] = (float)((3 * f2 - 2 * f) / 2);
}

/* 左の窓 L の形 m と同じ物を、右の画 R の同じ行（dv だけ下）で探す */
static int match(const uint8_t *L, const uint8_t *R, const uint8_t *m, int hh, int ww, int y0, int x0, int h, int w,
                 double s0, double dv, double *s_out, double *q_out) {
    enum { SE = 3 };
    static float S[MW * (MW + MP + 4)], lv[MW * MW], gl[MW * MW];
    static int at[MW * MW];
    const int kv = (int)floor(dv), pad = (int)s0 + SE + 5, W = pad + w + 4;
    if (pad > MP || pad < 0) return 0;
    float a[4], c[4], g4[4];
    cubic(dv - kv, a);
    for (int y = 0; y < h; y++) {
        const uint8_t *r[4];
        for (int i = 0; i < 4; i++) {
            int yy = y0 + kv - 1 + y + i;
            r[i] = R + (size_t)(yy < 0 ? 0 : yy > hh - 1 ? hh - 1 : yy) * ww;
        }
        for (int x = 0; x < W; x++) {
            int xx = x0 - pad + x;
            xx = xx < 0 ? 0 : xx > ww - 1 ? ww - 1 : xx;
            S[y * W + x] = a[0] * r[0][xx] + a[1] * r[1][xx] + a[2] * r[2][xx] + a[3] * r[3][xx];
        }
    }
    int n = 0;
    for (int y = 0; y < h; y++)       /* 1 画素太らせた形（輪郭も使う）。左右の端は使わない */
        for (int x = 1; x < w - 1; x++) {
            const uint8_t *p = m + y * w + x;
            if (p[0] || (y && p[-w]) || (y < h - 1 && p[w]) || p[-1] || p[1]) at[n++] = y * w + x;
        }
    if (n > 450) {
        int st = (n + 449) / 450, k = 0;
        for (int i = 0; i < n; i += st) at[k++] = at[i];
        n = k;
    }
    if (!n) return 0;
    for (int i = 0; i < n; i++) {
        int y = at[i] / w, x = at[i] % w;
        const uint8_t *l = L + (size_t)(y0 + y) * ww + x0 + x;
        lv[i] = l[0];
        gl[i] = ((float)l[1] - l[-1]) / 2;
        at[i] = y * W + x + pad;
    }
    const int c0 = (int)rint(s0), N = h * W;
    double cost[2 * SE + 1];
    int b = 0;
    for (int j = 0; j <= 2 * SE; j++) {
        cost[j] = 0;
        for (int i = 0; i < n; i++) {
            int k = at[i] - c0 - (j - SE);
            cost[j] += fabsf(lv[i] - S[k < 0 ? 0 : k > N - 1 ? N - 1 : k]);
        }
        if (cost[j] < cost[b]) b = j;
    }
    double s = c0 + b - SE, err = 0;
    if (b > 0 && b < 2 * SE) {
        double d = cost[b - 1] + cost[b + 1] - 2 * cost[b];
        if (d > 0) s += 0.5 * (cost[b - 1] - cost[b + 1]) / d;
    }
    for (int it = 0; it < 8; it++) {
        const int k = (int)ceil(s);
        double den = 0, num = 0;
        cubic(k - s, c);
        slope(k - s, g4);
        err = 0;
        for (int i = 0; i < n; i++) {
            int j = at[i] - k - 1;
            const float *t = S + (j < 0 ? 0 : j > N - 4 ? N - 4 : j);
            float e = lv[i] - (t[0] * c[0] + t[1] * c[1] + t[2] * c[2] + t[3] * c[3]);
            float g = -(t[0] * g4[0] + t[1] * g4[1] + t[2] * g4[2] + t[3] * g4[3] + gl[i]) / 2;
            float wt = 1 / sqrtf(1 + e / 8 * (e / 8));
            den += wt * g * g;
            num += wt * g * e;
            err += fabsf(e);
        }
        if (den < 1) return 0;
        double ds = num / den;
        ds = ds < -0.5 ? -0.5 : ds > 0.5 ? 0.5 : ds;
        s += ds;
        if (fabs(ds) < 0.01) break;
    }
    if (fabs(s - s0) > SE + 1.5) return 0;
    int hist[256] = {0}, half = h * w / 2, sum = 0, lo = -1, hi = -1;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) hist[L[(size_t)(y0 + y) * ww + x0 + x]]++;
    for (int i = 0; i < 256 && hi < 0; i++) {
        sum += hist[i];
        if (lo < 0 && sum >= half) lo = i;
        if (sum > half) hi = i;
    }
    const double md = h * w % 2 ? hi : (lo + hi) / 2.0;
    double con = 0;
    for (int i = 0; i < n; i++) con += fabs(lv[i] - md);
    *s_out = s;
    *q_out = err / n / (con / n + 1);
    return 1;
}

/* 1 点を測る。画は 1 画素 1 バイト、幅 ww・高さ hh。戻り値: 1 = 測れた（out に u, v, 視差）、0 = 測れない */
int ir_measure(const uint8_t *ir, const uint8_t *b0, const uint8_t *b1, const uint8_t *b2, int hh, int ww,
               double u, double v, double s0, const double *vc, const par_t *q, double *out) {
    static float d[MW * MW];
    static uint8_t m[MW * MW], f[MW * MW];
    if (!(u >= 0 && u < ww && v >= 0 && v < hh)) return 0;
    const double w1 = 18 + 2 * s0;
    int y0 = 0, y1, x0 = 0, x1, h = 0, w = 0, ok = 0;
    for (int t = 0; t < 2; t++) {
        const int W = t ? 52 : (int)(w1 < 26 ? 26 : w1 > 44 ? 44 : w1);
        y0 = (int)v - W; y1 = (int)v + W; x0 = (int)u - W; x1 = (int)u + W;
        if (y0 < 0) y0 = 0;
        if (x0 < 0) x0 = 0;
        if (y1 > hh) y1 = hh;
        if (x1 > ww) x1 = ww;
        h = y1 - y0; w = x1 - x0;
        if (h < 12 || w < 12) return 0;
        for (int y = 0; y < h; y++) {
            const size_t o = (size_t)(y0 + y) * ww + x0;
            for (int x = 0; x < w; x++) {
                int a = b0[o + x], c = a;
                if (b2) {             /* 3 枚の真ん中 */
                    int b = b1[o + x], e = b2[o + x], lo = a < b ? a : b, hi = a < b ? b : a;
                    c = e < lo ? lo : e > hi ? hi : e;
                }
                d[y * w + x] = (float)(ir[o + x] - c);
            }
        }
        ok = shape(d, h, w, u - x0, v - y0, q, m);
        if (ok >= 0) break;
    }
    if (ok <= 0) return 0;
    memset(f, 0, (size_t)h * w);      /* 行と列の、端から端までをうめる */
    for (int y = 0; y < h; y++) {
        int a = 0, b = w - 1;
        while (a < w && !m[y * w + a]) a++;
        while (b >= a && !m[y * w + b]) b--;
        for (int x = a; x <= b; x++) f[y * w + x] = 1;
    }
    for (int x = 0; x < w; x++) {
        int a = 0, b = h - 1;
        while (a < h && !m[a * w + x]) a++;
        while (b >= a && !m[b * w + x]) b--;
        for (int y = a; y <= b; y++) f[y * w + x] = 1;
    }
    long sx = 0, sy = 0, n = 0;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            if (f[y * w + x]) { sx += x; sy += y; n++; }
    const double cu = x0 + (double)sx / n, cv = y0 + (double)sy / n;
    double s, e;
    if (!match(ir, ir + (size_t)hh * ww, m, hh, ww, y0, x0, h, w, s0, vc[0] + vc[1] * (cu - 423) / 400 + vc[2] * (cv - 240) / 200, &s, &e) || e > q->qual) return 0;
    out[0] = cu; out[1] = cv; out[2] = s;
    return 1;
}

/* ---- 軌跡 ---- */
typedef struct {
    double R[9], foot[3], fx, fy, ppx, ppy, fB, can_r;                          /* カメラ（P = X·R + foot） */
    double uv0, uv1, uv_depth, dd0, dd1, dd_depth, dd_all, tau, b_sd, k_sd, k0, k_max, h, g; /* 点の揺れと、見込み */
} fit_t;

enum { NP = 64, NN = 256, NQ = 10 }; /* 点・節の数の上限、求める数 */

static void rk4(double *y, double k, double h, const double *a) {
    double hh = h / 2, h6 = h / 6, q, a0[3], b[3], c[3], d[3], e[3], f[3], g[3], *v = y + 3;
    q = k * sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    for (int i = 0; i < 3; i++) { a0[i] = a[i] - q * v[i]; b[i] = v[i] + hh * a0[i]; }
    q = k * sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    for (int i = 0; i < 3; i++) { c[i] = a[i] - q * b[i]; d[i] = v[i] + hh * c[i]; }
    q = k * sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    for (int i = 0; i < 3; i++) { e[i] = a[i] - q * d[i]; f[i] = v[i] + h * e[i]; }
    q = k * sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
    for (int i = 0; i < 3; i++) {
        g[i] = a[i] - q * f[i];
        y[i] += h6 * (v[i] + 2 * b[i] + 2 * d[i] + f[i]);
    }
    for (int i = 0; i < 3; i++) v[i] += h6 * (a0[i] + 2 * c[i] + 2 * e[i] + g[i]);
}

static void nodes(const double *s, int n, double h, double k, const double *a, double (*Y)[6]) {
    memcpy(Y[0], s, sizeof Y[0]);
    for (int i = 0; i < n; i++) {
        memcpy(Y[i + 1], Y[i], sizeof Y[0]);
        rk4(Y[i + 1], k, h, a);
    }
}

static void mul3(const double *a, const double *b, double *c) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) c[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
}

static void sens(double (*Y)[6], int n, double h, double k, double (*P)[9]) {
    double V[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, J[9], J2[9], J3[9], E[9], F[9], q[9];
    memset(P[0], 0, sizeof P[0]);
    for (int m = 0; m < n; m++) {
        double v[3], s = 0;
        for (int i = 0; i < 3; i++) { v[i] = 0.5 * (Y[m][3 + i] + Y[m + 1][3 + i]); s += v[i] * v[i]; }
        s = sqrt(s);
        for (int i = 0; i < 9; i++) J[i] = -k * h * (s * (i % 4 == 0) + v[i / 3] * v[i % 3] / (s > 1e-9 ? s : 1e-9));
        mul3(J, J, J2);
        mul3(J2, J, J3);
        for (int i = 0; i < 9; i++) {
            E[i] = (i % 4 == 0) + J[i] + J2[i] / 2 + J3[i] / 6;
            F[i] = h * ((i % 4 == 0) + J[i] / 2 + J2[i] / 6);
        }
        mul3(F, V, q);
        for (int i = 0; i < 9; i++) P[m + 1][i] = P[m][i] + q[i];
        mul3(E, V, q);
        memcpy(V, q, sizeof V);
    }
}

static void herm(double (*Y)[6], double h, int j, double t, double *x) {
    double t2 = t * t, t3 = t2 * t, a = 2 * t3 - 3 * t2 + 1, b = (t3 - 2 * t2 + t) * h, c = -2 * t3 + 3 * t2, d = (t3 - t2) * h;
    for (int i = 0; i < 3; i++) x[i] = a * Y[j][i] + b * Y[j][3 + i] + c * Y[j + 1][i] + d * Y[j + 1][3 + i];
}

/* 対称な正の行列 A（n×n、幅 w）を L·Lᵀ に（下の半分だけ書く）。1 = できた */
static int chol(double *A, int n, int w) {
    for (int i = 0; i < n; i++)
        for (int j = 0; j <= i; j++) {
            double s = A[i * w + j];
            for (int k = 0; k < j; k++) s -= A[i * w + k] * A[j * w + k];
            if (i == j) {
                if (!(s > 0)) return 0;
                A[i * w + i] = sqrt(s);
            } else A[i * w + j] = s / A[j * w + j];
        }
    return 1;
}

static void fwd(const double *L, int n, int w, double *x) { /* x ← L⁻¹ x */
    for (int i = 0; i < n; i++) {
        double s = x[i];
        for (int k = 0; k < i; k++) s -= L[i * w + k] * x[k];
        x[i] = s / L[i * w + i];
    }
}

/* 位置と速さ s・空気抵抗 k・曲がり b を求める（irpt.py の fit_np）。d は視差。戻り値: 1 = できた、0 = 使えない、-1 = 点が多すぎる */
int ir_fit(int n, const double *t, const double *u, const double *v, const double *d, const uint8_t *ir, double *s, double *k, double *b,
           const double *bm, const fit_t *q, int iters, double *cov, double *res) {
    static double Lu[NP * NP], Ld[NP * NP], Y[NN + 1][6], Y2[NN + 1][6], P[NN + 1][9], J[NQ][3 * NP], r[3 * NP];
    double tau[NP], fr[NP], pr[NQ] = {0}, a[3], A[NQ * NQ], Li[NQ * NQ];
    int jj[NP], m;
    if (n > NP || n < 1) return -1;
    for (int i = 0; i < n; i++) tau[i] = t[i] - t[0];
    m = (int)ceil(tau[n - 1] / q->h - 1e-9);
    if (m < 1) m = 1;
    if (m > NN) return -1;
    for (int i = 0; i < n; i++) {
        double sn = tau[i] / q->h;
        int j = (int)floor(sn);
        jj[i] = j < 0 ? 0 : j > m - 1 ? m - 1 : j;
        fr[i] = sn - jj[i];
    }
    for (int i = 0; i < n; i++)
        for (int j = 0; j <= i; j++) {
            double e = exp(-fabs(t[i] - t[j]) / q->tau), f = i == j ? (ir[i] ? q->uv0 : q->uv_depth) : 0, g = i == j ? (ir[i] ? q->dd0 : q->dd_depth) : 0;
            Lu[i * n + j] = q->uv1 * q->uv1 * e + f * f;
            Ld[i * n + j] = q->dd1 * q->dd1 * e + q->dd_all * q->dd_all + g * g;
        }
    if (!chol(Lu, n, n) || !chol(Ld, n, n)) return 0;
    pr[6] = 1 / (q->k_sd * q->k_sd);
    pr[7] = pr[8] = pr[9] = 1 / (q->b_sd * q->b_sd);
    for (int it = 0; it < iters; it++) {
        a[0] = b[0]; a[1] = b[1]; a[2] = b[2] - q->g;
        nodes(s, m, q->h, *k, a, Y);
        if (!it) {
            sens(Y, m, q->h, *k, P);
            nodes(s, m, q->h, *k + 0.02, a, Y2);
        }
        for (int i = 0; i < n; i++) {
            double X[3], C[3], nn = 0;
            herm(Y, q->h, jj[i], fr[i], X);
            for (int c = 0; c < 3; c++) { C[c] = X[0] * q->R[c] + X[1] * q->R[3 + c] + X[2] * q->R[6 + c] + q->foot[c]; nn += C[c] * C[c]; }
            nn = 1 - q->can_r / sqrt(nn);
            for (int c = 0; c < 3; c++) C[c] *= nn;
            const double iz = 1 / C[2], x = C[0] * iz, y = C[1] * iz;
            res[3 * i] = r[i] = q->fx * x + q->ppx - u[i];
            res[3 * i + 1] = r[n + i] = q->fy * y + q->ppy - v[i];
            res[3 * i + 2] = r[2 * n + i] = q->fB * iz - d[i];
            if (it) continue;
            double X2[3];                /* 傾きは、初めの物を使い続ける */
            herm(Y2, q->h, jj[i], fr[i], X2);
            for (int c = 0; c < NQ; c++) {
                double D[3], G[3];
                for (int e = 0; e < 3; e++)
                    D[e] = c < 3 ? c == e : c < 6 ? (1 - fr[i]) * P[jj[i]][3 * e + c - 3] + fr[i] * P[jj[i] + 1][3 * e + c - 3]
                         : c == 6 ? (X2[e] - X[e]) / 0.02 : (c - 7 == e) * 0.5 * tau[i] * tau[i];
                for (int e = 0; e < 3; e++) G[e] = D[0] * q->R[e] + D[1] * q->R[3 + e] + D[2] * q->R[6 + e];
                J[c][i] = q->fx * iz * (G[0] - x * G[2]);
                J[c][n + i] = q->fy * iz * (G[1] - y * G[2]);
                J[c][2 * n + i] = -q->fB * iz * iz * G[2];
            }
        }
        if (!it) {
            for (int c = 0; c < NQ; c++) { fwd(Lu, n, n, J[c]); fwd(Lu, n, n, J[c] + n); fwd(Ld, n, n, J[c] + 2 * n); }
            for (int c = 0; c < NQ; c++)
                for (int e = 0; e <= c; e++) {
                    double w = c == e ? pr[c] + 1e-9 : 0;
                    for (int i = 0; i < 3 * n; i++) w += J[c][i] * J[e][i];
                    A[c * NQ + e] = w;
                }
            if (!chol(A, NQ, NQ)) return 0;
            for (int c = 0; c < NQ; c++) { /* cov = A⁻¹ = L⁻ᵀ L⁻¹ */
                double x[NQ] = {0};
                x[c] = 1;
                fwd(A, NQ, NQ, x);
                for (int e = 0; e < NQ; e++) Li[e * NQ + c] = x[e];
            }
            for (int c = 0; c < NQ; c++)
                for (int e = 0; e < NQ; e++) {
                    double w = 0;
                    for (int i = 0; i < NQ; i++) w += Li[i * NQ + c] * Li[i * NQ + e];
                    cov[c * NQ + e] = w;
                }
        }
        fwd(Lu, n, n, r);
        fwd(Lu, n, n, r + n);
        fwd(Ld, n, n, r + 2 * n);
        double gr[NQ], st[NQ], vm = 0, bx = 0;
        for (int c = 0; c < NQ; c++) {
            gr[c] = pr[c] * (c == 6 ? *k - q->k0 : c > 6 ? b[c - 7] - bm[c - 7] : 0);
            for (int i = 0; i < 3 * n; i++) gr[c] += J[c][i] * r[i];
        }
        for (int c = 0; c < NQ; c++) {
            st[c] = 0;
            for (int e = 0; e < NQ; e++) st[c] += cov[c * NQ + e] * gr[e];
        }
        for (int c = 0; c < 6; c++) {
            s[c] -= st[c];
            if (!isfinite(s[c])) return 0;
            if (c > 2 && fabs(s[c]) > vm) vm = fabs(s[c]);
        }
        *k -= st[6];
        *k = *k > q->k_max ? q->k_max : *k > 0 ? *k : 0;
        for (int c = 0; c < 3; c++) {
            b[c] -= st[7 + c];
            if (fabs(b[c]) > bx) bx = fabs(b[c]);
        }
        if (vm > 50 || bx > 5) return 0;
    }
    return 1;
}

/* s から dt 秒あと（前でもよい）の位置と速さ。a は、いつも掛かる加速度（曲がりと重力） */
void ir_state(const double *s, double dt, double k, const double *a, double h, double *out) {
    memcpy(out, s, 6 * sizeof *s);
    if (fabs(dt) < 1e-9) return;
    int n = (int)ceil(fabs(dt) / h - 1e-9);
    if (n < 1) n = 1;
    for (int i = 0; i < n; i++) rk4(out, k, dt / n, a);
}

/* 下りで高さ rim を通る時刻（s からの秒）と位置を out に。1 = 通る */
int ir_cross(const double *s, double k, const double *a, double rim, double h, double t_max, double *out) {
    double Y[2][6], x[3];
    memcpy(Y[0], s, sizeof Y[0]);
    for (int i = 0, n = (int)(t_max / h); i < n; i++) {
        memcpy(Y[1], Y[0], sizeof Y[0]);
        rk4(Y[1], k, h, a);
        if (Y[1][5] < 0 && Y[1][2] < rim && rim <= Y[0][2]) {
            double f = (Y[0][2] - rim) / (Y[0][2] - Y[1][2]);
            for (int j = 0; j < 3; j++) {
                double f2 = f * f, dz = (6 * f2 - 6 * f) * Y[0][2] + (3 * f2 - 4 * f + 1) * h * Y[0][5] + (-6 * f2 + 6 * f) * Y[1][2] + (3 * f2 - 2 * f) * h * Y[1][5];
                herm(Y, h, 0, f, x);
                f -= (x[2] - rim) / dz;
            }
            herm(Y, h, 0, f, out + 1);
            out[0] = i * h + f * h;
            return 1;
        }
        memcpy(Y[0], Y[1], sizeof Y[0]);
    }
    return 0;
}

/* 10×10 の共分散 cov から、高さ rim を通る所の不確かさ（2×2、m²）を out に。1 = できた */
int ir_spread(const double *s, double k, const double *a, const double *cov, double rim, double h, double t_max, double *out) {
    static double Y[NN + 1][6], P[NN + 1][9];
    double c[4], c2[4], J[2][NQ];
    if (!ir_cross(s, k, a, rim, h, t_max, c)) return 0;
    int m = (int)ceil(c[0] / h - 1e-9);
    if (m < 1) m = 1;
    if (m > NN) return 0;
    nodes(s, m, c[0] / m, k, a, Y);
    sens(Y, m, c[0] / m, k, P);
    const double vz = -Y[m][5] > 0.5 ? -Y[m][5] : 0.5;
    const int has = ir_cross(s, k + 0.03, a, rim, h, t_max, c2);
    for (int i = 0; i < 2; i++) {
        const double g = Y[m][3 + i] / vz;
        for (int j = 0; j < 3; j++) {
            J[i][j] = (i == j) + g * (j == 2);
            J[i][3 + j] = P[m][3 * i + j] + g * P[m][6 + j];
            J[i][7 + j] = 0.5 * c[0] * c[0] * ((i == j) + g * (j == 2));
        }
        J[i][6] = has ? (c2[1 + i] - c[1 + i]) / 0.03 : 0;
    }
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) {
            double w = 0;
            for (int e = 0; e < NQ; e++)
                for (int f = 0; f < NQ; f++) w += J[i][e] * cov[e * NQ + f] * J[j][f];
            out[2 * i + j] = w;
        }
    return 1;
}

/* ---- ゴミ箱の輪郭（rim.py の dark_mask・_silhouette・bin_silhouette と、spot.py の near_iou と同じ計算） ---- */
typedef struct { double R[9], foot[3], fx, fy, ppx, ppy, h, rim, bin_h, r_top, r_bot, base_r; } bin_t; /* h: カメラの高さ */

typedef struct {                      /* 画素ごとの、中心によらない値 */
    float *dx, *dy, *dz, *X, *Y, *ai, *a4, *bi, *b4;
    int32_t *m, *dn;                  /* 暗いか、下向きか（-1 = はい、0 = いいえ） */
    int n;
} ray_t;

enum { NCH = 11, BLK = 512, NCAND = 441 };

/* 4 つずつまとめて計算する（gcc は、このループを自分ではまとめてくれなかった）。比べた結果は -1 か 0 */
typedef float v4f __attribute__((vector_size(16), aligned(4)));
typedef int32_t v4i __attribute__((vector_size(16), aligned(4)));
#if defined(__aarch64__)
#include <arm_neon.h>
static inline v4f sqrt4(v4f a) { return (v4f)vsqrtq_f32((float32x4_t)a); }
#elif defined(__SSE2__)
#include <emmintrin.h>
static inline v4f sqrt4(v4f a) { return (v4f)_mm_sqrt_ps((__m128)a); }
#else
static inline v4f sqrt4(v4f a) { for (int i = 0; i < 4; i++) a[i] = sqrtf(a[i]); return a; }
#endif
#define V4(p) (*(const v4f *)(p))
#define SEL(c, a, b) ((v4f)(((v4i)(a) & (c)) | ((v4i)(b) & ~(c))))

static void ray_at(ray_t *r, float *p, int cap) {
    float **q[] = {&r->dx, &r->dy, &r->dz, &r->X, &r->Y, &r->ai, &r->a4, &r->bi, &r->b4};
    for (int i = 0; i < 9; i++) *q[i] = p + (size_t)i * cap;
    r->m = (int32_t *)(p + (size_t)9 * cap);
    r->dn = (int32_t *)(p + (size_t)10 * cap);
}

/* grow だけ太らせた形の、中心によらない値を入れる（dx・dy・dz・m は入っている） */
static void ray_pre(ray_t *r, const bin_t *g, double grow) {
    const double zb = g->rim - g->bin_h - grow, rb = g->r_bot + grow, rim = g->rim + grow, k = (g->r_top + grow - rb) / (rim - zb);
    for (int i = 0; i < r->n; i++) {
        const double dx = r->dx[i], dy = r->dy[i], dz = r->dz[i], t = (rim - g->h) / (dz < -1e-6 ? dz : -1e-6), q1 = k * dz;
        const double A = dx * dx + dy * dy - q1 * q1, B = dx * dx + dy * dy;
        r->X[i] = (float)(t * dx); r->Y[i] = (float)(t * dy); r->dn[i] = -(dz < -1e-6);
        r->ai[i] = (float)(0.5 / A); r->a4[i] = (float)(4 * A);
        r->bi[i] = (float)(0.5 / B); r->b4[i] = (float)(4 * B);
    }
}

/* 中心 c の形に当たる画素を数える（i0 から cnt 個。終わりの余りは、4 の倍数まで読む）。out: 当たって暗い、当たるか（下の駆動ベースでなくて）暗い、当たる。hit・bs は、要れば画素ごと */
static void bin_count(const ray_t *r, const bin_t *g, double grow, const double *c, int i0, int cnt, int32_t *out, int32_t *hit, int32_t *bs) {
    const float zb = (float)(g->rim - g->bin_h - grow), rb = (float)(g->r_bot + grow), rt2 = (float)((g->r_top + grow) * (g->r_top + grow));
    const float rim = (float)(g->rim + grow), h = (float)g->h, k = (float)((g->r_top - g->r_bot) / (g->bin_h + 2 * grow));
    const float ox = (float)-c[0], oy = (float)-c[1], q0 = rb + k * (h - zb), C = ox * ox + oy * oy - q0 * q0, C2 = (float)(ox * ox + oy * oy - g->base_r * g->base_r);
    const float *dx = r->dx + i0, *dy = r->dy + i0, *dz = r->dz + i0, *X = r->X + i0, *Y = r->Y + i0, *ai = r->ai + i0, *a4 = r->a4 + i0, *bi = r->bi + i0, *b4 = r->b4 + i0;
    const int32_t *m = r->m + i0, *dn = r->dn + i0;
    const v4f z4 = {0, 0, 0, 0};
    v4i both = {0, 0, 0, 0}, any = both, nh = both;
    for (int i = 0; i < cnt; i += 4) {
        const v4f px = ox + V4(X + i), py = oy + V4(Y + i), z_ = V4(dz + i), od = 2 * (ox * V4(dx + i) + oy * V4(dy + i));
        const v4f B = od - 2 * q0 * k * z_, D = B * B - V4(a4 + i) * C, t = (-B - sqrt4(SEL(D > z4, D, z4))) * V4(ai + i), z = h + t * z_;
        const v4f D2 = od * od - V4(b4 + i) * C2, s = sqrt4(SEL(D2 > z4, D2, z4)), za = h + (-od - s) * V4(bi + i) * z_, zc = h + (-od + s) * V4(bi + i) * z_;
        const v4i M = *(const v4i *)(m + i), on = cnt - i >= 4 ? (v4i){-1, -1, -1, -1} : (v4i){-1, cnt - i > 1 ? -1 : 0, cnt - i > 2 ? -1 : 0, 0};
        const v4i w = on & ((*(const v4i *)(dn + i) & (px * px + py * py < rt2)) | ((D > z4) & (t > z4) & (z >= zb) & (z <= rim)));
        const v4i e = on & ~w & (D2 > z4) & (SEL(za < zc, za, zc) < zb) & (SEL(za < zc, zc, za) > -0.05f);
        both -= w & M;                /* -1 を引いて数える */
        any -= on & (w | (M & ~e));
        nh -= w;
        for (int j = 0; j < 4 && i + j < cnt && hit; j++) {
            hit[i0 + i + j] = w[j] != 0;
            if (bs) bs[i0 + i + j] = e[j] != 0;
        }
    }
    for (int j = 0; j < 4; j++) { out[0] += both[j]; out[1] += any[j]; out[2] += nh[j]; }
}

/* 画（窓。左上が全体の画の (x0, y0)、幅 w・高さ h・1 行 si 画素）と、機体の無いときの明るさ（同じ窓、1 行 sb）から、near の近くのゴミ箱の中心を求める。
 * W×H: 画の全体。kk: 部屋の明るさの比。skip: 3 段で、画素を何個おきに見るか。grow: 重なりを見るときに太らせる長さ。
 * out: 中心 r・f、重なり（まわりだけ）、重なり（bin_silhouette の）、探した範囲の端に当たったか、輪郭が画の外へ切れているか。戻り値: 1 = 出た、0 = 画の外、-1 = 覚える所が無い */
int bin_fit(const uint8_t *im, int si, const float *br, int sb, int x0, int y0, int w, int h, int W, int H, const bin_t *g, double kk, double ratio, double black,
            const double *near, double search, const int *skip, double grow, double *out) {
    const double *R = g->R, step[3] = {0.02, 0.005, 0.00125}, half[3] = {search, 0.02, 0.005}, mg = search + 0.25;
    double um = 1e9, uM = -1e9, vm = 1e9, vM = -1e9, c[2] = {near[0], near[1]};
    for (int i = 0; i < 8; i++) {
        const double x[3] = {near[0] + (i & 1 ? mg : -mg), near[1] + (i & 2 ? mg : -mg), i & 4 ? g->rim : 0};
        double p[3];
        for (int j = 0; j < 3; j++) p[j] = x[0] * R[j] + x[1] * R[3 + j] + x[2] * R[6 + j] + g->foot[j];
        const double u = g->fx * p[0] / p[2] + g->ppx, v = g->fy * p[1] / p[2] + g->ppy;
        um = u < um ? u : um; uM = u > uM ? u : uM; vm = v < vm ? v : vm; vM = v > vM ? v : vM;
    }
    int u0 = um > x0 ? (int)um : x0, u1 = uM + 1 < x0 + w ? (int)(uM + 1) : x0 + w, v0 = vm > y0 ? (int)vm : y0, v1 = vM + 1 < y0 + h ? (int)(vM + 1) : y0 + h;
    if (u1 - u0 < 10 || v1 - v0 < 10) return 0;
    const int n = (u1 - u0) * (v1 - v0);
    const int cap = n + 8;            /* 4 つずつ読むので、少し余分に取る */
    float *buf = calloc((size_t)2 * NCH * cap, sizeof *buf);
    int32_t *hb = calloc((size_t)3 * cap, sizeof *hb);
    if (!buf || !hb) { free(buf); free(hb); return -1; }
    ray_t a, q;
    ray_at(&a, buf, cap);
    ray_at(&q, buf + (size_t)NCH * cap, cap);
    a.n = n;
    for (int v = v0, i = 0; v < v1; v++) {
        const uint8_t *l = im + (size_t)(v - y0) * si - x0;
        const float *b = br + (size_t)(v - y0) * sb - x0;
        const double y = (v - g->ppy) / g->fy;
        for (int u = u0; u < u1; u++, i++) {
            const double x = (u - g->ppx) / g->fx, e = b[u] - black;
            a.dx[i] = (float)(R[0] * x + R[1] * y + R[2]);
            a.dy[i] = (float)(R[3] * x + R[4] * y + R[5]);
            a.dz[i] = (float)(R[6] * x + R[7] * y + R[8]);
            a.m[i] = -(e > 3 && (l[u] - black) / kk < ratio * e);
        }
    }
    for (int s = 0; s < 3; s++) {
        static double cx[NCAND][2];
        static int32_t cnt[NCAND][3];
        const int K = (int)rint(half[s] / step[s]), nc = (2 * K + 1) * (2 * K + 1), sk = skip[s];
        if (nc > NCAND) { free(buf); free(hb); return -1; }
        for (int i = 0; i < nc; i++) {
            cx[i][0] = c[0] + (i / (2 * K + 1) - K) * step[s];
            cx[i][1] = c[1] + (i % (2 * K + 1) - K) * step[s];
        }
        q.n = 0;
        for (int i = 0; i < n; i += sk, q.n++) { q.dx[q.n] = a.dx[i]; q.dy[q.n] = a.dy[i]; q.dz[q.n] = a.dz[i]; q.m[q.n] = a.m[i]; }
        ray_pre(&q, g, 0);
        memset(cnt, 0, sizeof cnt);
        for (int i = 0; i < q.n; i += BLK)
            for (int j = 0; j < nc; j++) bin_count(&q, g, 0, cx[j], i, q.n - i < BLK ? q.n - i : BLK, cnt[j], 0, 0);
        double top = -1, sx = 0, sy = 0;
        int k = 0;
        for (int j = 0; j < nc; j++) {
            const double z = cnt[j][0] / (cnt[j][1] > 1 ? (double)cnt[j][1] : 1.0);
            if (z > top) top = z;
        }
        for (int j = 0; j < nc; j++)
            if (cnt[j][0] / (cnt[j][1] > 1 ? (double)cnt[j][1] : 1.0) > top - 0.002) { sx += cx[j][0]; sy += cx[j][1]; k++; }
        c[0] = sx / k;
        c[1] = sy / k;
    }
    int32_t t[3] = {0}, z[3] = {0}, *hit = hb, *bs = hb + cap, *wide = hb + 2 * cap;
    ray_pre(&a, g, 0);
    for (int i = 0; i < n; i += BLK) bin_count(&a, g, 0, c, i, n - i < BLK ? n - i : BLK, t, hit, bs);
    ray_pre(&a, g, grow);
    for (int i = 0; i < n; i += BLK) bin_count(&a, g, grow, c, i, n - i < BLK ? n - i : BLK, z, wide, 0);
    int both = 0, any = 0, cut = t[2] == 0;
    for (int i = 0; i < n; i++) {
        const int m = a.m[i] && wide[i] && !bs[i];
        both += hit[i] && m;
        any += hit[i] || m;
        if (hit[i]) {
            const int u = u0 + i % (u1 - u0), v = v0 + i / (u1 - u0);
            cut |= u <= 0 || v <= 0 || u >= W - 1 || v >= H - 1;
        }
    }
    free(buf);
    free(hb);
    const double e0 = fabs(c[0] - near[0]), e1 = fabs(c[1] - near[1]);
    out[0] = c[0]; out[1] = c[1];
    out[2] = both / (any > 1 ? (double)any : 1.0);
    out[3] = t[0] / (t[1] > 1 ? (double)t[1] : 1.0);
    out[4] = (e0 > e1 ? e0 : e1) > search;
    out[5] = cut;
    return 1;
}
