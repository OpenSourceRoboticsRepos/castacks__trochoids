// Monte Carlo driver for the paper's Sec. V. Links the unmodified library.
// Modes: timing | opt | indep | dubins | map | aligned   (see usage in main)
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
// Compile with -fno-access-control: read access to the private candidate set; no library code is changed.
#include "trochoids/trochoids.h"

using trochoids::Trochoid;
static const double TWOPI = 2 * M_PI;
static const double INF = std::numeric_limits<double>::infinity();
static const char *TYPES[4] = {"LSL", "LSR", "RSL", "RSR"};
static double m2pi(double a) { a = std::fmod(a, TWOPI); return a < 0 ? a + TWOPI : a; }
static double mpi(double a) { a = m2pi(a); return a > M_PI ? a - TWOPI : a; }

struct Case { double xs, ys, ps, xg, yg, pg, vw, pw, R, va; };

struct Sampler {
  std::mt19937_64 g; int proto;
  Sampler(uint64_t seed, int p) : g(seed), proto(p) {}
  double u(double a, double b) { return a + (b - a) * ((g() >> 11) * 0x1.0p-53); }
  Case next() {
    Case c; c.va = 20;
    c.xs = u(-1000, 1000); c.ys = u(-1000, 1000); c.xg = u(-1000, 1000); c.yg = u(-1000, 1000);
    c.ps = u(0, TWOPI); c.pg = u(0, TWOPI); c.pw = u(0, TWOPI); c.vw = u(1, 15);
    if (proto == 1) c.R = u(10, 1000);
    else if (proto == 2) c.R = u(10, 100);
    else if (proto == 3) c.R = 1 / u(0.01, 0.1);
    else c.R = 1 / u(0.001, 0.1);
    return c;
  }
};

static Trochoid make(const Case &c, bool cls) {
  Trochoid t;
  t.use_trochoid_classification = cls;
  t.problem.v = c.va; t.problem.max_kappa = 1 / c.R;
  t.problem.wind = {c.vw * cos(c.pw), c.vw * sin(c.pw)};
  t.problem.X0 = {c.xs, c.ys, c.ps}; t.problem.Xf = {c.xg, c.yg, c.pg};
  return t;
}

// Candidate set of the library: block 11..44, or 0 for the "within 4R" fallback; n = number of root searches.
static int candidates(const Case &c, int &n) {
  Trochoid t = make(c, true);
  const auto &p = t.problem;
  t.psi_w = trochoids::WrapTo2Pi(atan2(p.wind[1], p.wind[0]));  // same set-up as getTrochoid()
  double C = cos(t.psi_w), S = sin(t.psi_w);
  t.v = p.v; t.w = p.v * p.max_kappa; t.vw = std::hypot(p.wind[0], p.wind[1]);
  t.phi1 = trochoids::WrapTo2Pi(c.ps); t.phi2 = trochoids::WrapTo2Pi(c.pg);
  auto del = t.trochoid_classification(c.xs * C + c.ys * S, -c.xs * S + c.ys * C, c.xg * C + c.yg * S, -c.xg * S + c.yg * C);
  n = 0; int key = 0;
  for (auto &d : del) { n += d.first != d.second; key = key * 10 + (d.first > 0 ? 0 : 2) + (d.second > 0 ? 0 : 1) + 1; }
  // digits: 1 LSL, 2 LSR, 3 RSL, 4 RSR, in the order used by del_picker (unique for every block)
  static const std::map<int, int> B = {{3, 11}, {432, 12}, {42, 13}, {423, 14}, {312, 21}, {431, 22}, {4, 23}, {43, 24},
                                       {12, 31}, {1, 32}, {124, 33}, {243, 34}, {132, 41}, {13, 42}, {123, 43}, {2, 44}, {1324, 0}};
  auto it = B.find(key);
  return it == B.end() ? -1 : it->second;
}

struct Sol { double T = INF; int type = -1; double a1 = 0, ts = 0, a2 = 0, enderr = INF, wperr = INF; };

// Rebuild the controls from the waypoints (default spacing: 1 deg in turns, 100 equal steps on the straight),
// then propagate the dynamics myself and compare with the goal and with every waypoint.
static Sol rebuild_at(const Case &c, const Trochoid::Path &P, int shift) {
  Sol s; int N = P.size();
  if (N < 101) return s;
  auto X = [&](int i) { return std::get<0>(P[i]); };
  auto Y = [&](int i) { return std::get<1>(P[i]); };
  auto H = [&](int i) { return std::get<2>(P[i]); };
  int ns = 0; for (double t = 0; t < 1; t += 0.01) ns++;
  int i0 = -1;
  for (int i = 0; i + ns < N; i++) if (H(i) == H(i + 1) && H(i) == H(i + ns - 1)) { i0 = i; break; }
  if (i0 < 0) return s;
  if (shift && H(i0 + ns) != H(i0)) return s;
  i0 += shift;
  const double deg = M_PI / 180, wx = c.vw * cos(c.pw), wy = c.vw * sin(c.pw), hs = H(i0);
  double r1 = 0, r2 = 0; int d1 = 1, d2 = 1;
  if (i0 > 0) { r1 = mpi(hs - H(i0 - 1)); d1 = (i0 > 1 ? mpi(H(1) - H(0)) : r1) >= 0 ? 1 : -1; s.a1 = (i0 - 1) * deg + fabs(r1); }
  int j = i0 + ns, n2 = N - 1 - j;  // second turn: points j..N-2, the last point is the goal pushed by the library
  if (n2 > 0) { r2 = mpi(c.pg - H(N - 2)); d2 = (n2 > 1 ? mpi(H(j + 1) - H(j)) : r2) >= 0 ? 1 : -1; s.a2 = (n2 - 1) * deg + fabs(r2); }
  double gx = c.va * cos(hs) + wx, gy = c.va * sin(hs) + wy;
  s.ts = ((X(j) - X(i0)) * gx + (Y(j) - Y(i0)) * gy) / (gx * gx + gy * gy);
  const double w = c.va / c.R, t1 = s.a1 / w, t2 = s.a2 / w;
  s.T = t1 + s.ts + t2; s.type = (d1 > 0 ? 0 : 2) + (d2 > 0 ? 0 : 1);
  auto turn = [&](double &x, double &y, double &h, int d, double t) {
    double h2 = h + d * w * t;
    x += d * c.R * (sin(h2) - sin(h)) + wx * t; y += -d * c.R * (cos(h2) - cos(h)) + wy * t; h = h2; };
  double dev = 0, x, y, h;
  auto cmp = [&](int i) { dev = std::max(dev, std::max(std::hypot(X(i) - x, Y(i) - y), c.R * fabs(mpi(H(i) - h)))); };
  for (int i = 0; i < i0; i++) { x = c.xs; y = c.ys; h = c.ps; turn(x, y, h, d1, i * deg / w); cmp(i); }
  double x1 = c.xs, y1 = c.ys, h1 = c.ps; turn(x1, y1, h1, d1, t1);
  for (int i = 0; i < ns; i++) { double t = s.ts * i * 0.01; x = x1 + gx * t; y = y1 + gy * t; h = h1; cmp(i0 + i); }
  double x2 = x1 + gx * s.ts, y2 = y1 + gy * s.ts;
  for (int i = 0; i < n2; i++) { x = x2; y = y2; h = h1; turn(x, y, h, d2, i * deg / w); cmp(j + i); }
  x = x2; y = y2; h = h1; turn(x, y, h, d2, t2);
  s.enderr = std::max(std::hypot(x - c.xg, y - c.yg), c.R * fabs(mpi(h - c.pg)));
  s.wperr = dev; if (s.ts < -1e-9) s.enderr = INF;
  return s;
}

// If a turn point next to the straight has bitwise the same heading, the straight can start one point later: keep the split that fits.
static Sol rebuild(const Case &c, const Trochoid::Path &P) {
  Sol a = rebuild_at(c, P, 0);
  if (a.enderr <= .05 || (int)P.size() < 103) return a;
  Sol b = rebuild_at(c, P, 1);
  return b.enderr < a.enderr ? b : a;
}

// ---------- independent solver: Dubins lengths from circle geometry, R0 = 1, goal moving with minus the wind ----------
static void lengths(double dx, double dy, double a, double b, double L[8]) {
  // 0 LSL 1 LSR 2 RSL 3 RSR; 4,5 LRL (both middle circles); 6,7 RLR
  double lx1 = -sin(a), ly1 = cos(a), lx2 = dx - sin(b), ly2 = dy + cos(b);
  double rx1 = sin(a), ry1 = -cos(a), rx2 = dx + sin(b), ry2 = dy - cos(b);
  auto same = [&](double vx, double vy, int s) { double th = atan2(vy, vx); return m2pi(s * (th - a)) + std::hypot(vx, vy) + m2pi(s * (b - th)); };
  L[0] = same(lx2 - lx1, ly2 - ly1, 1); L[3] = same(rx2 - rx1, ry2 - ry1, -1);
  auto cross = [&](double vx, double vy, int s) {
    double q = vx * vx + vy * vy - 4; if (q < 0) return INF;
    double p = sqrt(q), th = atan2(vy, vx) + s * atan2(2., p);
    return m2pi(s * (th - a)) + p + m2pi(s * (th - b)); };
  L[1] = cross(rx2 - lx1, ry2 - ly1, 1); L[2] = cross(lx2 - rx1, ly2 - ry1, -1);
  auto ccc = [&](double vx, double vy, int s, double *o) {
    double D = std::hypot(vx, vy); o[0] = o[1] = INF; if (D > 4) return;
    double ph = atan2(vy, vx), ga = acos(D / 4);
    for (int k = 0; k < 2; k++) {
      double u = ph + (k ? -ga : ga), mx = 2 * cos(u) - vx, my = 2 * sin(u) - vy;
      double p1 = u + s * M_PI_2, p2 = atan2(my, mx) + s * M_PI_2;
      o[k] = m2pi(s * (p1 - a)) + m2pi(s * (p1 - p2)) + m2pi(s * (b - p2)); } };
  ccc(lx2 - lx1, ly2 - ly1, 1, L + 4); ccc(rx2 - rx1, ry2 - ry1, -1, L + 6);
}
struct Own { double T = INF, Tccc = INF; int type = -1; };
static Own own(const Case &c, double step) {
  Own o; const double k = c.va / c.R, wx = c.vw * cos(c.pw) / c.va, wy = c.vw * sin(c.pw) / c.va;
  const double dx = (c.xg - c.xs) / c.R, dy = (c.yg - c.ys) / c.R, r = c.vw / c.va;
  auto f = [&](double t, double F[8]) { lengths(dx - wx * t, dy - wy * t, c.ps, c.pg, F); for (int i = 0; i < 8; i++) F[i] -= t; };
  double t0 = std::hypot(dx, dy) / (1 + r) * (1 - 1e-9), tmax = (std::hypot(dx, dy) + 30) / (1 - r) + 30, A[8], B[8], M[8];
  f(t0, A);
  for (double t = t0; t < tmax; t += step) {
    f(t + step, B); double best = INF, bc = INF; int bt = -1;
    for (int i = 0; i < 8; i++) {
      if (!(A[i] >= 0 && B[i] < 0)) continue;
      double lo = t, hi = t + step;
      for (int q = 0; q < 50; q++) { double m = (lo + hi) / 2; f(m, M); (M[i] >= 0 ? lo : hi) = m; }
      f(lo, M); double e1 = fabs(M[i]); f(hi, M);
      if (e1 > 1e-6 || fabs(M[i]) > 1e-6) continue;  // a 2*pi jump or a limit of existence, not a rendezvous
      if (i < 4) { if (hi < best) { best = hi; bt = i; } } else bc = std::min(bc, hi);
    }
    if (bc < INF && o.Tccc == INF) o.Tccc = bc / k;
    if (best < INF) { o.T = best / k; o.type = bt; return o; }
    std::copy(B, B + 8, A);
  }
  return o;
}
static double tol(double T) { return std::max(1e-4, 1e-6 * T); }
static void print_case(FILE *f, const Case &c) { fprintf(f, "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", c.xs, c.ys, c.ps, c.xg, c.yg, c.pg, c.vw, c.pw, c.R); }
static const char *HEAD = "xs,ys,psis,xg,yg,psig,vw,psiw,R";
using Clock = std::chrono::steady_clock;
static double ms(Clock::time_point a, Clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); }

static void timing(int proto, long n, uint64_t seed, const std::string &out) {
  Sampler s(seed, proto); FILE *f = fopen(out.c_str(), "w");
  fprintf(f, "%s,ms_class,ms_all,T_class,T_all,type_all,block,roots\n", HEAD);
  for (long i = 0; i < n; i++) {
    Case c = s.next(); Trochoid a = make(c, true), b = make(c, false); Trochoid::Path pa, pb; double ta, tb;
    auto run = [](Trochoid &t, Trochoid::Path &p) { auto q = Clock::now(); p = t.getTrochoid(); return ms(q, Clock::now()); };
    if (i & 1) { ta = run(a, pa); tb = run(b, pb); } else { tb = run(b, pb); ta = run(a, pa); }
    int nr, bl = candidates(c, nr); Sol x = rebuild(c, pa), y = rebuild(c, pb);
    print_case(f, c); fprintf(f, ",%.6f,%.6f,%.9g,%.9g,%d,%d,%d\n", ta, tb, x.T, y.T, y.type, bl, nr);
  }
  fclose(f);
}
#pragma pack(push, 1)
struct Rec { double Tc, Ta; float enderr, wperr; int8_t tc, ta, block, roots; };
#pragma pack(pop)
static void opt(int proto, double seconds, uint64_t seed, const std::string &out) {
  Sampler s(seed, proto); FILE *f = fopen((out + ".bin").c_str(), "wb"), *g = fopen((out + "_bad.csv").c_str(), "w");
  fprintf(g, "i,%s,T_class,T_all,type_class,type_all,block,enderr,wperr,T_own,type_own\n", HEAD);
  auto t0 = Clock::now(); long n = 0, slow[2] = {0, 0}, nop[2] = {0, 0}, none = 0, m[2] = {0, 0};
  while (ms(t0, Clock::now()) < seconds * 1e3) for (int q = 0; q < 100; q++, n++) {
    Case c = s.next(); int nr, bl = candidates(c, nr), in = bl == 0;
    Sol a = rebuild(c, make(c, true).getTrochoid()), b = rebuild(c, make(c, false).getTrochoid());
    Rec r{a.T, b.T, (float)b.enderr, (float)b.wperr, (int8_t)a.type, (int8_t)b.type, (int8_t)bl, (int8_t)nr};
    fwrite(&r, sizeof r, 1, f); m[in]++;
    bool np = a.T == INF && b.T < INF, sl = !np && a.T > b.T + tol(b.T); none += b.T == INF; nop[in] += np; slow[in] += sl;
    if (np || sl || b.T == INF || b.enderr > .05 || b.wperr > .05) {
      Own o = own(c, .002); fprintf(g, "%ld,", n); print_case(g, c);
      fprintf(g, ",%.12g,%.12g,%d,%d,%d,%g,%g,%.12g,%d\n", a.T, b.T, a.type, b.type, bl, b.enderr, b.wperr, o.T, o.type); fflush(g);
    }
  }
  fclose(f); fclose(g);
  printf("opt proto=P%d n=%ld outside=%ld slower_out=%ld nopath_out=%ld inside=%ld slower_in=%ld nopath_in=%ld nopath_all4=%ld\n",
         proto, n, m[0], slow[0], nop[0], m[1], slow[1], nop[1], none);
}
static void indep(int proto, long n, uint64_t seed, const std::string &out, bool aligned) {
  Sampler s(seed, proto); FILE *f = fopen(out.c_str(), "w");
  fprintf(f, "%s,T_lib,type_lib,T_own,type_own,T_ccc,enderr,wperr,block\n", HEAD);
  long ok = 0, reach = 0, faster = 0, slower = 0, ccc = 0, nop = 0, out4 = 0, cccout = 0, noown = 0;
  for (long i = 0; i < n; i++) {
    Case c = s.next();
    if (aligned) {  // start, goal and headings exactly on the wind axis; wind along +x
      c.pw = 0; c.ys = c.yg = 0; c.ps = (s.g() & 1) ? M_PI : 0; c.pg = (s.g() & 1) ? M_PI : 0; }
    int nr, bl = candidates(c, nr); Sol a = rebuild(c, make(c, true).getTrochoid()); Own o = own(c, .02);
    double t = std::max(1e-3, 1e-5 * o.T);
    if (fabs(a.T - o.T) > t || a.T == INF) o = own(c, .001);
    ok += o.T < INF && fabs(a.T - o.T) <= t; noown += o.T == INF; reach += a.enderr <= .05 && a.wperr <= .05; nop += a.T == INF;
    faster += a.T < o.T - t; slower += a.T < INF && a.T > o.T + t; ccc += o.Tccc < o.T - t; out4 += bl != 0; cccout += bl != 0 && o.Tccc < o.T - t;
    print_case(f, c); fprintf(f, ",%.12g,%d,%.12g,%d,%.12g,%g,%g,%d\n", a.T, a.type, o.T, o.type, o.Tccc, a.enderr, a.wperr, bl);
  }
  fclose(f);
  printf("%s proto=P%d n=%ld agree=%ld reach_ok=%ld lib_faster=%ld lib_slower=%ld lib_nopath=%ld own_nopath=%ld ccc_faster=%ld outside=%ld ccc_faster_outside=%ld\n",
         aligned ? "aligned" : "indep", proto, n, ok, reach, faster, slower, nop, noown, ccc, out4, cccout);
}
static void dubins(long n, uint64_t seed) {
  Sampler s(seed, 1); long bad[2] = {0, 0}, cnt[2] = {0, 0}, badfull = 0; double worst = 0; Dubins::DubinsStateSpace D(1.0);
  for (long i = 0; i < n; i++) {
    double d = (i & 1) ? s.u(0.01, 10) : s.u(4, 200), a = s.u(0, TWOPI), b = s.u(0, TWOPI), L[8]; lengths(d, 0, a, b, L);
    double best = *std::min_element(L, L + 8), m = D.dubins_matrix({0, 0, a}, {d, 0, b}).length(), e = D.dubins({0, 0, a}, {d, 0, b}).length();
    int far = d > 4; cnt[far]++; badfull += fabs(e - best) > 1e-5; worst = std::max(worst, fabs(m - best));
    if (fabs(m - best) > 1e-5) { bad[far]++; if (bad[far] <= 5) printf("dubins mismatch d=%.12g a=%.12g b=%.12g matrix=%.9g own=%.9g\n", d, a, b, m, best); }
  }
  printf("dubins n=%ld far=%ld bad_far=%ld near=%ld bad_near=%ld bad_enumeration=%ld worst=%.3g\n", n, cnt[1], bad[1], cnt[0], bad[0], badfull, worst);
  double L[8]; lengths(4.01, 0, .36, 3.111, L); auto p = D.dubins_matrix({0, 0, .36}, {4.01, 0, 3.111});
  const char *q = "LSR"; std::string t; for (int i = 0; i < 3; i++) t += q[(int)p.type_[i]];
  printf("appendix type=%s matrix=%.9f own_LSL=%.9f own_LSR=%.9f own_RSL=%.9f own_RSR=%.9f\n", t.c_str(), p.length(), L[0], L[1], L[2], L[3]);
}
static void maps(int n, const std::string &out) {  // Fig. 5: columns panel,u,v,type,within4R
  FILE *f = fopen(out.c_str(), "w"); fprintf(f, "panel,u,v,type,block\n");
  for (int panel = 0; panel < 4; panel++) for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) {
    Case c{0, 0, 0, 470, 0, 0, 12.65, .322, 70, 20}; double u, v, U = (i + .5) / n * 2 - 1, V = (j + .5) / n * 2 - 1;
    if (panel < 2) { c.ps = u = U * M_PI; c.pg = v = V * M_PI; } else { c.ps = M_PI / 4; c.pg = 3 * M_PI / 4; c.xg = u = U * 1000; c.yg = v = V * 1000; }
    int ty, bl = 1, nr;
    if (panel % 2) { bl = candidates(c, nr); ty = rebuild(c, make(c, true).getTrochoid()).type; }
    else { auto p = Dubins::DubinsStateSpace(c.R).dubins_matrix({0, 0, c.ps}, {c.xg, c.yg, c.pg}); bl = std::hypot(c.xg, c.yg) > 4 * c.R;
      ty = (int)p.type_[1] != 1 ? -1 : ((int)p.type_[0] == 0 ? 0 : 2) + ((int)p.type_[2] == 0 ? 0 : 1); }
    fprintf(f, "%d,%.6g,%.6g,%d,%d\n", panel, u, v, ty, bl);
  }
  fclose(f);
}
int main(int ac, char **av) {
  if (ac < 6) { fprintf(stderr, "usage: mc_driver timing|opt|indep|aligned|dubins|map PROTO N_OR_SECONDS SEED OUT\n"); return 2; }
  std::string m = av[1], o = av[5]; int p = atoi(av[2]); double n = atof(av[3]); uint64_t s = strtoull(av[4], nullptr, 10);
  if (m == "timing") timing(p, n, s, o); else if (m == "opt") opt(p, n, s, o); else if (m == "indep") indep(p, n, s, o, false);
  else if (m == "aligned") indep(p, n, s, o, true); else if (m == "dubins") dubins(n, s); else if (m == "map") maps(n, o); else return 2;
  return 0;
}
