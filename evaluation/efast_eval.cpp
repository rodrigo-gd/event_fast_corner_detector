#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

struct Event { uint32_t t; uint16_t x, y; uint8_t p; };

static const int C3[16][2] = {{0,3},{1,3},{2,2},{3,1},{3,0},{3,-1},{2,-2},{1,-3},{0,-3},{-1,-3},{-2,-2},{-3,-1},{-3,0},{-3,1},{-2,2},{-1,3}};
static const int C4[20][2] = {{0,4},{1,4},{2,3},{3,2},{4,1},{4,0},{4,-1},{3,-2},{2,-3},{1,-4},{0,-4},{-1,-4},{-2,-3},{-3,-2},{-4,-1},{-4,0},{-4,1},{-3,2},{-2,3},{-1,4}};

static int W = 240, H = 180;
static bool LEGACY_WRAP = false;

static std::vector<Event> load(const char* path) {
  FILE* f = fopen(path, "rb");
  if (!f) { perror(path); exit(1); }
  fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
  std::vector<char> buf(n + 1);
  if (fread(buf.data(), 1, n, f) != (size_t)n) { perror("fread"); exit(1); }
  fclose(f); buf[n] = 0;
  std::vector<Event> ev; ev.reserve(n / 22);
  char* s = buf.data(); char* end = s + n;
  while (s < end) {
    char* e;
    double t = strtod(s, &e); if (e == s) break; s = e;
    long x = strtol(s, &e, 10); s = e;
    long y = strtol(s, &e, 10); s = e;
    long p = strtol(s, &e, 10); s = e;
    while (s < end && (*s == '\n' || *s == '\r' || *s == ' ')) ++s;
    ev.push_back({(uint32_t)(t * 1e6 + 0.5) + 1, (uint16_t)x, (uint16_t)y, (uint8_t)(p ? 1 : 0)});
  }
  return ev;
}

template <int L>
static bool arc_original(const uint32_t* sae, int x, int y, const int C[][2], int smin, int smax) {
  uint32_t v[L];
  for (int i = 0; i < L; ++i) v[i] = sae[(y + C[i][1]) * W + x + C[i][0]];
  for (int i = 0; i < L; ++i) {
    for (int s = smin; s <= smax; ++s) {
      if (v[i] < v[(i - 1 + L) % L]) continue;
      if (v[(i + s - 1) % L] < v[(i + s) % L]) continue;
      uint32_t mn = v[i];
      for (int j = 1; j < s; ++j) mn = std::min(mn, v[(i + j) % L]);
      bool brk = false;
      for (int j = s; j < L; ++j) if (v[(i + j) % L] >= mn) { brk = true; break; }
      if (!brk) return true;
    }
  }
  return false;
}

template <int L>
static bool arc_rtl(const uint32_t* sae, int x, int y, const int C[][2], int smin, int smax) {
  const int N = 8;
  uint32_t ts[N]; int idx[N];
  for (int j = 0; j < N; ++j) { ts[j] = 0; idx[j] = 0; }
  for (int base = 0; base < L; base += 4) {
    for (int i = 3; i >= 0; --i) {
      uint32_t t = sae[(y + C[base + i][1]) * W + x + C[base + i][0]];
      for (int j = N - 1; j >= 0; --j) {
        if (t > ts[j]) {
          for (int k = 1; k <= j; ++k) { ts[k - 1] = ts[k]; idx[k - 1] = idx[k]; }
          ts[j] = t; idx[j] = base + i;
          break;
        }
      }
    }
  }
  const int mid = L / 2 - 1;
  for (int len = smin; len <= smax; ++len) {
    int mn = idx[N - 1], mx = idx[N - 1], mnu = L - 1, mxl = 0;
    for (int j = N - 1; j >= N - len; --j) {
      mn = std::min(mn, idx[j]); mx = std::max(mx, idx[j]);
      int up = idx[j] > mid ? idx[j] : L;
      int lo = (LEGACY_WRAP ? idx[j] < mid : idx[j] <= mid) ? idx[j] : 0;
      mnu = std::min(mnu, up); mxl = std::max(mxl, lo);
    }
    if (mx - mn == len - 1) return true;
    if (mxl + L - mnu == len - 1 && mn == 0 && mx == L - 1) return true;
  }
  return false;
}

static inline bool inside(const Event& e) { return e.x >= 4 && e.x <= W - 5 && e.y >= 4 && e.y <= H - 5; }

enum Variant { DUAL, SINGLE, RTL, RTL_C5DAD90 };

static void run(const std::vector<Event>& ev, Variant v, std::vector<uint8_t>& flag) {
  std::vector<uint32_t> sae[2];
  sae[0].assign((size_t)W * H, 0); sae[1].assign((size_t)W * H, 0);
  flag.assign(ev.size(), 0);
  LEGACY_WRAP = (v == RTL_C5DAD90);
  for (size_t n = 0; n < ev.size(); ++n) {
    const Event& e = ev[n];
    if (e.x >= W || e.y >= H) continue;
    uint32_t* s = sae[v == DUAL ? e.p : 0].data();
    s[e.y * W + e.x] = e.t;
    if (!inside(e)) continue;
    bool c;
    if (v == RTL || v == RTL_C5DAD90) c = arc_rtl<16>(s, e.x, e.y, C3, 3, 6) && arc_rtl<20>(s, e.x, e.y, C4, 4, 8);
    else          c = arc_original<16>(s, e.x, e.y, C3, 3, 6) && arc_original<20>(s, e.x, e.y, C4, 4, 8);
    flag[n] = c;
  }
}

static double matched(const std::vector<Event>& ev, const std::vector<uint8_t>& A, const std::vector<uint8_t>& B, int r, uint32_t T) {
  std::vector<std::vector<uint32_t>> times((size_t)W * H);
  for (size_t n = 0; n < ev.size(); ++n) if (B[n]) times[ev[n].y * W + ev[n].x].push_back(ev[n].t);
  size_t tot = 0, hit = 0;
  for (size_t n = 0; n < ev.size(); ++n) {
    if (!A[n]) continue;
    ++tot;
    const Event& e = ev[n];
    uint32_t lo = e.t > T ? e.t - T : 0, hi = e.t + T;
    bool ok = false;
    for (int dy = -r; dy <= r && !ok; ++dy) for (int dx = -r; dx <= r && !ok; ++dx) {
      int x = e.x + dx, y = e.y + dy;
      if (x < 0 || y < 0 || x >= W || y >= H) continue;
      const auto& v = times[y * W + x];
      auto it = std::lower_bound(v.begin(), v.end(), lo);
      if (it != v.end() && *it <= hi) ok = true;
    }
    hit += ok;
  }
  return tot ? 100.0 * hit / tot : 0.0;
}

int main(int argc, char** argv) {
  if (argc < 2) { fprintf(stderr, "usage: %s events.txt [width height] [--bench]\n", argv[0]); return 1; }
  bool bench = false; std::vector<char*> pos;
  for (int i = 1; i < argc; ++i) { if (!strcmp(argv[i], "--bench")) bench = true; else pos.push_back(argv[i]); }
  if (pos.size() >= 3) { W = atoi(pos[1]); H = atoi(pos[2]); }
  std::vector<Event> ev = load(pos[0]);
  size_t N = ev.size(), Nin = 0;
  for (auto& e : ev) Nin += inside(e);
  double dur = N ? (ev.back().t - ev.front().t) * 1e-6 : 0;

  double peak[2] = {0, 0}; const uint32_t win[2] = {1000, 10000};
  for (int k = 0; k < 2; ++k) {
    size_t a = 0, best = 0;
    for (size_t b = 0; b < N; ++b) { while (ev[b].t - ev[a].t >= win[k]) ++a; best = std::max(best, b - a + 1); }
    peak[k] = best / (win[k] * 1e-6) / 1e6;
  }

  std::vector<uint8_t> D, S, R, Q;
  double ns[4];
  std::vector<uint8_t>* out[4] = {&D, &S, &R, &Q};
  for (int v = 0; v < 4; ++v) {
    auto t0 = std::chrono::steady_clock::now();
    run(ev, (Variant)v, *out[v]);
    ns[v] = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / N;
  }
  size_t nD = 0, nS = 0, nR = 0, nQ = 0, DS = 0, DR = 0, SR = 0, SQ = 0;
  for (size_t n = 0; n < N; ++n) {
    nD += D[n]; nS += S[n]; nR += R[n];
    DS += D[n] & S[n]; DR += D[n] & R[n]; SR += S[n] & R[n];
    nQ += Q[n]; SQ += S[n] & Q[n];
  }
  printf("file=%s\n", pos[0]);
  printf("events=%zu duration_s=%.2f mean_rate_keps=%.1f inside=%zu\n", N, dur, N / dur / 1e3, Nin);
  printf("peak_rate_meps 1ms=%.2f 10ms=%.2f\n", peak[0], peak[1]);
  printf("corners dual=%zu (%.2f%%) single=%zu (%.2f%%) rtl=%zu (%.2f%%)\n", nD, 100.0 * nD / N, nS, 100.0 * nS / N, nR, 100.0 * nR / N);
  printf("exact  single_vs_dual: recall=%.2f%% precision=%.2f%% ratio=%.3f\n", 100.0 * DS / nD, 100.0 * DS / nS, (double)nS / nD);
  printf("exact  rtl_vs_dual:    recall=%.2f%% precision=%.2f%% ratio=%.3f\n", 100.0 * DR / nD, 100.0 * DR / nR, (double)nR / nD);
  printf("exact  rtl_vs_single:  recall=%.2f%% precision=%.2f%%\n", 100.0 * SR / nS, 100.0 * SR / nR);
  printf("exact  rtl_c5dad90_vs_single: corners=%zu recall=%.2f%% precision=%.2f%%\n", nQ, 100.0 * SQ / nS, 100.0 * SQ / nQ);
  const int rs[] = {1, 3, 5}; const uint32_t Ts[] = {1000, 5000, 10000};
  for (int k = 0; k < 3; ++k) {
    printf("tol r=%d T=%ums  single_vs_dual: recall=%.2f%% precision=%.2f%% | rtl_vs_dual: recall=%.2f%% precision=%.2f%%\n",
           rs[k], Ts[k] / 1000, matched(ev, D, S, rs[k], Ts[k]), matched(ev, S, D, rs[k], Ts[k]),
           matched(ev, D, R, rs[k], Ts[k]), matched(ev, R, D, rs[k], Ts[k]));
  }
  if (bench) printf("software time per event (this CPU, single thread): dual=%.1f ns single=%.1f ns rtl_model=%.1f ns\n", ns[0], ns[1], ns[2]);
  return 0;
}
