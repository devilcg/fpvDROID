// SPDX-License-Identifier: GPL-2.0-or-later
// AERORUSH decoder. Clean-room FM/analog decode of the discriminator output, with PAL/NTSC colour.
// Pipeline: buffer ~1 field -> FM-click clip -> decimate to a colour-capable rate -> luma/chroma/sync
// split -> dual-polarity sync lock (2nd-order PLL) -> vertical-sync field alignment (technique borrowed
// from fpvDROID vert_sync.h, GPL, attributed) -> per-line burst-locked PAL/NTSC colour (delay-line) ->
// YUV->RGBX frame.
#include "aerorush_decode.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

namespace kp {

std::atomic<bool> g_aerorush_decoder{false};

namespace {

float percentile(const float *x, int n, double p) {
  if (n <= 0) return 0.f;
  float lo = x[0], hi = x[0];
  for (int i = 1; i < n; i++) { if (x[i] < lo) lo = x[i]; if (x[i] > hi) hi = x[i]; }
  if (hi <= lo) return lo;
  enum { B = 4096 };
  std::vector<int> h(B, 0);
  float scale = (B - 1) / (hi - lo);
  for (int i = 0; i < n; i++) { int b = (int)((x[i] - lo) * scale); if (b < 0) b = 0; if (b >= B) b = B - 1; h[b]++; }
  long target = (long)(p / 100.0 * (n - 1)), cum = 0; int bin = 0;
  for (bin = 0; bin < B; bin++) { cum += h[bin]; if (cum > target) break; }
  if (bin >= B) bin = B - 1;
  return lo + bin / scale;
}
float medianf(const float *x, int n) { return percentile(x, n, 50.0); }

void make_lowpass(std::vector<float> &h, int taps, double fs, double fc) {
  h.resize(taps); double sum = 0;
  for (int k = 0; k < taps; k++) {
    double t = k - (taps - 1) / 2.0;
    double s = (t == 0) ? 1.0 : std::sin(2 * M_PI * fc / fs * t) / (M_PI * (2 * fc / fs) * t);
    double win = 0.5 - 0.5 * std::cos(2 * M_PI * k / (taps - 1));
    h[k] = (float)(2 * fc / fs * s * win); sum += h[k];
  }
  for (int k = 0; k < taps; k++) h[k] /= (float)sum;
}
void fir(const float *x, int n, const float *h, int taps, std::vector<float> &out) {
  out.resize(n); int half = taps / 2, i0 = half, i1 = n - half;
  for (int i = 0; i < i0 && i < n; i++) { double a = 0; for (int k = 0; k < taps; k++) { int j = i + k - half; if (j >= 0 && j < n) a += (double)x[j] * h[k]; } out[i] = (float)a; }
  for (int i = i0; i < i1; i++) { const float *xp = x + i - half; float a = 0; for (int k = 0; k < taps; k++) a += xp[k] * h[k]; out[i] = a; }
  for (int i = (i1 > i0 ? i1 : i0); i < n; i++) { double a = 0; for (int k = 0; k < taps; k++) { int j = i + k - half; if (j >= 0 && j < n) a += (double)x[j] * h[k]; } out[i] = (float)a; }
}
float meanwin(const std::vector<float> &v, int a, int b) { if (b <= a) return 0.f; double s = 0; for (int i = a; i < b; i++) s += v[i]; return (float)(s / (b - a)); }

}  // namespace

using Cf = std::complex<float>;

void aerorush_decode(const std::vector<float> &din, double fs, int width, int height,
                     const FrameSink &sink, double t_end, std::vector<uint8_t> &scratch) {
  // Accumulate ~one field before decoding (fpvDROID feeds sub-field blocks; our decoder is batch).
  static thread_local std::vector<float> acc;
  if (fs <= 0) return;
  if (!din.empty()) acc.insert(acc.end(), din.begin(), din.end());
  const size_t need = (size_t)(fs * 0.032);   // ~1.6 fields: a full field with margin after the vsync
  if (acc.size() < need || acc.size() < 4000) return;
  if (acc.size() > need * 4) acc.erase(acc.begin(), acc.end() - need * 2);
  std::vector<float> d(acc);
  const int nd = (int)d.size();
  acc.clear();
  scratch.assign((size_t)width * height * 4, 0);
  auto emit_blank = [&] { if (sink) sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}}); };

  // FM-click clip (median +/- 6 MAD).
  { float md = medianf(d.data(), nd); std::vector<float> ad(nd); for (int i = 0; i < nd; i++) ad[i] = std::fabs(d[i] - md);
    float mad = 1.4826f * medianf(ad.data(), nd) + 1e-9f;
    for (int i = 0; i < nd; i++) { if (d[i] > md + 6 * mad) d[i] = md + 6 * mad; else if (d[i] < md - 6 * mad) d[i] = md - 6 * mad; } }

  // Decimate to a colour-capable rate. Target >= ~19 MHz: the 4.43 MHz chroma then has >=4.3 samples per cycle, so
  // the quadrature demod's cos/sin stay orthogonal. At ~13 MHz it was only 3 samples/cycle -> U/V crosstalk -> bands.
  int D = (int)(fs / 19.0e6); if (D < 1) D = 1;
  const double fsd = fs / D;
  const int ndd = nd / D;
  if (ndd < 4000) { emit_blank(); return; }
  auto firdec = [&](const std::vector<float> &h, std::vector<float> &out) {
    int taps = (int)h.size(), half = taps / 2; out.resize(ndd);
    for (int o = 0; o < ndd; o++) { int c = o * D; double a = 0;
      if (c >= half && c < nd - half) { const float *xp = d.data() + c - half; for (int k = 0; k < taps; k++) a += xp[k] * h[k]; }
      else { for (int k = 0; k < taps; k++) { int j = c + k - half; if (j >= 0 && j < nd) a += (double)d[j] * h[k]; } }
      out[o] = (float)a; }
  };
  std::vector<float> comp;
  if (D == 1) { comp.assign(d.begin(), d.end()); }            // already at a colour-capable rate: use it directly (pal.cpp)
  else { std::vector<float> haa; make_lowpass(haa, 25, fs, 0.45 * fsd); firdec(haa, comp); }  // anti-alias + decimate
  std::vector<float> hl; make_lowpass(hl, 25, fsd, 3.3e6);
  std::vector<float> luma; fir(comp.data(), ndd, hl.data(), 25, luma);
  std::vector<float> chroma(ndd); for (int i = 0; i < ndd; i++) chroma[i] = comp[i] - luma[i];
  std::vector<float> hs; make_lowpass(hs, 41, fsd, 0.4e6);
  std::vector<float> sync; fir(comp.data(), ndd, hs.data(), 41, sync);   // (was applying only 33 of 41 taps -> skewed sync)

  // geometry at fsd
  const double gmin = fsd / 17000.0, gmax = fsd / 15000.0;
  const int sw = (int)std::lround(4.7e-6 * fsd);
  const int bp0 = sw + (int)std::lround(1.5e-6 * fsd), bp1 = bp0 + (int)std::lround(2.5e-6 * fsd);
  const int bq0 = sw + (int)std::lround(0.9e-6 * fsd), bq1 = bq0 + (int)std::lround(2.2e-6 * fsd);  // colour burst
  const int a0 = (int)std::lround(10.5e-6 * fsd), a1 = a0 + (int)std::lround(51.0e-6 * fsd), W = a1 - a0;
  if (W <= 1) { emit_blank(); return; }
  const int Wout = width;

  // Dual-polarity sync lock; keep the sign whose luma field is more vertically coherent. The winning sign is stable
  // for a given link, so cache it and re-probe both polarities only every ~30 frames -> half the sync/PLL work.
  static thread_local int cached_sign = 0; static thread_local int since_probe = 0;
  int best_sign = 1; float best_coh = -2.f; std::vector<int> best_starts; double best_period = 0;
  std::vector<float> ss(ndd);
  int p_lo = 0, p_hi = 2;
  if (cached_sign != 0 && ++since_probe < 30) { p_lo = (cached_sign > 0) ? 0 : 1; p_hi = p_lo + 1; }
  else since_probe = 0;
  for (int p = p_lo; p < p_hi; p++) {
    float sgn = p ? -1.f : 1.f;
    for (int i = 0; i < ndd; i++) ss[i] = sgn * sync[i];
    float plo = percentile(ss.data(), ndd, 2.0), pmed = medianf(ss.data(), ndd), pthr = plo + 0.35f * (pmed - plo);
    std::vector<float> gaps; int prev = -1;
    for (int i = 1; i < ndd; i++) if (!(ss[i - 1] < pthr) && (ss[i] < pthr)) {
      if (prev >= 0) { int g = i - prev; if (g >= gmin && g <= gmax) gaps.push_back((float)g); } prev = i; }
    double spl = gaps.empty() ? fsd / 15625.0 : medianf(gaps.data(), (int)gaps.size());
    if (!(spl > gmin && spl < gmax)) spl = fsd / 15625.0;
    int first = -1; for (int i = 1; i < ndd; i++) if (!(ss[i - 1] < pthr) && (ss[i] < pthr)) { first = i; break; }
    if (first < 0) continue;
    std::vector<int> starts; starts.push_back(first);
    double pos = first, period = spl, win = 0.10 * spl; const double alpha = 0.22, beta = 0.006;
    while (pos + period < ndd) {
      double pred = pos + period; int bi = -1; double bd = 1e18;
      for (int i = (int)(pred - win); i <= (int)(pred + win); i++)
        if (i > 0 && i < ndd && !(ss[i - 1] < pthr) && (ss[i] < pthr) && std::fabs(i - pred) < bd) { bd = std::fabs(i - pred); bi = i; }
      if (bi >= 0) { double err = bi - pred; pos = pred + alpha * err; period += beta * err; if (period < gmin) period = gmin; if (period > gmax) period = gmax; }
      else pos = pred;
      starts.push_back((int)std::lround(pos));
    }
    std::vector<std::vector<float>> rows; std::vector<float> last; std::vector<float> sh;
    for (size_t li = 0; li < starts.size(); li++) { int s0 = starts[li]; if (s0 + a1 > ndd || s0 < 0) continue;
      float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) { float v = sgn * sync[i]; if (v < tip) tip = v; }
      sh.push_back(meanwin(ss, s0 + bp0, s0 + bp1) - tip); }
    float msh = sh.empty() ? 1.f : medianf(sh.data(), (int)sh.size());
    for (size_t li = 0; li < starts.size(); li++) { int s0 = starts[li]; if (s0 + a1 > ndd || s0 < 0) continue;
      float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) { float v = sgn * sync[i]; if (v < tip) tip = v; }
      float hgt = meanwin(ss, s0 + bp0, s0 + bp1) - tip;
      if (hgt >= 0.5f * msh && hgt <= 1.7f * msh) { float black = sgn * meanwin(luma, s0 + bp0, s0 + bp1);
        std::vector<float> row(Wout);
        for (int x = 0; x < Wout; x++) { int xi = (int)((double)x * (W - 1) / (Wout - 1)); row[x] = sgn * luma[s0 + a0 + xi] - black; }
        last = row; rows.push_back(std::move(row)); } else if (!last.empty()) rows.push_back(last); }
    if (rows.empty()) continue;
    double coh = 0; int cnt = 0;
    for (size_t r = 1; r < rows.size(); r++) { const auto &Aa = rows[r - 1], &Bb = rows[r];
      double ma = 0, mb = 0; for (int x = 0; x < Wout; x++) { ma += Aa[x]; mb += Bb[x]; } ma /= Wout; mb /= Wout;
      double sa = 0, sb = 0, sab = 0; for (int x = 0; x < Wout; x++) { double da = Aa[x] - ma, db = Bb[x] - mb; sa += da * da; sb += db * db; sab += da * db; }
      if (sa > 1e-9 && sb > 1e-9) { coh += sab / std::sqrt(sa * sb); cnt++; } }
    float coherence = cnt ? (float)(coh / cnt) : 0.f;
    if (coherence > best_coh) { best_coh = coherence; best_sign = (int)sgn; best_starts = starts; best_period = period; }
  }
  if (best_starts.empty() || best_period <= 0) { emit_blank(); return; }
  cached_sign = best_sign;
  const float sg = (float)best_sign;
  const double spl = best_period;
  const bool pal = (fsd / spl) < 15680.0;

  // subcarrier phase table, for the colour demod
  const double fsc = pal ? 4433618.75 : 3579545.0;
  std::vector<float> cosT(ndd), sinT(ndd);
  for (int i = 0; i < ndd; i++) { double a = 2 * M_PI * fsc / fsd * i; cosT[i] = (float)std::cos(a); sinT[i] = (float)std::sin(a); }

  // Vertical sync: a sliding ~2-line "fraction at sync level" peaks at the field's broad pulses.
  int fstart = -1;
  { std::vector<float> st(ndd); for (int i = 0; i < ndd; i++) st[i] = sg * sync[i];
    float tip = percentile(st.data(), ndd, 1.0), blank = percentile(st.data(), ndd, 55.0);
    float depth = blank - tip; if (depth < 0.02f) depth = 0.02f; float thr_v = tip + 0.35f * depth;
    int win = (int)(2.1 * spl); if (win < 8) win = 8; int cnt = 0; float bestf = 0.45f;
    for (int i = 0; i < ndd; i++) { if (st[i] < thr_v) cnt++; if (i >= win && st[i - win] < thr_v) cnt--;
      if (i >= win) { float f = (float)cnt / win; int c = i - win / 2; if (f > bestf) { bestf = f; fstart = c; } } } }

  // colour killer reference
  float syncdepth; { std::vector<float> st(ndd); for (int i = 0; i < ndd; i++) st[i] = sg * sync[i];
    syncdepth = percentile(st.data(), ndd, 55.0) - percentile(st.data(), ndd, 1.0); if (syncdepth < 0.02f) syncdepth = 0.02f; }

  // Build the field's active lines (vsync-aligned when found); decode PAL/NTSC colour per line (delay-line).
  const int box = std::max(4, (int)std::lround(1.0e-6 * fsd));
  const int vbi = pal ? 18 : 15, active_n = pal ? 288 : 240;
  std::vector<std::vector<float>> Yr, Ur, Vr;
  std::vector<Cf> prevc(W, Cf(0, 0)); bool prevok = false;
  std::vector<Cf> cb(W), cbf(W);
  // Use the continuous whole-buffer PLL starts (best_starts) directly, from the field's first active line
  // (vsync-aligned when found) -- exactly as the proven offline decoder (pal.cpp) walks its st[]. A separate
  // re-locked PLL drifts from these and gave colour bands; the continuous lock stays phase-true across the field.
  double as = (fstart >= 0) ? fstart + vbi * spl : (double)best_starts[0];
  size_t startIdx = 0; while (startIdx < best_starts.size() && best_starts[startIdx] < as) startIdx++;
  for (size_t li = startIdx; li < best_starts.size() && (int)Yr.size() < active_n; li++) {
    int s0 = best_starts[li];
    if (s0 < 0 || s0 + a1 > ndd) break;
    float black = sg * meanwin(luma, s0 + bp0, s0 + bp1);
    float br = 0, bi = 0; for (int i = s0 + bq0; i < s0 + bq1; i++) { float c = sg * chroma[i]; br += c * cosT[i]; bi += -c * sinT[i]; }
    int bn = bq1 - bq0; if (bn > 0) { br /= bn; bi /= bn; }
    float bamp = std::sqrt(br * br + bi * bi), bph = std::atan2(bi, br);
    bool colour = bamp > 0.01f * syncdepth;
    Cf rot = std::polar(1.0f, -bph);
    for (int x = 0; x < W; x++) { int i = s0 + a0 + x; float c = sg * chroma[i]; cb[x] = Cf(c * cosT[i], -c * sinT[i]); }
    // Box low-pass of the complex chroma via a running sum: O(W) instead of O(W*box).
    { int h2 = box / 2; Cf run(0, 0); int cnt0 = std::min(h2, W - 1) + 1; for (int j = 0; j < cnt0; j++) run += cb[j];
      int lo = 0, hi = cnt0 - 1;
      for (int x = 0; x < W; x++) { int nlo = x - h2, nhi = x + h2;
        while (hi < nhi && hi + 1 < W) { run += cb[++hi]; }
        while (lo < nlo) { run -= cb[lo++]; }
        cbf[x] = run / (float)(hi - lo + 1); } }
    // PAL switch: the delay-line diff yields V with a sign that alternates every line (cc.imag-pc.imag = -V_n).
    // Left uncorrected it paints constant colour as red/green scanlines, so flip it back by output-row parity.
    float vpar = (Yr.size() & 1) ? -1.f : 1.f;
    std::vector<float> Y(Wout), U(Wout), V(Wout);
    for (int ox = 0; ox < Wout; ox++) {
      double fx = (double)ox * (W - 1) / (Wout - 1); int xi = (int)fx;
      Cf cc = cbf[xi] * rot;
      Cf pc = (prevok ? prevc[xi] : cc);
      Y[ox] = sg * luma[s0 + a0 + xi] - black;
      U[ox] = colour ? (cc.real() + pc.real()) * 0.6f : 0.f;          // PAL delay line: sum -> U
      V[ox] = colour ? (cc.imag() - pc.imag()) * 0.6f * vpar : 0.f;   //                 diff -> V (switch corrected)
    }
    for (int x = 0; x < W; x++) prevc[x] = cbf[x] * rot;
    prevok = colour;
    Yr.push_back(std::move(Y)); Ur.push_back(std::move(U)); Vr.push_back(std::move(V));
  }
  if (Yr.empty()) { emit_blank(); return; }

  std::vector<float> flat; flat.reserve(Yr.size() * Wout);
  for (auto &r : Yr) for (float v : r) flat.push_back(v);
  float blk = percentile(flat.data(), (int)flat.size(), 4.0), wht = percentile(flat.data(), (int)flat.size(), 99.0);
  float inv = 1.f / (wht - blk + 1e-6f);
  const int R = (int)Yr.size();
  for (int y = 0; y < height; y++) {
    int r = (int)((double)y * (R - 1) / (height - 1 > 0 ? height - 1 : 1)); if (r < 0) r = 0; if (r >= R) r = R - 1;
    const auto &Y = Yr[r]; const auto &U = Ur[r]; const auto &V = Vr[r];
    uint8_t *dst = &scratch[(size_t)y * width * 4];
    for (int x = 0; x < width; x++) {
      float yn = (Y[x] - blk) * inv; if (yn < 0) yn = 0; if (yn > 1) yn = 1;
      float rf = yn + 1.140f * V[x], gf = yn - 0.395f * U[x] - 0.581f * V[x], bf = yn + 2.032f * U[x];
      int rr = rf < 0 ? 0 : rf > 1 ? 255 : (int)(rf * 255), gg = gf < 0 ? 0 : gf > 1 ? 255 : (int)(gf * 255), bb = bf < 0 ? 0 : bf > 1 ? 255 : (int)(bf * 255);
      dst[x * 4 + 0] = (uint8_t)rr; dst[x * 4 + 1] = (uint8_t)gg; dst[x * 4 + 2] = (uint8_t)bb; dst[x * 4 + 3] = 255;
    }
  }
  (void)t_end;
  if (sink) sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}});
}

}  // namespace kp
