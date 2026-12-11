// SPDX-License-Identifier: GPL-2.0-or-later
// AERORUSH decoder (clean-room), ported from aerorush-demod's native/demod.c. Mono luma: discriminator
// output -> video LPF -> 3.58 MHz notch -> sync lock -> per-line gate + flywheel coast -> 720x484 grey.
#include "aerorush_decode.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace kp {

std::atomic<bool> g_aerorush_decoder{false};

namespace {

// O(n) histogram percentile (4096 bins): matches an exact sort to within the picture's precision.
float percentile(const float *x, int n, double p) {
  if (n <= 0) return 0.f;
  float lo = x[0], hi = x[0];
  for (int i = 1; i < n; i++) { if (x[i] < lo) lo = x[i]; if (x[i] > hi) hi = x[i]; }
  if (hi <= lo) return lo;
  const int B = 4096;
  std::vector<int> h(B, 0);
  float scale = (B - 1) / (hi - lo);
  for (int i = 0; i < n; i++) { int b = (int)((x[i] - lo) * scale); if (b < 0) b = 0; if (b >= B) b = B - 1; h[b]++; }
  long target = (long)(p / 100.0 * (n - 1)), cum = 0; int bin = 0;
  for (bin = 0; bin < B; bin++) { cum += h[bin]; if (cum > target) break; }
  if (bin >= B) bin = B - 1;
  return lo + bin / scale;
}
float medianf(const float *x, int n) { return percentile(x, n, 50.0); }
float medianv(const std::vector<float> &v, int a, int b) {
  if (b <= a) return 0.f; return medianf(&v[a], b - a);
}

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
void make_notch(std::vector<float> &h, int taps, double fs, double f0, double bw) {
  h.resize(taps);
  for (int k = 0; k < taps; k++) {
    double t = k - (taps - 1) / 2.0;
    double bp = 2 * (bw / fs) * ((t == 0) ? 1.0 : std::sin(2 * M_PI * (bw / fs) * t) / (M_PI * (2 * bw / fs) * t));
    bp *= std::cos(2 * M_PI * f0 / fs * t);
    double win = 0.5 - 0.5 * std::cos(2 * M_PI * k / (taps - 1));
    h[k] = (float)((k == (taps - 1) / 2 ? 1.0 : 0.0) - bp * win);
  }
}
void fir(const float *x, int n, const float *h, int taps, std::vector<float> &out) {
  out.resize(n); int half = taps / 2, i0 = half, i1 = n - half;
  for (int i = 0; i < i0 && i < n; i++) { double a = 0; for (int k = 0; k < taps; k++) { int j = i + k - half; if (j >= 0 && j < n) a += (double)x[j] * h[k]; } out[i] = (float)a; }
  for (int i = i0; i < i1; i++) { const float *xp = x + i - half; float a = 0; for (int k = 0; k < taps; k++) a += xp[k] * h[k]; out[i] = a; }
  for (int i = (i1 > i0 ? i1 : i0); i < n; i++) { double a = 0; for (int k = 0; k < taps; k++) { int j = i + k - half; if (j >= 0 && j < n) a += (double)x[j] * h[k]; } out[i] = (float)a; }
}

}  // namespace

void aerorush_decode(const std::vector<float> &din, double fs, int width, int height,
                     const FrameSink &sink, double t_end, std::vector<uint8_t> &scratch) {
  // fpvDROID feeds the discriminator output in sub-field blocks (~tens of lines each); accumulate about
  // one field before decoding, so sync lock + field assembly have enough (our decoder is batch, not streaming).
  static thread_local std::vector<float> acc;
  if (fs <= 0) return;
  if (!din.empty()) acc.insert(acc.end(), din.begin(), din.end());
  const size_t need = (size_t)(fs * 0.021);                 // ~one PAL field (20 ms) + margin
  if (acc.size() < need || acc.size() < 4000) return;        // wait for a full field; emit nothing meanwhile
  if (acc.size() > need * 4) acc.erase(acc.begin(), acc.end() - need * 2);  // cap backlog if we fall behind

  std::vector<float> d(acc);
  const int nd = (int)d.size();
  acc.clear();
  scratch.assign((size_t)width * height * 4, 0);

  // FM-click clip only (median +/- 6 MAD): removes impulse noise without softening the picture.
  // No de-emphasis here — it low-passes ~1 MHz and smears horizontal detail; the video LPF below is enough.
  {
    float md = medianf(d.data(), nd);
    std::vector<float> ad(nd);
    for (int i = 0; i < nd; i++) ad[i] = std::fabs(d[i] - md);
    float mad = 1.4826f * medianf(ad.data(), nd) + 1e-9f;
    for (int i = 0; i < nd; i++) { if (d[i] > md + 6 * mad) d[i] = md + 6 * mad; else if (d[i] < md - 6 * mad) d[i] = md - 6 * mad; }
  }

  // --- fast mono decode at a decimated rate (so it runs real-time on the phone) ---
  // Decimate by 2 while low-passing. The luma LPF (<=3.3 MHz) also removes the PAL/NTSC colour subcarrier,
  // so no separate 63-tap notch and no colour -> mono. FIRs are evaluated only at the kept (every-2nd)
  // output samples, which is the bulk of the speed-up; polarity then only flips a sign, not the FIRs.
  // normalise the decode rate to ~10 MHz whatever the stream rate (20 MHz live -> D=2), so cost is bounded.
  int D = (int)std::lround(fs / 10.0e6); if (D < 1) D = 1;
  const double fsd = fs / D;
  const int ndd = nd / D;
  if (ndd < 2000) { if (sink) sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}}); return; }
  const double fc_l = fmin(3.3e6, 0.42 * fsd), fc_s = fmin(0.5e6, 0.20 * fsd);
  auto mklp = [&](std::vector<float> &h, int taps, double fc) {
    h.resize(taps); double su = 0;
    for (int k = 0; k < taps; k++) { double t = k - (taps - 1) / 2.0;
      double sc = (t == 0) ? 1.0 : std::sin(2 * M_PI * fc / fs * t) / (M_PI * (2 * fc / fs) * t);
      double w = 0.5 - 0.5 * std::cos(2 * M_PI * k / (taps - 1)); h[k] = (float)(2 * fc / fs * sc * w); su += h[k]; }
    for (auto &v : h) v /= (float)su;
  };
  std::vector<float> hl, hsf; mklp(hl, 31, fc_l); mklp(hsf, 41, fc_s);
  auto firdec = [&](const std::vector<float> &h, std::vector<float> &out) {
    int taps = (int)h.size(), half = taps / 2; out.resize(ndd);
    for (int o = 0; o < ndd; o++) { int c = o * D; double a = 0;
      if (c >= half && c < nd - half) { const float *xp = d.data() + c - half; for (int k = 0; k < taps; k++) a += xp[k] * h[k]; }
      else { for (int k = 0; k < taps; k++) { int j = c + k - half; if (j >= 0 && j < nd) a += (double)d[j] * h[k]; } }
      out[o] = (float)a; }
  };
  std::vector<float> luma, sync; firdec(hl, luma); firdec(hsf, sync);
  scratch.assign((size_t)width * height * 4, 0);

  // geometry at the decimated rate
  const double gmin = fsd / 17000.0, gmax = fsd / 15000.0;
  const int sw = (int)std::lround(4.7e-6 * fsd);
  const int bp0 = sw + (int)std::lround(1.5e-6 * fsd), bp1 = bp0 + (int)std::lround(2.5e-6 * fsd);
  const int a0 = (int)std::lround(9.4e-6 * fsd), a1 = a0 + (int)std::lround(52.0e-6 * fsd), W = a1 - a0;
  if (W <= 1) { if (sink) sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}}); return; }
  const int Wout = width;

  // Try both FM polarities (cheap now: FIRs are done, only a sign flips). Keep the field with higher
  // adjacent-line coherence (real video is vertically coherent; a wrong-polarity lock is not).
  // polarity is cached across frames: detect it (dual pass) on the first frame and re-check periodically,
  // otherwise decode only the cached polarity — one gate/extract pass instead of two.
  static thread_local int cpol = 0;
  static thread_local long fcount = 0; fcount++;
  const bool recheck = (cpol == 0) || (fcount % 64 == 0);
  std::vector<std::vector<float>> best_rows; float best_coh = -2.f; int best_sign = cpol ? cpol : 1;
  std::vector<int> best_starts; double best_period = 0;
  std::vector<float> ss(ndd);
  for (int p = 0; p < 2; p++) {
    float sg = p ? -1.f : 1.f;
    if (!recheck && (int)sg != cpol) continue;
    for (int i = 0; i < ndd; i++) ss[i] = sg * sync[i];
    float plo = percentile(ss.data(), ndd, 2.0), pmed = medianf(ss.data(), ndd), pthr = plo + 0.35f * (pmed - plo);
    // line period from sync-edge spacing
    std::vector<float> gaps; int prev = -1;
    for (int i = 1; i < ndd; i++) if (!(ss[i - 1] < pthr) && (ss[i] < pthr)) {
      if (prev >= 0) { int g = i - prev; if (g >= gmin && g <= gmax) gaps.push_back((float)g); }
      prev = i;
    }
    double spl = gaps.empty() ? fsd / 15625.0 : medianf(gaps.data(), (int)gaps.size());
    if (!(spl > gmin && spl < gmax)) spl = fsd / 15625.0;
    int first = -1; for (int i = 1; i < ndd; i++) if (!(ss[i - 1] < pthr) && (ss[i] < pthr)) { first = i; break; }
    if (first < 0) continue;
    // 2nd-order PLL: tracks phase + period -> no per-line jitter, no slow wave
    std::vector<int> starts; starts.push_back(first);
    double pos = first, period = spl, win = 0.12 * spl; const double alpha = 0.30, beta = 0.015;
    while (pos + period < ndd) {
      double pred = pos + period; int bi = -1; double bd = 1e18;
      for (int i = (int)(pred - win); i <= (int)(pred + win); i++)
        if (i > 0 && i < ndd && !(ss[i - 1] < pthr) && (ss[i] < pthr) && std::fabs(i - pred) < bd) { bd = std::fabs(i - pred); bi = i; }
      if (bi >= 0) { double err = bi - pred; pos = pred + alpha * err; period += beta * err;
        if (period < gmin) period = gmin; if (period > gmax) period = gmax; }
      else pos = pred;
      starts.push_back((int)std::lround(pos));
    }
    // sync-height gate (median), then extract active video, flywheel-coast missed lines
    std::vector<float> sh;
    for (size_t li = 0; li < starts.size(); li++) { int s0 = starts[li]; if (s0 + a1 > ndd) continue;
      float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) { float v = sg * sync[i]; if (v < tip) tip = v; }
      float porch = 0; { int m = bp1 - bp0; double a = 0; for (int i = s0 + bp0; i < s0 + bp1; i++) a += sg * sync[i]; porch = (float)(a / (m > 0 ? m : 1)); }
      sh.push_back(porch - tip);
    }
    float msh = sh.empty() ? 1.f : medianf(sh.data(), (int)sh.size());
    std::vector<std::vector<float>> rows; std::vector<float> lastgood;
    for (size_t li = 0; li < starts.size(); li++) { int s0 = starts[li]; if (s0 + a1 > ndd) continue;
      float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) { float v = sg * sync[i]; if (v < tip) tip = v; }
      double pa = 0; int m = bp1 - bp0; for (int i = s0 + bp0; i < s0 + bp1; i++) pa += sg * sync[i]; float hgt = (float)(pa / (m > 0 ? m : 1)) - tip;
      if (hgt >= 0.6f * msh && hgt <= 1.6f * msh) {
        double ba = 0; for (int i = s0 + bp0; i < s0 + bp1; i++) ba += sg * luma[i]; float black = (float)(ba / (m > 0 ? m : 1));
        std::vector<float> row(Wout);
        for (int x = 0; x < Wout; x++) { double fx = (double)x * (W - 1) / (Wout - 1); int xi = (int)fx; double fr = fx - xi;
          int xi2 = xi < W - 1 ? xi + 1 : xi; row[x] = sg * (luma[s0 + a0 + xi] * (1 - fr) + luma[s0 + a0 + xi2] * fr) - black; }
        lastgood = row; rows.push_back(std::move(row));
      } else if (!lastgood.empty()) rows.push_back(lastgood);
    }
    if (rows.empty()) continue;
    double coh = 0; int cnt = 0;
    for (size_t r = 1; r < rows.size(); r++) { const std::vector<float> &A = rows[r - 1], &B = rows[r];
      double ma = 0, mb = 0; for (int x = 0; x < Wout; x++) { ma += A[x]; mb += B[x]; } ma /= Wout; mb /= Wout;
      double sa = 0, sb = 0, sab = 0; for (int x = 0; x < Wout; x++) { double da = A[x] - ma, db = B[x] - mb; sa += da * da; sb += db * db; sab += da * db; }
      if (sa > 1e-9 && sb > 1e-9) { coh += sab / std::sqrt(sa * sb); cnt++; } }
    float coherence = cnt ? (float)(coh / cnt) : 0.f;
    if (coherence > best_coh) { best_coh = coherence; best_rows = std::move(rows); best_sign = (int)sg; best_starts = starts; best_period = period; }
  }
  if (best_rows.empty()) { if (sink) sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}}); return; }
  cpol = best_sign;

  // --- vertical sync detection (robust: sliding fraction of samples at sync level) ---
  // The vertical sync is ~2.5 lines of broad pulses: the signal sits at the sync tip far more than in a normal
  // line (one 4.7us hsync). A sliding ~2-line window of "below sync-ish level" fraction peaks there -> field start.
  std::vector<int> fstarts;
  {
    float sg = (float)best_sign;
    // levels from the sync signal
    std::vector<float> st(ndd); for (int i = 0; i < ndd; i++) st[i] = sg * sync[i];
    float tip = percentile(st.data(), ndd, 1.0), blank = percentile(st.data(), ndd, 55.0);
    float depth = blank - tip; if (depth < 0.02f) depth = 0.02f;
    float thr_v = tip + 0.35f * depth;
    double spl = best_period > 0 ? best_period : fsd / 15625.0;
    int win = (int)(2.1 * spl);                 // ~2 lines
    if (win < 8) win = 8;
    // sliding count of below-thr_v samples
    std::vector<float> frac(ndd, 0.f);
    int cnt = 0;
    for (int i = 0; i < ndd; i++) {
      if (st[i] < thr_v) cnt++;
      if (i >= win && st[i - win] < thr_v) cnt--;
      if (i >= win) frac[i - win / 2] = (float)cnt / win;      // centre
    }
    // peaks above 0.45 (vsync), min spaced ~0.5 field apart
    double minspace = 0.4 * spl * (/*field lines*/ 300.0);
    int last = -1 << 30;
    for (int i = 1; i < ndd - 1; i++) {
      if (frac[i] > 0.45f && frac[i] >= frac[i - 1] && frac[i] > frac[i + 1] && i - last > (int)minspace) {
        fstarts.push_back(i); last = i;
      }
    }
  }

  // Align the frame to the detected field start: skip the vertical-blanking lines after the vsync, then take the
  // field's active lines in order. This locks the picture vertically (no roll, no top VBI jitter band).
  std::vector<std::vector<float>> aligned;
  if (!fstarts.empty() && !best_starts.empty() && best_period > 0) {
    float sg = (float)best_sign; double spl = best_period;
    bool pal = (fsd / spl) < 15680.0;
    int vbi = pal ? 18 : 15;            // lines from the vsync centre to the first active line
    int active_n = pal ? 288 : 240;
    double active_sample = fstarts[0] + vbi * spl;
    size_t li0 = 0; while (li0 < best_starts.size() && best_starts[li0] < active_sample) li0++;
    std::vector<float> sh;
    for (size_t li = li0; li < best_starts.size() && (int)sh.size() < active_n; li++) { int s0 = best_starts[li]; if (s0 + a1 > ndd) break;
      float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) { float v = sg * sync[i]; if (v < tip) tip = v; }
      double a = 0; int m = bp1 - bp0; for (int i = s0 + bp0; i < s0 + bp1; i++) a += sg * sync[i]; sh.push_back((float)(a / (m > 0 ? m : 1)) - tip); }
    float msh = sh.empty() ? 1.f : medianf(sh.data(), (int)sh.size());
    std::vector<float> lastgood;
    for (size_t li = li0; li < best_starts.size() && (int)aligned.size() < active_n; li++) { int s0 = best_starts[li]; if (s0 + a1 > ndd) break;
      float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) { float v = sg * sync[i]; if (v < tip) tip = v; }
      int m = bp1 - bp0; double pa = 0; for (int i = s0 + bp0; i < s0 + bp1; i++) pa += sg * sync[i]; float hgt = (float)(pa / (m > 0 ? m : 1)) - tip;
      if (hgt >= 0.5f * msh && hgt <= 1.7f * msh) {
        double ba = 0; for (int i = s0 + bp0; i < s0 + bp1; i++) ba += sg * luma[i]; float black = (float)(ba / (m > 0 ? m : 1));
        std::vector<float> row(Wout);
        for (int x = 0; x < Wout; x++) { double fx = (double)x * (W - 1) / (Wout - 1); int xi = (int)fx; double fr = fx - xi; int xi2 = xi < W - 1 ? xi + 1 : xi;
          row[x] = sg * (luma[s0 + a0 + xi] * (1 - fr) + luma[s0 + a0 + xi2] * fr) - black; }
        lastgood = row; aligned.push_back(std::move(row));
      } else if (!lastgood.empty()) aligned.push_back(lastgood);
    }
  }

  std::vector<std::vector<float>> &rows = aligned.empty() ? best_rows : aligned;
  std::vector<float> flat; flat.reserve(rows.size() * Wout);
  for (auto &r : rows) for (float v : r) flat.push_back(v);
  float blk = percentile(flat.data(), (int)flat.size(), 4.0), wht = percentile(flat.data(), (int)flat.size(), 99.0);
  float inv = 1.f / (wht - blk + 1e-6f);
  const int R = (int)rows.size();
  for (int y = 0; y < height; y++) {
    int r = (int)((double)y * (R - 1) / (height - 1 > 0 ? height - 1 : 1)); if (r < 0) r = 0; if (r >= R) r = R - 1;
    const std::vector<float> &src = rows[r]; uint8_t *dst = &scratch[(size_t)y * width * 4];
    for (int x = 0; x < width; x++) { float v = (src[x] - blk) * inv; if (v < 0) v = 0; if (v > 1) v = 1; uint8_t g = (uint8_t)(v * 255);
      dst[x * 4 + 0] = g; dst[x * 4 + 1] = g; dst[x * 4 + 2] = g; dst[x * 4 + 3] = 255; }
  }
  (void)t_end;
  if (sink) sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}});
}

}  // namespace kp
