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

  // filter cutoffs must stay below Nyquist: at the 8812BU's low stream rates (2.5-5 MS/s) the video band
  // is only ~fs/2, so cap every cutoff and drop colour (its subcarrier is above Nyquist) -> mono picture.
  const double fc_cvbs = fmin(6.0e6, 0.45 * fs), fc_luma = fmin(5.0e6, 0.45 * fs);
  std::vector<float> hlp; make_lowpass(hlp, 31, fs, fc_cvbs);
  std::vector<float> cvbs; fir(d.data(), nd, hlp.data(), 31, cvbs);
  std::vector<float> hs; make_lowpass(hs, 31, fs, 0.3e6);
  std::vector<float> s; fir(cvbs.data(), nd, hs.data(), 31, s);

  // geometry (same for PAL/NTSC in microseconds)
  const double gmin = fs / 17000.0, gmax = fs / 15000.0;  // one full line; half-line vsync pulses fall below gmin
  const int sw = (int)std::lround(4.7e-6 * fs);
  const int bp0 = sw + (int)std::lround(1.5e-6 * fs), bp1 = bp0 + (int)std::lround(2.5e-6 * fs);
  const int a0 = (int)std::lround(9.4e-6 * fs), a1 = a0 + (int)std::lround(52.0e-6 * fs), W = a1 - a0;
  if (W <= 1) { if (sink) sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}}); return; }
  const int Wout = width;

  // Try both FM polarities; keep the field with the higher adjacent-line coherence. Real video is
  // vertically coherent; a wrong-polarity lock samples across line boundaries and is not. This also
  // settles degenerate content (e.g. colour bars) gracefully. Line period is measured per polarity
  // from sync-edge spacing (PAL 15625 / NTSC 15734).
  std::vector<std::vector<float>> best_rows; float best_coh = -2.f;
  for (int p = 0; p < 2; p++) {
    float sign = p ? -1.f : 1.f;
    std::vector<float> sp(nd); for (int i = 0; i < nd; i++) sp[i] = sign * s[i];
    float plo = percentile(sp.data(), nd, 2.0), pmed = medianf(sp.data(), nd), pthr = plo + 0.35f * (pmed - plo);
    std::vector<float> gaps; int prev = -1;
    for (int i = 1; i < nd; i++) if (!(sp[i - 1] < pthr) && (sp[i] < pthr)) {
      if (prev >= 0) { int g = i - prev; if (g >= gmin && g <= gmax) gaps.push_back((float)g); }
      prev = i;
    }
    double spl = gaps.empty() ? fs / 15625.0 : medianf(gaps.data(), (int)gaps.size());
    if (!(spl > gmin && spl < gmax)) spl = fs / 15625.0;
    double line_hz = fs / spl, chroma = (line_hz < 15680.0) ? 4433618.75 : 3579545.0;

    // luma: chroma notch only when subcarrier is below Nyquist (else mono) ; flip to this polarity
    std::vector<float> tmp;
    if (chroma < 0.45 * fs) { std::vector<float> hn; make_notch(hn, 63, fs, chroma, 1.1e6); fir(cvbs.data(), nd, hn.data(), 63, tmp); }
    else tmp = cvbs;
    std::vector<float> hl2; make_lowpass(hl2, 31, fs, fc_luma);
    std::vector<float> lum; fir(tmp.data(), nd, hl2.data(), 31, lum);
    std::vector<float> hsm; make_lowpass(hsm, 31, fs, 0.5e6);
    std::vector<float> smv; fir(cvbs.data(), nd, hsm.data(), 31, smv);
    for (int i = 0; i < nd; i++) { lum[i] *= sign; smv[i] *= sign; }

    // period lock
    std::vector<int> starts; int first = -1;
    for (int i = 1; i < nd; i++) if (!(sp[i - 1] < pthr) && (sp[i] < pthr)) { first = i; break; }
    if (first < 0) continue;
    // 2nd-order sync PLL: tracks both phase (line start) and period (spl). Phase smoothing kills the
    // per-line jitter that makes edges ragged; period tracking kills the slow horizontal wave that a
    // fixed-period loop leaves when the true line rate differs slightly from the measured one.
    starts.push_back(first); double pos = first, period = spl, win = 0.12 * spl;
    const double alpha = 0.30, beta = 0.015;
    while (pos + period < nd) {
      double pred = pos + period; int bi = -1; double bd = 1e18;
      for (int i = (int)(pred - win); i <= (int)(pred + win); i++)
        if (i > 0 && i < nd && !(sp[i - 1] < pthr) && (sp[i] < pthr) && std::fabs(i - pred) < bd) { bd = std::fabs(i - pred); bi = i; }
      if (bi >= 0) { double err = bi - pred; pos = pred + alpha * err; period += beta * err;
        if (period < gmin) period = gmin; if (period > gmax) period = gmax; }
      else pos = pred;
      starts.push_back((int)std::lround(pos));
    }

    // per-line sync height -> median gate
    std::vector<float> sh;
    for (size_t li = 0; li < starts.size(); li++) { int s0 = starts[li]; if (s0 + a1 > nd) continue;
      float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) if (smv[i] < tip) tip = smv[i];
      sh.push_back(medianv(smv, s0 + bp0, s0 + bp1) - tip);
    }
    float msh = sh.empty() ? 1.f : medianf(sh.data(), (int)sh.size());

    std::vector<std::vector<float>> rows; std::vector<float> lastgood;
    for (size_t li = 0; li < starts.size(); li++) { int s0 = starts[li]; if (s0 + a1 > nd) continue;
      float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) if (smv[i] < tip) tip = smv[i];
      float hgt = medianv(smv, s0 + bp0, s0 + bp1) - tip;
      if (hgt >= 0.6f * msh && hgt <= 1.6f * msh) {
        float black = medianv(lum, s0 + bp0, s0 + bp1);
        std::vector<float> row(Wout);
        for (int x = 0; x < Wout; x++) { double fx = (double)x * (W - 1) / (Wout - 1); int xi = (int)fx; double fr = fx - xi;
          int xi2 = xi < W - 1 ? xi + 1 : xi; row[x] = (lum[s0 + a0 + xi] * (1 - fr) + lum[s0 + a0 + xi2] * fr) - black; }
        lastgood = row; rows.push_back(std::move(row));
      } else if (!lastgood.empty()) rows.push_back(lastgood);
    }
    if (rows.empty()) continue;

    // adjacent-line coherence
    double coh = 0; int cnt = 0;
    for (size_t r = 1; r < rows.size(); r++) {
      const std::vector<float> &A = rows[r - 1], &B = rows[r];
      double ma = 0, mb = 0; for (int x = 0; x < Wout; x++) { ma += A[x]; mb += B[x]; } ma /= Wout; mb /= Wout;
      double sa = 0, sb = 0, sab = 0;
      for (int x = 0; x < Wout; x++) { double da = A[x] - ma, db = B[x] - mb; sa += da * da; sb += db * db; sab += da * db; }
      if (sa > 1e-9 && sb > 1e-9) { coh += sab / std::sqrt(sa * sb); cnt++; }
    }
    float coherence = cnt ? (float)(coh / cnt) : 0.f;
    if (coherence > best_coh) { best_coh = coherence; best_rows = std::move(rows); }
  }
  if (best_rows.empty()) { if (sink) sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}}); return; }

  std::vector<std::vector<float>> &rows = best_rows;
  std::vector<float> flat; flat.reserve(rows.size() * Wout);
  for (auto &r : rows) for (float v : r) flat.push_back(v);
  float blk = percentile(flat.data(), (int)flat.size(), 4.0), wht = percentile(flat.data(), (int)flat.size(), 99.0);
  float inv = 1.f / (wht - blk + 1e-6f);
  const int R = (int)rows.size();
  for (int y = 0; y < height; y++) {
    int r = (int)((double)y * (R - 1) / (height - 1 > 0 ? height - 1 : 1)); if (r < 0) r = 0; if (r >= R) r = R - 1;
    const std::vector<float> &src = rows[r];
    uint8_t *dst = &scratch[(size_t)y * width * 4];
    for (int x = 0; x < width; x++) {
      float v = (src[x] - blk) * inv; if (v < 0) v = 0; if (v > 1) v = 1; uint8_t g = (uint8_t)(v * 255);
      dst[x * 4 + 0] = g; dst[x * 4 + 1] = g; dst[x * 4 + 2] = g; dst[x * 4 + 3] = 255;
    }
  }
  (void)t_end;
  if (sink) sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}});
}

}  // namespace kp
