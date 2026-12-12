// SPDX-License-Identifier: GPL-2.0-or-later
#include <cstdlib>
#include <cstdio>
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
  // Sliding buffer for low latency: keep ~1.3 fields, decode the LATEST complete field, then consume only up to the
  // end of that field (not the whole buffer) so the leftover carries into the next call. This runs at the full field
  // rate and shows the freshest field, instead of waiting two fields and throwing one away (which doubled latency).
  static thread_local std::vector<float> acc;
  if (fs <= 0) return;
  if (!din.empty()) acc.insert(acc.end(), din.begin(), din.end());
  const size_t need = (size_t)(fs * 0.027);          // ~1.3 fields: vsync search + one full field
  if (acc.size() < need || acc.size() < 4000) return;
  if (acc.size() > need * 3) acc.erase(acc.begin(), acc.end() - need * 2);   // cap backlog if decode falls behind
  const size_t defConsume = (size_t)(fs * 0.019);     // advance ~one field even when a frame can't be decoded
  size_t consume = defConsume;                        // success path overwrites this with the exact field length
  std::vector<float> d(acc);
  const int nd = (int)d.size();
  scratch.assign((size_t)width * height * 4, 0);
  // Hold the last good frame when a frame can't be decoded (weak signal, lost lock), instead of flashing a blank/
  // grey frame -- that flashing is the flicker and the mono pop-outs seen on the live signal.
  static thread_local std::vector<uint8_t> g_last; static thread_local int g_lw = 0, g_lh = 0;
  auto emit_blank = [&] {
    acc.erase(acc.begin(), acc.begin() + std::min(acc.size(), consume));   // still advance the sliding buffer
    if (!sink) return;
    if (!g_last.empty()) sink(Frame{g_last.data(), g_lw, g_lh, 0, g_lh, LineTimes{}});
    else sink(Frame{scratch.data(), width, height, 0, height, LineTimes{}});
  };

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

  // Polarity + line lock. Sync is the extreme, flat-tipped excursion, so the correct polarity is the sign whose
  // falling-edge PLL locks almost every line (regular line-rate pulses); the wrong sign thresholds picture content
  // and coasts often. Pick the sign with the higher lock rate, then keep its continuous PLL starts (pal.cpp style).
  // Sticky polarity: once a sign is locked, keep using it; only re-probe the other sign when THIS sign's lock rate
  // drops (lost lock). Re-probing and flipping every frame was making the picture flicker and pop to mono.
  static thread_local int cached_sign = 0;
  int best_sign = 0; float best_rate = -1.f; std::vector<int> best_starts; double best_period = 0;
  std::vector<float> ss(ndd);
  int p_lo = 0, p_hi = 2;
  if (cached_sign != 0) { p_lo = (cached_sign > 0) ? 0 : 1; p_hi = p_lo + 1; }   // try the locked sign alone first
  for (int pass = 0; pass < 2; pass++) {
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
    double pos = first, period = spl, win = 0.10 * spl; const double alpha = 0.3, beta = 0.01;
    int locks = 0, total = 0;
    while (pos + period < ndd) {
      double pred = pos + period; int bi = -1; double bd = 1e18;
      for (int i = (int)(pred - win); i <= (int)(pred + win); i++)
        if (i > 0 && i < ndd && !(ss[i - 1] < pthr) && (ss[i] < pthr) && std::fabs(i - pred) < bd) { bd = std::fabs(i - pred); bi = i; }
      total++;
      if (bi >= 0) { locks++; double err = bi - pred; pos = pred + alpha * err; period += beta * err; if (period < gmin) period = gmin; if (period > gmax) period = gmax; }
      else pos = pred;
      starts.push_back((int)std::lround(pos));
    }
    float rate = total ? (float)locks / total : 0.f;
    if (rate > best_rate) { best_rate = rate; best_sign = (int)sgn; best_starts = starts; best_period = period; }
  }
    // If the locked sign held (good lock rate), keep it. Otherwise widen to both signs and probe again.
    if (best_rate >= 0.5f || (p_lo == 0 && p_hi == 2)) break;
    p_lo = 0; p_hi = 2; best_rate = -1.f; best_sign = 0; best_starts.clear(); best_period = 0;
  }
  if (best_sign == 0 || best_starts.empty() || best_period <= 0) { emit_blank(); return; }
  cached_sign = best_sign;
  const float sg = (float)best_sign;
  const double spl = best_period;
  const bool pal = (fsd / spl) < 15680.0;
  // Output at the standard frame height for the detected system (the caller passes a default; the display adapts to
  // Frame::height): PAL 576, NTSC 484. Keeps PAL from being squashed into an NTSC-tall buffer.
  const int oh = pal ? 576 : 484;
  if (oh != height) scratch.assign((size_t)width * oh * 4, 0);

  // subcarrier phase table, for the colour demod
  const double fsc = pal ? 4433618.75 : 3579545.0;
  std::vector<float> cosT(ndd), sinT(ndd);
  for (int i = 0; i < ndd; i++) { double a = 2 * M_PI * fsc / fsd * i; cosT[i] = (float)std::cos(a); sinT[i] = (float)std::sin(a); }

  // Vertical sync: the field's broad pulses make a stretch where the signal sits at sync level for ~2 lines. For low
  // latency pick the LATEST such pulse that still has a full active field after it, so we draw the freshest field;
  // every pick is a true field start, so the vertical position stays put frame to frame.
  const int vbi0 = pal ? 18 : 15, active0 = pal ? 288 : 240;
  int fstart = -1;
  { std::vector<float> st(ndd); for (int i = 0; i < ndd; i++) st[i] = sg * sync[i];
    float tip = percentile(st.data(), ndd, 1.0), blank = percentile(st.data(), ndd, 55.0);
    float depth = blank - tip; if (depth < 0.02f) depth = 0.02f; float thr_v = tip + 0.35f * depth;
    int win = (int)(2.1 * spl); if (win < 8) win = 8; int cnt = 0; bool above = false;
    const float trig = 0.55f;   // a real vertical-sync stretch sits below sync level this fraction of ~2 lines
    const int limit = ndd - (int)((vbi0 + active0 + 2) * spl);   // a full field must still fit after the pulse
    for (int i = 0; i < ndd; i++) { if (st[i] < thr_v) cnt++; if (i >= win && st[i - win] < thr_v) cnt--;
      if (i >= win) { float f = (float)cnt / win; int c = i - win / 2;
        if (f > trig) { if (!above && c <= limit) fstart = c; above = true; } else above = false; } } }

  // colour killer reference
  float syncdepth; { std::vector<float> st(ndd); for (int i = 0; i < ndd; i++) st[i] = sg * sync[i];
    syncdepth = percentile(st.data(), ndd, 55.0) - percentile(st.data(), ndd, 1.0); if (syncdepth < 0.02f) syncdepth = 0.02f; }

  // Build the field's active lines (vsync-aligned when found). Colour by a 3-line comb (technique borrowed from
  // fpvDROID's line_separator.h, GPL-2.0, attributed) with a per-line PAL burst reference (burst_lock.cpp): the comb
  // separates luma and chroma across brightness-matched neighbour lines (PAL: two away), which removes the cross
  // colour the simple delay line leaves and yields rich, correct colour. Verified offline against fpvDROID's own
  // decoder output on the recorded signal.
  const int box = std::max(3, (int)std::lround(0.7e-6 * fsd));   // U/V bandwidth ~1.3 MHz
  const int vbi = pal ? 18 : 15, active_n = pal ? 288 : 240;
  const double wsc = 2.0 * M_PI * fsc / fsd;
  double as = (fstart >= 0) ? fstart + vbi * spl : (double)best_starts[0];
  size_t startIdx = 0; while (startIdx < best_starts.size() && best_starts[startIdx] < as) startIdx++;

  // Per-line arrays on the native grid [W]: brightness below band (yl), colour on the burst reference (qr/qi).
  std::vector<std::vector<float>> Yl, Qr, Qi;
  Yl.reserve(active_n); Qr.reserve(active_n); Qi.reserve(active_n);
  // PAL burst-reference tracker (fpvDROID burst_lock.cpp): follow the subcarrier phase; the burst's +-45 deg swing
  // gives each line's V switch; a V-switched line's colour band is mirrored so every line's colour agrees.
  double ref_phase = 0, ref_dphi = 0; long ref_last = -1; long lineno = 0;
  double burst_sum = 0;   // mean burst magnitude over the field -> colour-present check below
  std::vector<Cf> cb(W), cbf(W);
  for (size_t li = startIdx; li < best_starts.size() && (int)Yl.size() < active_n; li++, lineno++) {
    int s0 = best_starts[li];
    if (s0 < 0 || s0 + a1 > ndd) break;
    float black = sg * meanwin(luma, s0 + bp0, s0 + bp1);
    // burst phasor against the free-running oscillator
    float br = 0, bi = 0; for (int i = s0 + bq0; i < s0 + bq1; i++) { float c = sg * comp[i]; br += c * cosT[i]; bi += -c * sinT[i]; }
    int bn = bq1 - bq0; if (bn > 0) { br /= bn; bi /= bn; }
    burst_sum += std::sqrt((double)br * br + (double)bi * bi);
    double bph = std::atan2((double)bi, (double)br);
    double pred = (ref_last < 0) ? bph : ref_phase + ref_dphi * (lineno - ref_last);
    double e = std::remainder(bph - pred, 2.0 * M_PI);
    bool pal_v = false;
    if (pal) { pal_v = e > 0; e += pal_v ? -M_PI / 4 : M_PI / 4; ref_phase = pred + e; }
    else ref_phase = pred + 0.2 * e;
    ref_dphi += 0.01 * e / std::max(1L, lineno - ref_last);
    ref_phase = std::remainder(ref_phase, 2.0 * M_PI); ref_last = lineno;
    Cf rot = std::polar(1.0f, (float)-ref_phase);
    // demod colour along the line onto the reference; mirror a V-switched line so colours agree
    for (int x = 0; x < W; x++) { int i = s0 + a0 + x; float c = sg * comp[i]; Cf q(c * cosT[i], -c * sinT[i]); Cf cc = q * rot; if (pal_v) cc = std::conj(cc); cb[x] = cc; }
    // box low-pass the colour band (running sum, O(W))
    { int h2 = box / 2; Cf run(0, 0); int cnt0 = std::min(h2, W - 1) + 1; for (int j = 0; j < cnt0; j++) run += cb[j];
      int lo = 0, hi = cnt0 - 1;
      for (int x = 0; x < W; x++) { int nlo = x - h2, nhi = x + h2;
        while (hi < nhi && hi + 1 < W) { run += cb[++hi]; }
        while (lo < nlo) { run -= cb[lo++]; }
        cbf[x] = run / (float)(hi - lo + 1); } }
    std::vector<float> yy(W), qr(W), qi(W);
    for (int x = 0; x < W; x++) { yy[x] = sg * luma[s0 + a0 + x] - black; qr[x] = cbf[x].real(); qi[x] = cbf[x].imag(); }
    Yl.push_back(std::move(yy)); Qr.push_back(std::move(qr)); Qi.push_back(std::move(qi));
  }
  const int R = (int)Yl.size();
  if (R == 0) { emit_blank(); return; }
  // Colour-present check: if the field's mean burst magnitude collapses versus recent good frames, the colour lock
  // was momentarily lost -- hold the last good frame rather than flash a grey/garbled one (relative, so it adapts).
  { float meanBurst = (float)(burst_sum / R);
    static thread_local float burstAvg = 0; static thread_local bool burstHave = false;
    if (burstHave && meanBurst < 0.35f * burstAvg) { emit_blank(); return; }
    burstAvg = burstHave ? (0.9f * burstAvg + 0.1f * meanBurst) : meanBurst; burstHave = true; }
  // Consume up to the end of the field we just decoded (sliding buffer), so the leftover carries into the next call.
  { double fieldLen = (pal ? 312.5 : 262.5) * spl;                         // one field in demod samples
    double endNdd = (double)(fstart >= 0 ? fstart : best_starts[startIdx]) + fieldLen;
    size_t c = (size_t)(endNdd * D); if (c > (size_t)nd) c = (size_t)nd; if (c > defConsume / 2) consume = c; }

  // 3-line comb (fpvDROID separate()): combine colour with the lines +/-lag where brightness matches; keep the
  // neighbour whose colour band is nearer; luma stays yl (brightness below the band).
  const int lag = pal ? 2 : 1; const float kFull = 0.10f, kNone = 0.30f, kNear2 = 0.03f * 0.03f;
  std::vector<std::vector<float>> U(R), V(R);
  for (int r = 0; r < R; r++) {
    U[r].assign(W, 0.f); V[r].assign(W, 0.f);
    const bool hU = (r - lag >= 0), hD = (r + lag < R);
    const auto &qr = Qr[r], &qi = Qi[r], &yl = Yl[r];
    const auto &uyl = hU ? Yl[r - lag] : yl, &uqr = hU ? Qr[r - lag] : qr, &uqi = hU ? Qi[r - lag] : qi;
    const auto &dyl = hD ? Yl[r + lag] : yl, &dqr = hD ? Qr[r + lag] : qr, &dqi = hD ? Qi[r + lag] : qi;
    for (int x = 0; x < W; x++) {
      float l = yl[x], cr = qr[x], ci = qi[x];
      float wu = hU ? std::min(std::max((kNone - std::fabs(l - uyl[x])) / (kNone - kFull), 0.f), 1.f) : 0.f;
      float wd = hD ? std::min(std::max((kNone - std::fabs(l - dyl[x])) / (kNone - kFull), 0.f), 1.f) : 0.f;
      float m = std::max(wu, wd);
      float ur = uqr[x], ui = uqi[x], dr = dqr[x], di = dqi[x];
      float eu = std::min((cr - ur) * (cr - ur) + (ci - ui) * (ci - ui), (cr + ur) * (cr + ur) + (ci + ui) * (ci + ui));
      float ed = std::min((cr - dr) * (cr - dr) + (ci - di) * (ci - di), (cr + dr) * (cr + dr) + (ci + di) * (ci + di));
      float pu = wu * (ed + kNear2), pd = wd * (eu + kNear2), ws = 1.f / std::max(pu + pd, 1e-12f);
      float nr = (pu * ur + pd * dr) * ws, ni = (pu * ui + pd * di) * ws;
      float hr = cr - 0.5f * m * (cr - nr), hi = ci - 0.5f * m * (ci - ni);
      U[r][x] = hr * m; V[r][x] = hi * m;
    }
  }

  // Calm (fpvDROID "Smooth lines", line_separator calm_colour): the picture's colours change slowly, its snow does
  // not, so smooth U/V along the line (box) and down the field (IIR with the row above). Reduces colour speckle.
  {
    const int hw = std::max(2, (int)std::lround(2.0e-6 * fsd));  // ~cells of a few pixels
    std::vector<float> tu(W), tv(W);
    std::vector<float> pu(W, 0.f), pv(W, 0.f); bool havePrev = false;
    for (int r = 0; r < R; r++) {
      auto &u = U[r]; auto &v = V[r];
      // horizontal box (running sum)
      float au = 0, av = 0; int lo = 0, hi = -1;
      for (int x = 0; x < W; x++) { int nlo = std::max(0, x - hw), nhi = std::min(W - 1, x + hw);
        while (hi < nhi) { hi++; au += u[hi]; av += v[hi]; }
        while (lo < nlo) { au -= u[lo]; av -= v[lo]; lo++; }
        float k = 1.f / (hi - lo + 1); tu[x] = au * k; tv[x] = av * k; }
      // vertical IIR with the row above (half share)
      for (int x = 0; x < W; x++) {
        float nu = tu[x], nv = tv[x];
        if (havePrev) { nu = 0.5f * (nu + pu[x]); nv = 0.5f * (nv + pv[x]); }
        u[x] = nu; v[x] = nv; pu[x] = nu; pv[x] = nv;
      }
      havePrev = true;
    }
  }

  // normalise luma, render (resample W -> width). U/V signs and gain from the offline match to fpvDROID.
  std::vector<float> flat; flat.reserve((size_t)R * W);
  for (auto &row : Yl) for (float v : row) flat.push_back(v);
  float blk = percentile(flat.data(), (int)flat.size(), 4.0), wht = percentile(flat.data(), (int)flat.size(), 99.0);
  // Smooth the black/white levels across frames so the brightness doesn't flicker as the per-frame percentiles jitter.
  static thread_local float s_blk = 0, s_wht = 0; static thread_local bool s_have = false;
  if (s_have && wht > blk) { blk = 0.8f * s_blk + 0.2f * blk; wht = 0.8f * s_wht + 0.2f * wht; }
  s_blk = blk; s_wht = wht; s_have = true;
  float inv = 1.f / (wht - blk + 1e-6f);
  const float UVG = 2.5f;   // colour-to-U/V gain (US=VS=-1 folded in below)
  for (int y = 0; y < oh; y++) {
    int r = (int)((double)y * (R - 1) / (oh - 1 > 0 ? oh - 1 : 1)); if (r < 0) r = 0; if (r >= R) r = R - 1;
    const auto &yl = Yl[r]; const auto &u = U[r]; const auto &v = V[r];
    uint8_t *dst = &scratch[(size_t)y * width * 4];
    for (int x = 0; x < width; x++) {
      double fx = (double)x * (W - 1) / (width - 1 > 0 ? width - 1 : 1); int xi = (int)fx;
      float yn = (yl[xi] - blk) * inv; if (yn < 0) yn = 0; if (yn > 1) yn = 1;
      float uu = -u[xi] * UVG, vv = -v[xi] * UVG;
      float rf = yn + 1.140f * vv, gf = yn - 0.395f * uu - 0.581f * vv, bf = yn + 2.032f * uu;
      int rr = rf < 0 ? 0 : rf > 1 ? 255 : (int)(rf * 255), gg = gf < 0 ? 0 : gf > 1 ? 255 : (int)(gf * 255), bb = bf < 0 ? 0 : bf > 1 ? 255 : (int)(bf * 255);
      dst[x * 4 + 0] = (uint8_t)rr; dst[x * 4 + 1] = (uint8_t)gg; dst[x * 4 + 2] = (uint8_t)bb; dst[x * 4 + 3] = 255;
    }
  }
  (void)t_end;
  acc.erase(acc.begin(), acc.begin() + std::min(acc.size(), consume));   // consume up to the end of the decoded field
  g_last.assign(scratch.begin(), scratch.begin() + (size_t)width * oh * 4); g_lw = width; g_lh = oh;  // remember good frame
  if (sink) sink(Frame{scratch.data(), width, oh, 0, oh, LineTimes{}});
}

}  // namespace kp
