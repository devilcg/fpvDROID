// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (c) 2026 AERORUSH FPV. Clean-room AERORUSH video decoder — the project's own analog-FPV picture
// decoder (mirrors aerorush_demod.py / native/demod.c / the app's aerorush_lib.c), adapted to run on
// fpvDROID's discriminator output (DemodBlock.d, "MHz at fs_demod") instead of raw IQ: the only step dropped
// is the IQ->discriminator atan2, which fpvDROID's FrontEnd already did. Everything from here — DC restore,
// CVBS/sync filtering, polarity + line-period lock, chroma demod, per-line sync gating, YUV->RGB — is ours.
// The decoder is scale-invariant (adaptive thresholds, burst-normalised chroma, percentile luma), so it does
// not matter that fpvDROID's discriminator is scaled in MHz while our reference used radians/sample.
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace kp {

#define AERO_INT_W 640  // internal active-video width the decoder resamples each line to

static float aero_percentile(const float *x, int n, double p) {
  float lo = x[0], hi = x[0];
  for (int i = 1; i < n; i++) { if (x[i] < lo) lo = x[i]; if (x[i] > hi) hi = x[i]; }
  if (hi <= lo) return lo;
  enum { B = 4096 }; int h[B]; memset(h, 0, sizeof(h));
  float scale = (B - 1) / (hi - lo);
  for (int i = 0; i < n; i++) { int b = (int)((x[i] - lo) * scale); if (b < 0) b = 0; if (b >= B) b = B - 1; h[b]++; }
  long target = (long)(p / 100.0 * (n - 1)), cum = 0; int bin = 0;
  for (; bin < B; bin++) { cum += h[bin]; if (cum > target) break; }
  return lo + bin / scale;
}
static float aero_medianf(const float *x, int n) { return aero_percentile(x, n, 50.0); }
static void aero_fir(const float *x, int n, const float *hh, int taps, float *out) {
  int half = taps / 2, i0 = half, i1 = n - half;
  for (int i = 0; i < i0 && i < n; i++) { double acc = 0; for (int k = 0; k < taps; k++) { int j = i + k - half; if (j >= 0 && j < n) acc += (double)x[j] * hh[k]; } out[i] = (float)acc; }
  for (int i = i0; i < i1; i++) { const float *xp = x + i - half; float acc = 0; for (int k = 0; k < taps; k++) acc += xp[k] * hh[k]; out[i] = acc; }
  for (int i = (i1 > i0 ? i1 : i0); i < n; i++) { double acc = 0; for (int k = 0; k < taps; k++) { int j = i + k - half; if (j >= 0 && j < n) acc += (double)x[j] * hh[k]; } out[i] = (float)acc; }
}
static void aero_make_lowpass(float *hh, int taps, double fs, double fc) {
  int half = taps / 2; double sum = 0;
  for (int k = 0; k < taps; k++) { double t = k - half; double s = (t == 0) ? 1.0 : sin(2 * M_PI * fc / fs * t) / (M_PI * (2 * fc / fs) * t); double win = 0.5 - 0.5 * cos(2 * M_PI * k / (taps - 1)); hh[k] = (float)(s * win); sum += hh[k]; }
  for (int k = 0; k < taps; k++) hh[k] /= (float)sum;
}
static void aero_make_notch(float *hh, int taps, double fs, double f0, double bw) {
  int half = taps / 2; double sum = 0; float *bp = (float *)alloca((size_t)taps * sizeof(float));
  for (int k = 0; k < taps; k++) { double t = k - half; double s = (t == 0) ? 1.0 : sin(2 * M_PI * bw / fs * t) / (M_PI * (2 * bw / fs) * t); double win = 0.5 - 0.5 * cos(2 * M_PI * k / (taps - 1)); bp[k] = (float)(s * win); sum += bp[k]; }
  for (int k = 0; k < taps; k++) bp[k] /= (float)sum;
  for (int k = 0; k < taps; k++) { double t = k - half; bp[k] *= 2 * (float)cos(2 * M_PI * f0 / fs * t); hh[k] = (k == half ? 1.f : 0.f) - bp[k]; }
}
static float aero_median_win(const float *x, int a, int b) { if (b <= a) return 0.f; return aero_medianf(&x[a], b - a); }

// Decode one buffer of discriminator output (d_in, nd samples at fs) into argb (w x h, 0xFFRRGGBB).
// Returns the number of good (sync-locked) lines found (0 = no lock).
int aerorush_decode_disc(const float *d_in, int nd, double fs, int color, int *argb, int w, int h, int *vsync_samp_out) {
  for (int i = 0; i < w * h; i++) argb[i] = 0xFF000000;
  if (vsync_samp_out) *vsync_samp_out = -1;     // sample offset of the vertical sync (for the hook's continuous relock)
  if (nd < 2000 || fs <= 0) return 0;

  float *d = (float *)malloc((size_t)nd * sizeof(float));
  memcpy(d, d_in, (size_t)nd * sizeof(float));                 // <- the only change from the IQ path: d is given
  float md = aero_medianf(d, nd);
  float *absdev = (float *)malloc((size_t)nd * sizeof(float));
  for (int i = 0; i < nd; i++) absdev[i] = fabsf(d[i] - md);
  float mad = 1.4826f * aero_medianf(absdev, nd) + 1e-9f;
  for (int i = 0; i < nd; i++) { if (d[i] > md + 6 * mad) d[i] = md + 6 * mad; else if (d[i] < md - 6 * mad) d[i] = md - 6 * mad; }
  free(absdev);
  double a = exp(-1.0 / (fs * 0.15e-6)), acc = 0;
  for (int i = 0; i < nd; i++) { acc = (1 - a) * d[i] + a * acc; d[i] = (float)acc; }

  float hlp[31]; aero_make_lowpass(hlp, 31, fs, 4.2e6);
  float *cvbs = (float *)malloc((size_t)nd * sizeof(float)); aero_fir(d, nd, hlp, 31, cvbs);
  int sw = (int)lround(4.7e-6 * fs);
  int bp0 = sw + (int)lround(1.5e-6 * fs), bp1 = bp0 + (int)lround(2.5e-6 * fs);
  int a0 = (int)lround(9.4e-6 * fs), a1 = a0 + (int)lround(52.0e-6 * fs), W = a1 - a0;
  if (W <= 1) { free(d); free(cvbs); return 0; }

  float hs[31]; aero_make_lowpass(hs, 31, fs, 0.3e6);
  float *s = (float *)malloc((size_t)nd * sizeof(float)); aero_fir(cvbs, nd, hs, 31, s);

  double gmin = fs / 17000.0, gmax = fs / 15000.0;
  float *ss = (float *)malloc((size_t)nd * sizeof(float));
  int pol = 1, best_score = -1; double spl = fs / 15625.0;
  for (int p = 0; p < 2; p++) {
    float sign = p ? -1.f : 1.f;
    for (int i = 0; i < nd; i++) ss[i] = sign * s[i];
    float plo = aero_percentile(ss, nd, 2.0), pmed = aero_medianf(ss, nd), pthr = plo + 0.35f * (pmed - plo);
    int gcap = (int)(nd / gmin) + 8; float *gaps = (float *)malloc((size_t)gcap * sizeof(float));
    int prev = -1, ng = 0;
    for (int i = 1; i < nd; i++) if (!(ss[i - 1] < pthr) && (ss[i] < pthr)) { if (prev >= 0) { int g = i - prev; if (g >= gmin && g <= gmax && ng < gcap) gaps[ng++] = (float)g; } prev = i; }
    if (ng > best_score) { best_score = ng; pol = p ? -1 : 1; spl = ng ? aero_medianf(gaps, ng) : fs / 15625.0; }
    free(gaps);
  }
  free(ss);
  if (pol == -1) for (int i = 0; i < nd; i++) { cvbs[i] = -cvbs[i]; s[i] = -s[i]; }
  if (!(spl > gmin && spl < gmax)) spl = fs / 15625.0;
  double line_hz = fs / spl;
  double chroma = (line_hz < 15680.0) ? 4433618.75 : 3579545.0;

  float lo = aero_percentile(s, nd, 2.0), med = aero_medianf(s, nd), thr = lo + 0.35f * (med - lo);
  int cap = (int)(nd / spl) + 8, *starts = (int *)malloc((size_t)cap * sizeof(int)), nstart = 0;
  int first = -1;
  for (int i = 1; i < nd; i++) if (!(s[i - 1] < thr) && (s[i] < thr)) { first = i; break; }
  if (first < 0) { free(d); free(cvbs); free(s); free(starts); return 0; }
  starts[nstart++] = first; double pos = first, win = 0.12 * spl;
  while (pos + spl < nd && nstart < cap) {
    double pred = pos + spl; int best = (int)lround(pred); double bd = 1e18;
    for (int i = (int)(pred - win); i <= (int)(pred + win); i++) if (i > 0 && i < nd && !(s[i - 1] < thr) && (s[i] < thr) && fabs(i - pred) < bd) { bd = fabs(i - pred); best = i; }
    starts[nstart++] = best; pos = best;
  }

  // --- Vertical-sync framing, ported from fpvDROID vert_sync.cpp (noise-robust). Run-length of the
  // below-threshold tip is useless in noise (noise makes long low runs too). Instead each line's two
  // half-lines are measured by the MEAN level over their middle (5.5..26us): at the sync tip => a broad
  // (vertical-sync) pulse; at blanking => an equalising pulse or picture. q is that mean normalised
  // tip(0)..blank(1), so q<0.5 is "nearer the tip" = broad. A vertical sync is nb broad half-lines in a
  // row (NTSC 6, PAL 5) bounded by a non-broad half-line on each side, and it began 3 lines before the
  // line that completes it. Pin the frame top to the first picture line after it so the image locks
  // instead of rolling bottom-to-top. ---
  int v0 = 0, ndraw = nstart;
  {
    const double us = 1e-6 * fs;
    float vtip = aero_percentile(s, nd, 2.0), vblank = aero_medianf(s, nd), vdepth = vblank - vtip;
    const int nb = (chroma > 4.0e6) ? 5 : 6;    // PAL 5 broad half-lines, NTSC 6
    float q[16] = {0}; int qn = 0, vsync_line = -1;
    for (int li = 0; li < nstart && vsync_line < 0; li++) {
      double ls = starts[li], T = spl;
      for (int half = 0; half < 2; half++) {
        double h0 = ls + half * 0.5 * T;
        long i0 = lround(h0 + 5.5 * us), i1 = lround(h0 + 26.0 * us);
        float qq = 1.f;
        if (i0 >= 0 && i1 <= nd && vdepth > 0.02f) {
          float sum = 0; int c = 0; for (long i = i0; i < i1; i += 4, c++) sum += s[i];
          if (c > 0) qq = (sum / c - vtip) / vdepth;
        }
        q[qn++ & 15] = qq;
      }
      if (qn < 12) continue;
      for (int even = 0; even < 2 && vsync_line < 0; even++) {
        int first = 7 - even;                    // half-lines back from the newest
        auto broad = [&](int back) { return q[(qn - 1 - back) & 15] < 0.5f; };
        bool ok = !broad(first + 1) && !broad(first - nb);
        for (int k = 0; k < nb && ok; k++) ok = broad(first - k);
        if (ok) vsync_line = li - 3;             // the vertical sync began 3 lines back
      }
    }
    // The picture window from the standard (fpvDROID video_std.h): the active picture is window.lines lines
    // starting window.first_line lines after the field's first broad pulse. fpvDROID draws only k in
    // [0, window.lines) with k = line - field_line0 - first_line, so the vertical blanking is never drawn as a
    // band. If the vertical sync was not seen, coast: the hook keeps us aligned on the field start, so the field
    // begins at the window top (fpvDROID's flywheel begins an unseen field where the rhythm has it due).
    const int first_line = (chroma > 4.0e6) ? 22 : 18;   // PAL 22 / NTSC 18 (video_std.h)
    const int act_lines  = (chroma > 4.0e6) ? 288 : 242;  // PAL 288 / NTSC 242
    int field_start = (vsync_line >= 0) ? vsync_line : 0;  // coast at the aligned top when the sync wasn't seen
    if (vsync_line >= 0 && vsync_line < nstart && vsync_samp_out) *vsync_samp_out = starts[vsync_line];
    v0 = ((field_start + first_line) % nstart + nstart) % nstart;
    ndraw = act_lines; if (ndraw > nstart) ndraw = nstart;
  }

  float hn[63]; aero_make_notch(hn, 63, fs, chroma, 1.1e6);
  float *tmp = (float *)malloc((size_t)nd * sizeof(float)); aero_fir(cvbs, nd, hn, 63, tmp);
  float hl2[31]; aero_make_lowpass(hl2, 31, fs, 3.2e6);
  float *luma = (float *)malloc((size_t)nd * sizeof(float)); aero_fir(tmp, nd, hl2, 31, luma);
  float hsm[31]; aero_make_lowpass(hsm, 31, fs, 0.5e6);
  float *sm = (float *)malloc((size_t)nd * sizeof(float)); aero_fir(cvbs, nd, hsm, 31, sm);

  float *sh = (float *)malloc((size_t)nstart * sizeof(float)); int nsh = 0;
  for (int li = 0; li < nstart; li++) { int s0 = starts[li]; if (s0 + a1 > nd) continue;
    float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) if (sm[i] < tip) tip = sm[i];
    sh[nsh++] = aero_median_win(sm, s0 + bp0, s0 + bp1) - tip; }
  float msh = nsh ? aero_medianf(sh, nsh) : 1.f; free(sh);

  double fsc = chroma;
  int bq0 = sw + (int)lround(0.6e-6 * fs), bq1 = bq0 + (int)lround(2.5e-6 * fs);

  // Colour reference, averaged over the whole field. fpvDROID: a reference that follows each line's burst swings
  // with the noise (an FM burst sits at the top of the band, where noise is worst) and the picture gets bands of
  // green and purple. The subcarrier is coherent line to line, so we average every line's burst into one phasor
  // and draw all lines against it. (NTSC: one reference for the field; PAL's swinging V is future work.)
  float ca_g = 1.f, sa_g = 0.f, g_g = 1.f;
  int do_color = color;
  if (color) {
    double BR = 0, BI = 0, suma = 0; int nb = 0;
    for (int li = 0; li < nstart; li++) { int s0 = starts[li]; if (s0 + a1 > nd) continue;
      double br = 0, bi = 0; for (int i = s0 + bq0; i < s0 + bq1; i++) { double ph = 2 * M_PI * fsc / fs * i; float bpv = cvbs[i] - tmp[i]; br += bpv * cos(ph); bi += -bpv * sin(ph); }
      int bn = bq1 - bq0; if (bn > 0) { br /= bn; bi /= bn; BR += br; BI += bi; suma += hypot(br, bi); nb++; } }
    double coh = hypot(BR, BI) / (nb > 0 ? nb : 1);   // coherent (field-averaged) burst amplitude
    double inc = suma / (nb > 0 ? nb : 1);            // mean per-line amplitude (real burst + its noise)
    double ratio = (inc > 1e-9) ? coh / inc : 0.0;    // ~1 clean, ~0.1 pure noise (fpvDROID's colour killer)
    if (ratio < 0.25) {
      do_color = 0;                                   // too little coherent colour: draw monochrome, not noise-colour
    } else {
      double ang = -(atan2(BI, BR) - M_PI);
      ca_g = (float)cos(ang); sa_g = (float)sin(ang);
      g_g = (float)(0.5 / (coh + 1e-9)); if (g_g > 3.0f) g_g = 3.0f;
    }
  }

  float *Yf = (float *)malloc((size_t)nstart * AERO_INT_W * sizeof(float));
  float *Uf = color ? (float *)malloc((size_t)nstart * AERO_INT_W * sizeof(float)) : NULL;
  float *Vf = color ? (float *)malloc((size_t)nstart * AERO_INT_W * sizeof(float)) : NULL;
  int rows = 0, lastrow = -1, good = 0;
  int klp = (int)lround(fs / 1.2e6); if (klp % 2 == 0) klp++; int hk = klp / 2;
  for (int kk = 0; kk < ndraw; kk++) { int li = (v0 + kk) % nstart; int s0 = starts[li]; if (s0 + a1 > nd) continue;
    float tip = 1e9f; for (int i = s0; i < s0 + sw; i++) if (sm[i] < tip) tip = sm[i];
    float hgt = aero_median_win(sm, s0 + bp0, s0 + bp1) - tip;
    int ok = (hgt >= 0.6f * msh && hgt <= 1.6f * msh);
    if (!ok) {
      if (lastrow >= 0) { memcpy(&Yf[(size_t)rows * AERO_INT_W], &Yf[(size_t)lastrow * AERO_INT_W], AERO_INT_W * sizeof(float));
        if (do_color) { memcpy(&Uf[(size_t)rows * AERO_INT_W], &Uf[(size_t)lastrow * AERO_INT_W], AERO_INT_W * sizeof(float));
                     memcpy(&Vf[(size_t)rows * AERO_INT_W], &Vf[(size_t)lastrow * AERO_INT_W], AERO_INT_W * sizeof(float)); }
        rows++; }
      continue;
    }
    good++;
    float black = aero_median_win(luma, s0 + bp0, s0 + bp1);
    if (do_color) {
      const float ca = ca_g, sa = sa_g, g = g_g;   // one field-averaged reference for every line (see above)
      float *tu = (float *)malloc((size_t)W * sizeof(float)), *tv = (float *)malloc((size_t)W * sizeof(float));
      for (int x = 0; x < W; x++) { int i = s0 + a0 + x; double ph = 2 * M_PI * fsc / fs * i; float bpv = cvbs[i] - tmp[i]; float re = bpv * (float)cos(ph), im = -bpv * (float)sin(ph); tu[x] = re * ca - im * sa; tv[x] = re * sa + im * ca; }
      for (int x = 0; x < W; x++) { double su = 0, sv = 0; int c = 0; for (int k = -hk; k <= hk; k++) { int j = x + k; if (j >= 0 && j < W) { su += tu[j]; sv += tv[j]; c++; } } tu[x] = (float)(su / c); tv[x] = (float)(sv / c); }
      for (int x = 0; x < AERO_INT_W; x++) { double fx = (double)x * (W - 1) / (AERO_INT_W - 1); int xi = (int)fx; double fr = fx - xi; int xi2 = xi < W - 1 ? xi + 1 : xi;
        Yf[(size_t)rows * AERO_INT_W + x] = (luma[s0 + a0 + xi] * (1 - fr) + luma[s0 + a0 + xi2] * fr) - black;
        Uf[(size_t)rows * AERO_INT_W + x] = (tu[xi] * (1 - fr) + tu[xi2] * fr) * g;
        Vf[(size_t)rows * AERO_INT_W + x] = (tv[xi] * (1 - fr) + tv[xi2] * fr) * g; }
      free(tu); free(tv);
    } else {
      for (int x = 0; x < AERO_INT_W; x++) { double fx = (double)x * (W - 1) / (AERO_INT_W - 1); int xi = (int)fx; double fr = fx - xi; int xi2 = xi < W - 1 ? xi + 1 : xi;
        Yf[(size_t)rows * AERO_INT_W + x] = (luma[s0 + a0 + xi] * (1 - fr) + luma[s0 + a0 + xi2] * fr) - black; }
    }
    lastrow = rows; rows++;
  }
  int ret = good;
  if (rows > 0) {
    float *flat = (float *)malloc((size_t)rows * AERO_INT_W * sizeof(float)); memcpy(flat, Yf, (size_t)rows * AERO_INT_W * sizeof(float));
    float blk = aero_percentile(flat, rows * AERO_INT_W, 4.0), wht = aero_percentile(flat, rows * AERO_INT_W, 99.0); free(flat);
    float inv = 1.f / (wht - blk + 1e-6f);
    for (int y = 0; y < h; y++) {
      int r = (h > 1) ? (int)((double)y * (rows - 1) / (h - 1)) : 0; if (r < 0) r = 0; if (r >= rows) r = rows - 1;
      for (int x = 0; x < w; x++) {
        int cx = (w > 1) ? (int)((double)x * (AERO_INT_W - 1) / (w - 1)) : 0;
        float Y = (Yf[(size_t)r * AERO_INT_W + cx] - blk) * inv; if (Y < 0) Y = 0; if (Y > 1) Y = 1;
        int R, G, Bv;
        if (do_color) { float U = Uf[(size_t)r * AERO_INT_W + cx], V = Vf[(size_t)r * AERO_INT_W + cx];
          float rf = Y + 1.140f * V, gf = Y - 0.395f * U - 0.581f * V, bf = Y + 2.032f * U;
          R = rf < 0 ? 0 : rf > 1 ? 255 : (int)(rf * 255); G = gf < 0 ? 0 : gf > 1 ? 255 : (int)(gf * 255); Bv = bf < 0 ? 0 : bf > 1 ? 255 : (int)(bf * 255);
        } else { int gi = (int)(Y * 255); R = G = Bv = gi; }
        argb[y * w + x] = 0xFF000000 | (R << 16) | (G << 8) | Bv;
      }
    }
  }
  free(d); free(cvbs); free(s); free(starts); free(tmp); free(luma); free(sm); free(Yf);
  if (color) { free(Uf); free(Vf); }
  return ret;
}

}  // namespace kp
