// AERORUSH line renderer (Option B). fpvDROID's Decoder keeps doing all of the hard, proven work — capture,
// USB, antenna combine, FM demod, sync tracking, the notch chain that separates luma and chroma into the sample
// rings, the burst lock, vertical sync, the field flywheel and the real-time field weaving. When the AERORUSH
// decoder toggle is on, this is the ONLY stage that is ours: one line of video (its luma and baseband chroma,
// already in the rings) turned into a row of RGBX pixels. It mirrors the arithmetic of fpvDROID's line_draw.cpp
// (so the picture is correct and framed exactly as fpvDROID frames it), written as our own scalar implementation
// with our YUV->RGB, and leaves out the comb-filter / PAL-D / "calm" and channel-filter paths (those keep
// fpvDROID's drawer). Because fpvDROID's filters produced the rings, we no longer run our own heavy per-field
// FIR pipeline here — this is a light per-pixel loop.
#include <complex>
#include <cstdint>

#include "burst_lock.h"
#include "line_draw.h"   // LineInfo, DrawParams
#include "rings.h"       // SampleRings
#include "video_std.h"   // VideoStd, PictureWindow

namespace kp {

void aerorush_draw_line(uint32_t *row, const SampleRings &R, const LineInfo &l, const DrawParams &p, int width,
                        double fs, const VideoStd &vstd) {
  using cf = std::complex<float>;

  // Levels -> luma normalisation (line_draw.cpp draw()): white sits 2.5 sync-depths above blanking.
  const float white = p.blank + 2.5f * (p.blank - p.tip);
  const float yscale = 1.f / (white - p.blank + 1e-9f);
  const float sg = p.sign, sb = p.sign * p.blank;

  // Colour: derotate the baseband chroma by the burst phase and scale by the burst size (same constants as
  // fpvDROID: chroma comes out as -(U + jV)/2 against a burst of +1/2, so 0.215 / burst-size).
  const LineColour &c = l.colour;
  const bool colour = c.on;
  const float k_uv = 0.215f / std::max(c.size, 1e-6f);
  const cf rot = std::polar(1.f, static_cast<float>(-c.phase));
  const float rr = rot.real(), ri = rot.imag();
  const float cdel = static_cast<float>(p.cdel);
  const float vsw = c.v_switched ? -1.f : 1.f;   // PAL: its V is switched

  // Picture window in samples (video_std.h): the active picture starts start_us after the hsync and is width_us
  // wide; pixel x lies px_off = aw * x / width samples into it.
  const double a0 = vstd.window.start_us * 1e-6 * fs;
  const double aw = vstd.window.width_us * 1e-6 * fs;
  const double base = l.ls + a0;
  const size_t mask = R.mask;
  const float *lr = R.luma.data();
  const cf *chr = R.chroma.data();

  for (int x = 0; x < width; x++) {
    const double at = base + aw * x / width;
    const int64_t i0 = static_cast<int64_t>(at);
    // pixels whose samples are not in the rings (past the stream's end, or too far back) are black
    if (!R.kept(i0, 8) || !R.written(i0 + 9)) { row[x] = 0xFF000000u; continue; }
    const float f = static_cast<float>(at - i0);
    const float lum = lr[i0 & mask] * (1.f - f) + lr[(i0 + 1) & mask] * f;
    float Y = sg * (lum - sb) * yscale;

    float Rf, Gf, Bf;
    if (colour) {
      const double pc = at + cdel;
      const int64_t j0 = static_cast<int64_t>(pc);
      const float fc = static_cast<float>(pc - j0);
      const cf cc = chr[j0 & mask] + (chr[(j0 + 1) & mask] - chr[j0 & mask]) * fc;
      const float cre = cc.real(), cim = cc.imag();
      const float U = -((cre * rr - cim * ri) * k_uv);
      const float V = -((cre * ri + cim * rr) * k_uv) * vsw;
      Rf = Y + 1.140f * V;
      Gf = Y - 0.395f * U - 0.581f * V;
      Bf = Y + 2.032f * U;
    } else {
      Rf = Gf = Bf = Y;
    }
    const int Ri = Rf < 0 ? 0 : Rf > 1 ? 255 : static_cast<int>(Rf * 255);
    const int Gi = Gf < 0 ? 0 : Gf > 1 ? 255 : static_cast<int>(Gf * 255);
    const int Bi = Bf < 0 ? 0 : Bf > 1 ? 255 : static_cast<int>(Bf * 255);
    // Pack exactly as fpvDROID's rgb_px (pixels.h): R in the low byte -> memory order R,G,B,A. (Packing R in the
    // high byte instead swaps red and blue, which turned skin tones purple while grey stayed correct.)
    row[x] = 0xFF000000u | (static_cast<uint32_t>(Bi) << 16) | (static_cast<uint32_t>(Gi) << 8) |
             static_cast<uint32_t>(Ri);
  }
}

}  // namespace kp
