// SPDX-License-Identifier: GPL-2.0-or-later
// AERORUSH decoder hook. When the AERORUSH toggle is on, the radio's decode thread sends us fpvDROID's
// discriminator output (DemodBlock.d, at fs_demod) instead of running fpvDROID's own Decoder. We accumulate
// it into roughly one-and-a-half fields and run the AERORUSH clean-room video decoder (aerorush_own_decode.cpp:
// aerorush_decode_disc — DC restore, CVBS/sync filtering, polarity + line-period lock, chroma demod, YUV->RGB),
// then emit the finished RGBA picture through the same sink fpvDROID uses. So fpvDROID does capture / USB /
// antenna combine / FM demod / scan / lock (shared plumbing), and the PICTURE is produced by our own decoder.
#include "aerorush_decode.h"

#include <cstdint>
#include <vector>

namespace kp {

std::atomic<bool> g_aerorush_decoder{false};

// Our clean-room decoder (aerorush_own_decode.cpp): discriminator samples -> argb (0xFFRRGGBB). Returns lines locked.
int aerorush_decode_disc(const float *d, int nd, double fs, int color, int *argb, int w, int h);

void aerorush_decode(const std::vector<float> &din, double fs, int width, int height,
                     const FrameSink &sink, double t_end, std::vector<uint8_t> &scratch,
                     bool comb_on, bool smooth_on) {
  (void)comb_on; (void)smooth_on; (void)t_end;
  if (fs <= 0) return;

  static thread_local std::vector<float> acc;   // accumulated discriminator output across blocks
  static thread_local std::vector<int> argb;    // our decoder's ARGB frame

  acc.insert(acc.end(), din.begin(), din.end());
  // Use the NTSC field (fs/60), the smaller of the two: for an NTSC signal it is exactly one field; for PAL it
  // is ~0.83 field — still one picture. Sizing to the PAL field (fs/50) would be 1.2 NTSC fields and the extra
  // 0.2 shows as a bright band at the bottom.
  const size_t field = static_cast<size_t>(fs / 60.0);
  if (acc.size() < field) return;
  argb.assign(static_cast<size_t>(width) * height, 0xFF000000);
  const int lines = aerorush_decode_disc(acc.data(), static_cast<int>(field), fs, 1, argb.data(), width, height);
  acc.clear();                                            // independent frames (clean; continuity can come later)
  if (lines <= 0) return;                                 // no lock this round — keep the last good frame on screen

  scratch.resize(static_cast<size_t>(width) * height * 4);
  const int *px = argb.data();
  uint8_t *o = scratch.data();
  for (int i = 0; i < width * height; i++) {
    const int v = px[i];
    o[i * 4 + 0] = static_cast<uint8_t>((v >> 16) & 0xff);  // R
    o[i * 4 + 1] = static_cast<uint8_t>((v >> 8) & 0xff);   // G
    o[i * 4 + 2] = static_cast<uint8_t>(v & 0xff);          // B
    o[i * 4 + 3] = 0xff;                                     // A
  }
  Frame f;
  f.data = scratch.data();
  f.width = width;
  f.height = height;
  f.y0 = 0;
  f.y1 = height;
  if (sink) sink(f);
}

}  // namespace kp
