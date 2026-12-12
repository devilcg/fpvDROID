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

// Our clean-room decoder (aerorush_own_decode.cpp): discriminator samples -> argb (0xFFRRGGBB). Returns lines
// locked; *vsync_samp = sample offset of the vertical sync in the window (-1 if none), for continuous relock.
int aerorush_decode_disc(const float *d, int nd, double fs, int color, int *argb, int w, int h, int *vsync_samp);

void aerorush_decode(const std::vector<float> &din, double fs, int width, int height,
                     const FrameSink &sink, double t_end, std::vector<uint8_t> &scratch,
                     bool comb_on, bool smooth_on) {
  (void)comb_on; (void)smooth_on; (void)t_end;
  if (fs <= 0) return;

  static thread_local std::vector<float> acc;   // accumulated discriminator output across blocks
  static thread_local std::vector<int> argb;    // our decoder's ARGB frame
  static thread_local int coast = 0;            // fields we may still coast without a fresh vertical sync

  acc.insert(acc.end(), din.begin(), din.end());
  const size_t field = static_cast<size_t>(fs / 60.0);    // NTSC field in samples
  const size_t win = field + field / 4;                   // decode window: a field + margin so a vsync near the
                                                          // boundary is fully inside and can be located

  // Continuous, stateful like fpvDROID's Decoder flywheel: instead of chopping the stream into independent
  // fs/60 windows (which drift against the real field period and make the picture jump when a window splits a
  // vertical sync), we re-lock every frame. Decode a window, find its vertical sync, emit the frame, then
  // advance the accumulator PAST that whole field so the next window begins at the next vertical sync. The
  // phase is taken fresh each frame, so it never accumulates drift.
  // Stay real-time. A demod block can be longer than one field, and on a phone that can't decode every field in
  // time the buffer would grow without bound until the picture freezes. So keep only the newest ~2 fields and
  // decode from there: old backlog is dropped (lower latency) instead of decoded and discarded (wasted CPU).
  if (acc.size() > 2 * win) acc.erase(acc.begin(), acc.end() - 2 * win);

  while (acc.size() >= win) {
    argb.assign(static_cast<size_t>(width) * height, 0xFF000000);
    int vsync = -1;
    const int lines = aerorush_decode_disc(acc.data(), static_cast<int>(win), fs, 1, argb.data(), width, height, &vsync);

    // fpvDROID's flywheel does not drop a field whose vertical sync it missed: once a rhythm is known it begins
    // that field where it is due and coasts (field_rhythm.cpp overdue/start_field). We do the same with a bounded
    // coast budget: a located vertical sync refills it; a miss draws the aligned (coasted) field and spends one.
    // Only once the budget runs out (lock truly lost) do we stop emitting and hold the last good frame.
    if (vsync >= 0) coast = 8;
    const bool draw = lines > 0 && (vsync >= 0 || coast > 0);
    if (draw && vsync < 0) coast--;
    if (draw) {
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
      f.data = scratch.data(); f.width = width; f.height = height; f.y0 = 0; f.y1 = height;
      if (sink) sink(f);
    }

    // Advance: if we found the vertical sync, drop up to the NEXT one (this field is drawn) so the next window
    // opens on a vertical sync; otherwise step one field and try again. Always >= one field, so the buffer is
    // fully drained below win each call and latency stays bounded.
    size_t adv = (vsync >= 0) ? static_cast<size_t>(vsync) + field : field;
    if (adv < field / 2) adv = field;                     // never stall
    if (adv > acc.size()) adv = acc.size();
    acc.erase(acc.begin(), acc.begin() + adv);
  }
}

}  // namespace kp
