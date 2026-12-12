// SPDX-License-Identifier: GPL-2.0-or-later
// AERORUSH decoder.
//
// Our decoder now runs fpvDROID's proven streaming video pipeline (video.cpp Decoder + its components:
// picture_filters.h, line_separator.h, burst_lock.h, field_rhythm.h, sync_levels.h, line_draw.h, ...), which
// are GPL-2.0 and attributed. We own the integration: AERORUSH drives a FrontEnd in decode-only mode (it is
// handed the discriminator output DemodBlock.d that fpvDROID already produced), configures it, and relays its
// frames through the same sink.
//
// Why: a batch decoder (buffer a field, decode, repeat) can't match a line-by-line streaming decoder on latency
// or on sync robustness. Rather than reimplement that from scratch one fix at a time, we reuse fpvDROID's
// streaming engine and keep control of it here, so we get its low latency (strips: each field goes out in
// line-sized pieces) and its rich 3-line-comb colour. Individual stages can later be swapped for our own.
#include "aerorush_decode.h"

#include <memory>

namespace kp {

std::atomic<bool> g_aerorush_decoder{false};

namespace {
// The sink for the frame currently being produced. FrontEnd is constructed once with a forwarding sink (below);
// each decode() call points this at that call's sink first. decode() runs the sink synchronously, so this is set
// for the whole of the call.
thread_local const FrameSink *g_cur_sink = nullptr;
}  // namespace

void aerorush_decode(const std::vector<float> &din, double fs, int width, int height,
                     const FrameSink &sink, double t_end, std::vector<uint8_t> &scratch,
                     bool comb_on, bool smooth_on) {
  (void)height; (void)scratch;
  if (fs <= 0) return;

  // One FrontEnd per thread, rebuilt only if the sample rate or width changes (keeps all streaming state across
  // calls, which is what makes it low-latency and stable). It is fed in decode-only mode.
  static thread_local std::unique_ptr<FrontEnd> fe;
  static thread_local double fe_fs = 0;
  static thread_local int fe_w = 0;

  g_cur_sink = &sink;
  if (!fe || fe_fs != fs || fe_w != width) {
    DecoderOpts o; o.colour = true; o.width = width;
    PictureOpts p; p.comb = comb_on; p.smooth_lines = smooth_on; p.strips = true;  // strips -> line-by-line, low latency
    fe = std::make_unique<FrontEnd>(fs, 0.0,
        [](const Frame &f) { if (g_cur_sink && *g_cur_sink) (*g_cur_sink)(f); }, o, p);
    fe_fs = fs; fe_w = width;
  }
  // Live switches (the app's Comb filter / Smooth lines); strips stays on for latency.
  { PictureOpts p; p.comb = comb_on; p.smooth_lines = smooth_on; p.strips = true; fe->set_picture(p); }

  fe->decode(din, t_end);
}

}  // namespace kp
