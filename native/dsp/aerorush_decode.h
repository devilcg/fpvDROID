// SPDX-License-Identifier: GPL-2.0-or-later
// AERORUSH decoder hook: an alternative to fpvDROID's Decoder, selectable at runtime for on-hardware A/B.
// Takes fpvDROID's discriminator output (DemodBlock.d, at fs) and emits a 720x484 RGBX Frame through the
// same sink. Clean-room AERORUSH code (native/dsp of the aerorush-demod project), GPL-2.0-or-later.
#pragma once
#include <atomic>
#include <cstdint>
#include <vector>
#include "video.h"  // kp::Frame, kp::FrameSink

namespace kp {

// Runtime switch (set from the app via JNI). false: fpvDROID's decoder; true: the AERORUSH decoder.
extern std::atomic<bool> g_aerorush_decoder;

// Decode one block of discriminator output into an RGBX frame and emit it via sink.
// `scratch` is a caller-owned buffer that Frame.data points into, so it must outlive the sink call.
// comb_on: 3-line comb colour (rich, heavier). false: a light single-line colour path (lower latency).
// smooth_on: calm U/V smoothing. Both come from the app's Comb filter / Smooth lines switches.
void aerorush_decode(const std::vector<float> &d, double fs, int width, int height,
                     const FrameSink &sink, double t_end, std::vector<uint8_t> &scratch,
                     bool comb_on = true, bool smooth_on = true);

}  // namespace kp
