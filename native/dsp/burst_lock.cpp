// fpvDROID decoder: the colour reference. See burst_lock.h.
#include "burst_lock.h"

#include <algorithm>
#include <cmath>

namespace kp {

using cf = std::complex<float>;

bool BurstLock::line(const Burst &burst, int64_t li, float depth, bool &pal_v) {
  const cf b = burst.mean;
  const float mag = std::abs(b);
  const double pred = _last_line < 0 ? std::arg(b) : _phase + _dphi * (li - _last_line);
  const Way now = way();
  const bool mean = now == Way::mean;
  if (mean != _mean) {
    _mean = mean;
    _z = cf{};
    _zn = 0;
    _zmag = _nvar = 0;
  }
  pal_v = false;
  if (mean) {
    // PAL: the V switch alternates every line, so once a clean line has anchored which parity carries it
    // (_pal_v_line/_pal_vsw), predict this line's switch from the line parity instead of measuring it from a
    // burst that is now mostly noise. follow_mean turns the burst back by that predicted switch before it joins
    // the mean. Without an anchor the switch is unknown: a fixed de-swing of a +-45 deg burst leaves the two
    // parities 90 deg apart (orthogonal, not antiphase), so the mean would NOT cancel and a false colour could
    // lock. So with no parity yet, keep it monochrome (as the old code did for all noisy PAL) until a clean line
    // anchors the parity; the realistic case (good signal that then degrades) anchors it before the fade.
    if (_pal && _pal_v_line < 0) return killer(false);
    if (_pal) pal_v = _pal_vsw ^ (((li - _pal_v_line) & 1) != 0);
    return follow_mean(b, mag, burst.noise, pred, li, pal_v);
  }
  double e = std::arg(b * std::polar(1.f, static_cast<float>(-pred)));
  if (_pal) {
    // The burst sits 45 degrees either side of the reference: at baseband a normal line's burst (135 deg
    // in U/V) lands at -45, a V-switched line's (225 deg) at +45.
    pal_v = e > 0;
    e += pal_v ? -M_PI / 4 : M_PI / 4;
    _pal_v_line = li;  // anchor the V-switch parity while the sync is clean, for the mean path to predict from
    _pal_vsw = pal_v;
  }
  if (_last_line < 0) {
    _phase = pred + e;
    _dphi = 0;
  } else {
    _phase = pred + 0.2 * e;
    _dphi += 0.01 * e / std::max<int64_t>(1, li - _last_line);
  }
  _phase = std::remainder(_phase, 2 * M_PI);
  note(li, mag, static_cast<float>(std::fabs(e)));
  _size = _mag;
  // a burst near the expected size (~1/4 of the sync depth) and steady, in a signal whose sync is not too noisy
  return killer(now == Way::each && _mag > 0.08f * depth && _err < 0.5f);
}

bool BurstLock::follow_mean(cf b, float mag, float nv, double pred, int64_t li, bool pal_v) {
  cf d = b * std::polar(1.f, static_cast<float>(-pred));
  // PAL: undo the line's +-45 deg V-switch swing (predicted from parity by the caller) so the mean is coherent.
  if (_pal) d *= std::polar(1.f, static_cast<float>(pal_v ? -M_PI / 4 : M_PI / 4));
  _zn = std::min(_zn + 1, kLines);
  const float a = 1.f / static_cast<float>(_zn);
  _z += a * (d - _z);
  _zmag += a * (mag - _zmag);
  _nvar += a * (nv - _nvar);
  const double ez = std::arg(_z), step = kStep * ez;
  _dphi += kDrift * ez / static_cast<double>(std::max<int64_t>(1, li - _last_line));
  _phase = std::remainder(pred + step, 2 * M_PI);
  _z *= std::polar(1.f, static_cast<float>(-step));  // (the mean is against the reference, and turns with it)
  note(li, mag, std::fabs(std::arg(d)));
  if (_zn < kMin) return _on;  // (as it was, until there is a mean to go by)
  const float coh = _zmag > 0 ? std::min(1.f, std::abs(_z) / _zmag) : 0;  // how much of the bursts is left in it
  const bool on = killer(coh > (_on ? kOff : kOn));
  // the burst's size as the mean has it, and the saturation down by the signal's share (LineColour::size divides)
  const float s = std::norm(_z), share = s / std::max(s + kNoise * _nvar, 1e-12f);
  _size = std::abs(_z) / std::max(share, 0.02f);
  return on;
}

// How calm the colour is drawn. Averaged (Way::mean): kMeanCalm. Line by line, NTSC, with the sync's snr known and
// under kEachHi: t of the way from sharp to kEachCalm, which it is at kEachLo and under.
Calm BurstLock::calm() const {
  if (_mean) return kMeanCalm;
  if (_pal || _snr <= 0 || _snr >= kEachHi) return {};
  const float t = std::min(1.f, (kEachHi - _snr) / (kEachHi - kEachLo));
  return {1.f - t * (1.f - kEachCalm.share), static_cast<int>(std::lround(t * kEachCalm.cells))};
}

// A burst has been followed: e, its |phase error| against the reference as it was predicted.
void BurstLock::note(int64_t li, float mag, float e) {
  _last_line = li;
  _mag += 0.05f * (mag - _mag);
  _err += 0.05f * (e - _err);
}

// The colour killer, with hysteresis: a count that a good burst raises by one (to 60 at most) and a bad one lowers
// by one. Colour comes on at 40 and goes off at 0. The bad-line penalty was two; at one the colour holds through
// twice as many bad lines before it is killed, so a signal hovering at the margin stays in colour instead of
// flicking to mono. A dead signal has no burst (coherence ~0, ok stays false) so it still drops to mono.
bool BurstLock::killer(bool ok) {
  _good = ok ? std::min(_good + 1, 60) : std::max(_good - 1, 0);
  if (!_on && _good >= 40) _on = true;
  if (_on && _good == 0) _on = false;
  return _on;
}

}  // namespace kp
