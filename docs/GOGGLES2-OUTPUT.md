# Goggles 2 output for fpvDROID (route: SDR analog → DJI Goggles 2)

Status: **design + PoC scaffolding. Not yet built on device, not yet run on hardware.**

## Idea

fpvDROID already turns a phone into a low-latency **analog FPV SDR receiver**
(RTL8812BU Wi-Fi adapter → native DSP demod → `VideoRenderer`, ~13–22 ms on a
Pixel 8 Pro). This feature adds a second output: the same decoded picture is also
encoded to H.264 and sent to a **DJI Goggles 2 / Integra** over USB in **Virtual
Flight** mode — no root, no capture card.

Result: antenna → phone (SDR demod) → Goggles 2, at SDR latency instead of the
~100 ms of an analog-receiver-plus-UVC-capture-stick chain.

## Why this fits fpvDROID's design

- The decoded frame already exists as RGBX in `kp::VideoRenderer::upload()`
  (`native/render/video_renderer.h`).
- `VideoRenderer::draw(target, …)` can draw into **any** framebuffer / EGL
  surface, not only the phone's window surface.
- The app already hands a display `Surface` to native via
  `Native.setSurface()` (`android/app/.../Native.kt` → `fpvdroid_jni.cpp`).

So we add a **second render target**: a `MediaCodec` encoder input surface. The
render thread draws each frame to the screen (as today) and, when goggles output
is on, also to the encoder surface. No screen capture, no extra pixel copy, GPU
scaled to the goggles' 1280×720.

## Data flow

```
antenna → RTL8812BU (SDR) → native dsp demod
        → VideoRenderer::upload(RGBX)
        → render thread draws:
            (1) phone display        (unchanged)
            (2) encoder Surface 1280×720   (new, when goggles connected)
        → MediaCodec H.264 → DUML V1 Virtual Flight packets → Goggles 2 (USB)
```

## Components

### Reused from fpvDROID (GPL-2.0, unchanged)
- SDR front-end (`native/radio`, `third_party/wifi-sdr`)
- analog DSP demod (`native/dsp`)
- `VideoRenderer` (`native/render`) — gains a second draw target only
- the render thread / screen loop (`native/render/screen.h`)

### Reused from goggles2-android-bridge (our copyright, re-released GPL-2.0-or-later)
- `VideoEncoder` — `MediaCodec` H.264, Snapdragon low-latency vendor key,
  Baseline, no B-frames, keyint, Annex-B AUD, ≤56 000 bytes/frame
- `Duml` + `AnnexB` (core) — DUML V1 video packetisation / frame splitting
- `GogglesLink` — USB Virtual Flight link to DJI 2ca3:0020 (interface 4, bulk
  OUT 0x04 / IN 0x85), no root

### New glue (this feature)
1. **JNI** `Native.setGogglesSurface(surface, width, height)` →
   `ANativeWindow_fromSurface` → hand to the render thread.
2. **native**: after the normal present, if a goggles surface is set, make its
   EGL surface current and `VideoRenderer::draw()` the current frame at
   1280×720 (4:3 Fit), then `eglSwapBuffers`.
3. **Java `GogglesSink`**: owns `VideoEncoder` (with `createInputSurface()`),
   passes that Surface to (1); drains encoder output → `Duml`/`AnnexB` →
   `GogglesLink` USB.
4. **MainActivity**: when a DJI 2ca3:0020 with the Virtual Flight interface is
   plugged in, request USB permission, start `GogglesSink`; a toggle to turn the
   goggles output on/off.

## Encoder constraints (DJI Goggles 2 Virtual Flight)

From goggles2-android-bridge (verified against the goggles): H.264 **Baseline**,
**1 reference frame, no B-frames**, Annex-B with **AUD**, a keyframe about every
second, each encoded frame kept **≤ 56 000 bytes** (the DUML V1 video path drops
larger frames). 1280×720. These are already how `VideoEncoder` is configured.

## Licensing

fpvDROID and its SDR core (`wifi-sdr`) are **GPL-2.0**; `wifi-sdr` is
GPL-2.0-**only**. goggles2-android-bridge is GPL-3.0-or-later, but the four
reused classes above are **our own copyright**, so we re-release them here under
**GPL-2.0-or-later**. The combined work is distributable under **GPL-2.0** — free
and open, source published, no added restrictions. We do **not** pull any
GPL-3.0-only library into this build.

## Build & test

- Build: Android Studio / `./gradlew assembleDebug` on a machine with the
  Android SDK + NDK (fpvDROID has native C++: NDK + CMake + libusb + wifi-sdr).
- Static/unit checks (no hardware): DUML packetiser (≤56 000 bytes, Virtual
  Flight packet shape), an off-screen FBO render at 1280×720 via the native
  bench (`native/tools`).
- Hardware test (pending parts): RTL8812BU + an analog Tx + a Goggles 2/Integra
  → confirm picture, then measure latency against the UVC-capture path.

## Not done / open

- Built on device: no. Run on hardware: no.
- `GogglesSink` drain loop + USB back-pressure handling to finalise.
- Whether to tap the existing native `record()` timing or run an independent
  present into the encoder surface (current plan: independent, decoupled).
