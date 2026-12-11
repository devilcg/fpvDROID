// SPDX-License-Identifier: GPL-2.0-or-later
// route 3 / goggles2: the encoder's picture source. The MediaCodec encoder makes an input Surface; we hand it to
// native (Engine.setGogglesSurface), and the render thread draws each decoded SDR frame onto it. No pixels cross
// JNI here — the GPU draws straight into the encoder.
package com.fpvdroid.goggles

import android.view.Surface
import com.fpvdroid.app.Engine

internal class NativeSurfaceSource(private val w: Int, private val h: Int) : VideoEncoder.Source {
    override fun start(target: Surface, width: Int, height: Int, fps: Int, errors: VideoEncoder.Sink) {
        Engine.get().setGogglesSurface(target, width, height)
    }

    override fun stop() {
        Engine.get().setGogglesSurface(null, 0, 0)
    }

    override fun describe(): String = "fpvDROID SDR picture (${w}x$h)"

    override fun frameRate(wanted: Int): Int = wanted
}
