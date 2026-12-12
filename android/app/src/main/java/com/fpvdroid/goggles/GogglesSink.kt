// SPDX-License-Identifier: GPL-2.0-or-later
// route 3 / goggles2: one DJI Goggles 2 / Integra session. Opens the USB Virtual Flight link, then runs the ported
// AERORUSH Bridge, which handshakes the goggles, encodes the native SDR picture (via NativeSurfaceSource) and sends
// it as DUML V1 video. The whole analog receive + decode comes from fpvDROID; only the goggles output is ours.
package com.fpvdroid.goggles

import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import java.util.function.Supplier

class GogglesSink(
    usb: UsbManager,
    device: UsbDevice,
    private val width: Int,
    private val height: Int,
    private val fps: Int,
    private val log: (String) -> Unit,
    private val onStopped: (String) -> Unit,
) {
    companion object {
        const val WIDTH = 1280   // DJI Goggles 2 Virtual Flight default
        const val HEIGHT = 720
        const val FPS = 30       // default; 60 (Settings.gogglesHighFps) encodes at the field rate for lower latency

        /** Every DJI 2ca3:0020 device on USB (Goggles 2, Integra, Goggles 3 share the id). */
        @JvmStatic
        fun djiDevices(usb: UsbManager): List<UsbDevice> = GogglesLink.djiDevices(usb)
    }

    private val link = GogglesLink(usb, device)
    private val bridge = Bridge(
        link, width, height, fps, 0,
        Supplier<VideoEncoder.Source> { NativeSurfaceSource(width, height) },
        object : Bridge.Listener {
            override fun status(line: String) = log(line)
            override fun connected(goggles: String) = log("Goggles connected: $goggles")
            override fun metrics(m: Bridge.Metrics) {}   // PoC: ignored; add an on-screen readout later
            override fun stopped(why: String) = onStopped(why)
        },
    )

    fun start() = bridge.start()

    fun stop() = bridge.stop()
}
