// SPDX-License-Identifier: GPL-2.0-or-later
// route 3 / goggles2: starts and stops the DJI Goggles 2 output. Finds the goggles on USB, asks for permission if
// it has none yet, then runs a GogglesSink — which encodes the native SDR picture (drawn into the encoder's input
// surface) and sends it to the goggles in Virtual Flight. Started on resume, stopped when the app goes away.
package com.fpvdroid.app

import android.annotation.SuppressLint
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.Handler
import android.os.Looper
import com.fpvdroid.goggles.GogglesSink

class GogglesOutput(private val ctx: Context, private val log: (String) -> Unit) {
    private val usb = ctx.getSystemService(Context.USB_SERVICE) as UsbManager
    private val permAction = "com.fpvdroid.app.USB_PERMISSION_GOGGLES"
    private val ui = Handler(Looper.getMainLooper())
    private var sink: GogglesSink? = null
    private var started = false
    private var askedFor: String? = null    // the device a permission request is out for (no second dialog)

    private val permReceiver = object : BroadcastReceiver() {
        override fun onReceive(c: Context?, i: Intent?) {
            if (i?.action == permAction) { askedFor = null; tryStart() }
        }
    }

    @SuppressLint("UnspecifiedRegisterReceiverFlag")
    fun start() {
        if (!started) {
            started = true
            if (Build.VERSION.SDK_INT >= 33)
                ctx.registerReceiver(permReceiver, IntentFilter(permAction), Context.RECEIVER_NOT_EXPORTED)
            else
                ctx.registerReceiver(permReceiver, IntentFilter(permAction))
        }
        tryStart()
    }

    private fun tryStart() {
        if (!started || sink != null) return
        val d = GogglesSink.djiDevices(usb).firstOrNull() ?: return   // no goggles plugged in: nothing to do
        if (!usb.hasPermission(d)) {
            if (askedFor == d.deviceName) return
            askedFor = d.deviceName
            val pi = PendingIntent.getBroadcast(
                ctx, 0, Intent(permAction).setPackage(ctx.packageName),
                PendingIntent.FLAG_MUTABLE or PendingIntent.FLAG_UPDATE_CURRENT,
            )
            usb.requestPermission(d, pi)
            log("Goggles 2 found on USB; asking for permission.")
            return
        }
        try {
            val s = GogglesSink(usb, d, log) { why -> ui.post { log("Goggles output stopped: $why"); sink = null } }
            s.start()
            sink = s
            log("Goggles 2 output started.")
        } catch (e: Exception) {
            log("Goggles output could not start: ${e.message}")
        }
    }

    fun stop() {
        if (!started) return
        started = false
        try { ctx.unregisterReceiver(permReceiver) } catch (e: IllegalArgumentException) { /* not registered */ }
        sink?.stop()
        sink = null
        askedFor = null
    }
}
