// SPDX-License-Identifier: GPL-2.0-or-later
// Ported from AERORUSH goggles2-android-bridge (devilcg), re-released GPL-2.0-or-later for fpvDROID integration.
// USB access to the goggles' PC interface (MI_04, bulk OUT 0x04 / IN 0x85) through Android's USB host API.
// No root: Android grants the app the device after the user allows it.
package com.fpvdroid.goggles;

import android.hardware.usb.UsbConstants;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbEndpoint;
import android.hardware.usb.UsbInterface;
import android.hardware.usb.UsbManager;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

final class GogglesLink implements AutoCloseable {
    static final int VENDOR_ID = 0x2CA3, PRODUCT_ID = 0x0020;
    static final int INTERFACE = 4, OUT_ENDPOINT = 0x04, IN_ENDPOINT = 0x85;
    private static final int WRITE_SIZE = 16384, WRITE_TIMEOUT_MS = 500, READ_TIMEOUT_MS = 100;

    private final UsbDeviceConnection connection;
    private final UsbInterface intf;
    private final UsbEndpoint out, in;
    final UsbDevice device;
    private volatile boolean closed;

    /** Every DJI 2ca3:0020 device on USB (Goggles 2, Integra, Goggles 3 share the id). */
    static List<UsbDevice> djiDevices(UsbManager usb) {
        List<UsbDevice> list = new ArrayList<>();
        for (UsbDevice d : usb.getDeviceList().values())
            if (d.getVendorId() == VENDOR_ID && d.getProductId() == PRODUCT_ID) list.add(d);
        return list;
    }

    /** The vendor interface 4 (class 255/67/1) with bulk OUT 0x04 and IN 0x85, or null. */
    static UsbInterface controlInterface(UsbDevice d) {
        for (int i = 0; i < d.getInterfaceCount(); i++) {
            UsbInterface f = d.getInterface(i);
            if (f.getId() != INTERFACE || f.getAlternateSetting() != 0) continue;
            if (f.getInterfaceClass() != 255 || f.getInterfaceSubclass() != 67 || f.getInterfaceProtocol() != 1) continue;
            UsbEndpoint o = null, n = null;
            for (int e = 0; e < f.getEndpointCount(); e++) {
                UsbEndpoint ep = f.getEndpoint(e);
                if (ep.getType() != UsbConstants.USB_ENDPOINT_XFER_BULK) continue;
                if (ep.getAddress() == OUT_ENDPOINT) o = ep;
                if (ep.getAddress() == IN_ENDPOINT) n = ep;
            }
            if (o != null && n != null) return f;
        }
        return null;
    }

    GogglesLink(UsbManager usb, UsbDevice d) throws IOException {
        device = d;
        intf = controlInterface(d);
        if (intf == null) throw new IOException("This DJI device has no Virtual Flight interface (MI_04 255/67/1)");
        UsbEndpoint o = null, n = null;
        for (int e = 0; e < intf.getEndpointCount(); e++) {
            UsbEndpoint ep = intf.getEndpoint(e);
            if (ep.getAddress() == OUT_ENDPOINT) o = ep;
            if (ep.getAddress() == IN_ENDPOINT) n = ep;
        }
        out = o;
        in = n;
        connection = usb.openDevice(d);
        if (connection == null) throw new IOException("Android did not open the goggles (permission?)");
        if (!connection.claimInterface(intf, true)) {
            connection.close();
            throw new IOException("Could not claim the goggles' interface 4");
        }
    }

    /** Writes all bytes, in pieces of at most 16 KB. */
    synchronized void write(byte[] data) throws IOException {
        for (int off = 0; off < data.length; ) {
            if (closed) throw new IOException("USB closed");
            int n = Math.min(WRITE_SIZE, data.length - off);
            int sent = connection.bulkTransfer(out, data, off, n, WRITE_TIMEOUT_MS);
            if (sent <= 0) throw new IOException("USB write failed (" + sent + "): cable out or goggles off?");
            off += sent;
        }
    }

    /** Bytes read into buf, 0 on timeout (Android reports timeouts and errors alike as -1). */
    int read(byte[] buf) {
        if (closed) return 0;
        int n = connection.bulkTransfer(in, buf, buf.length, READ_TIMEOUT_MS);
        return Math.max(n, 0);
    }

    @Override public void close() {
        if (closed) return;
        closed = true;
        try { connection.releaseInterface(intf); } catch (RuntimeException ignored) { }
        connection.close();
    }
}
