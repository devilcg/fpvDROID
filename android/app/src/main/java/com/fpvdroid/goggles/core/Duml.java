// SPDX-License-Identifier: GPL-2.0-or-later
// Ported from AERORUSH goggles2-android-bridge (devilcg), re-released GPL-2.0-or-later for fpvDROID integration.
// DUML V1 packets for the DJI Goggles 2 / Integra PC USB route (DJI Virtual Flight).
// Ported from goggles-bridge (GPL-3.0, github.com/Ammaar-Alam/goggles-bridge): duml.py, control.py, pc_video.py.
package com.fpvdroid.goggles.core;

import java.io.ByteArrayOutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public final class Duml {
    private Duml() {}

    public static final int V1_OVERHEAD = 13;
    public static final int V1_MAX_LENGTH = 1023;
    public static final int VIDEO_HEADER_SIZE = 32;
    /** Encoded bytes per video packet: 1023 - 13 - 32 = 978. */
    public static final int VIDEO_CHUNK = V1_MAX_LENGTH - V1_OVERHEAD - VIDEO_HEADER_SIZE;

    // (device type, device id) of the computer on the PC USB route, and the goggles' device type
    public static final int PC_TYPE = 10, PC_ID = 1, GOGGLES = 0x1C;

    // (command set << 8 | command id)
    public static final int HEARTBEAT = 0x0000, DEVICE_INFO = 0x00FF, SIM_MODE = 0x0B1A, VIDEO = 0x0B53;

    // ---- checksums -------------------------------------------------------------------------------------------

    private static final int[] CRC8 = table(0x8C);
    private static final int[] CRC16 = table16(0x8408);

    private static int[] table(int poly) {
        int[] t = new int[256];
        for (int v = 0; v < 256; v++) {
            int x = v;
            for (int i = 0; i < 8; i++) x = (x >>> 1) ^ ((x & 1) != 0 ? poly : 0);
            t[v] = x;
        }
        return t;
    }

    private static int[] table16(int poly) {
        int[] t = new int[256];
        for (int v = 0; v < 256; v++) {
            int x = v;
            for (int i = 0; i < 8; i++) x = (x >>> 1) ^ ((x & 1) != 0 ? poly : 0);
            t[v] = x & 0xFFFF;
        }
        return t;
    }

    public static int crc8(byte[] d, int off, int len) {
        int v = 0x77;
        for (int i = off; i < off + len; i++) v = CRC8[(v ^ d[i]) & 0xFF];
        return v;
    }

    /** Reflected CRC-16 (polynomial 0x1021 reflected = 0x8408) with DJI's seed 0x3692. */
    public static int crc16(byte[] d, int off, int len) {
        int v = 0x3692;
        for (int i = off; i < off + len; i++) v = (v >>> 8) ^ CRC16[(v ^ d[i]) & 0xFF];
        return v & 0xFFFF;
    }

    // ---- V1 packet -------------------------------------------------------------------------------------------

    public static final class Packet {
        public final int command;            // set << 8 | id
        public final int senderType, senderId, receiverType, receiverId;
        public final boolean isResponse;
        public final int ack, sequence;
        public final byte[] payload;

        public Packet(int command, int senderType, int senderId, int receiverType, int receiverId,
                      boolean isResponse, int ack, int sequence, byte[] payload) {
            this.command = command;
            this.senderType = senderType;
            this.senderId = senderId;
            this.receiverType = receiverType;
            this.receiverId = receiverId;
            this.isResponse = isResponse;
            this.ack = ack;
            this.sequence = sequence & 0xFFFF;
            this.payload = payload == null ? new byte[0] : payload;
        }

        public int commandSet() { return command >>> 8; }
        public int commandId() { return command & 0xFF; }

        public byte[] serialize() {
            int length = payload.length + V1_OVERHEAD;
            if (length > V1_MAX_LENGTH) throw new IllegalArgumentException("V1 packet exceeds its 10-bit length field");
            byte[] out = new byte[length];
            int sv = length | 0x400;
            out[0] = 0x55;
            out[1] = (byte) sv;
            out[2] = (byte) (sv >>> 8);
            out[3] = (byte) crc8(out, 0, 3);
            out[4] = (byte) (senderType | senderId << 5);
            out[5] = (byte) (receiverType | receiverId << 5);
            out[6] = (byte) sequence;
            out[7] = (byte) (sequence >>> 8);
            out[8] = (byte) ((isResponse ? 0x80 : 0) | ack << 5);
            out[9] = (byte) commandSet();
            out[10] = (byte) commandId();
            System.arraycopy(payload, 0, out, 11, payload.length);
            int crc = crc16(out, 0, length - 2);
            out[length - 2] = (byte) crc;
            out[length - 1] = (byte) (crc >>> 8);
            return out;
        }

        /** Parses one complete packet; throws IllegalArgumentException when it is not a valid V1 packet. */
        public static Packet parse(byte[] d, int off, int len) {
            if (len < V1_OVERHEAD || d[off] != 0x55) throw new IllegalArgumentException("Missing V1 header");
            int sv = (d[off + 1] & 0xFF) | (d[off + 2] & 0xFF) << 8;
            if (sv >>> 10 != 1 || (sv & V1_MAX_LENGTH) != len) throw new IllegalArgumentException("V1 version or length");
            if (crc8(d, off, 3) != (d[off + 3] & 0xFF)) throw new IllegalArgumentException("V1 header CRC");
            int crc = (d[off + len - 2] & 0xFF) | (d[off + len - 1] & 0xFF) << 8;
            if (crc16(d, off, len - 2) != crc) throw new IllegalArgumentException("V1 CRC");
            int flags = d[off + 8] & 0xFF;
            if ((flags & 31) != 0) throw new IllegalArgumentException("Unsupported V1 encryption/reserved bits");
            int s = d[off + 4] & 0xFF, r = d[off + 5] & 0xFF;
            return new Packet((d[off + 9] & 0xFF) << 8 | (d[off + 10] & 0xFF), s & 31, s >>> 5, r & 31, r >>> 5,
                    (flags & 0x80) != 0, (flags >>> 5) & 3, (d[off + 6] & 0xFF) | (d[off + 7] & 0xFF) << 8,
                    Arrays.copyOfRange(d, off + 11, off + len - 2));
        }
    }

    /** Reassembles V1 packets across USB reads and skips bytes that do not start a valid packet. */
    public static final class Stream {
        private byte[] buf = new byte[0];
        public long discarded;

        public List<Packet> feed(byte[] data, int len) {
            byte[] n = Arrays.copyOf(buf, buf.length + len);
            System.arraycopy(data, 0, n, buf.length, len);
            buf = n;
            List<Packet> out = new ArrayList<>();
            int p = 0;
            while (buf.length - p >= 4) {
                int sv = (buf[p + 1] & 0xFF) | (buf[p + 2] & 0xFF) << 8;
                int size = sv & V1_MAX_LENGTH;
                if (buf[p] != 0x55 || sv >>> 10 != 1 || size < V1_OVERHEAD || crc8(buf, p, 3) != (buf[p + 3] & 0xFF)) {
                    p++;
                    discarded++;
                    continue;
                }
                if (buf.length - p < size) break;
                try {
                    out.add(Packet.parse(buf, p, size));
                    p += size;
                } catch (IllegalArgumentException e) {
                    p++;
                    discarded++;
                }
            }
            buf = Arrays.copyOfRange(buf, p, buf.length);
            return out;
        }
    }

    // ---- control requests (computer -> goggles) ---------------------------------------------------------------

    public static Packet heartbeat(int seq) {
        return new Packet(HEARTBEAT, PC_TYPE, PC_ID, GOGGLES, 0, false, 2, seq, hex("000020000000"));
    }

    public static Packet deviceInfo(int seq) {
        return new Packet(DEVICE_INFO, PC_TYPE, PC_ID, GOGGLES, 1, false, 2, seq, new byte[]{0});
    }

    public static Packet simMode(int seq) {
        return new Packet(SIM_MODE, PC_TYPE, PC_ID, GOGGLES, 0, false, 2, seq, hex("01010000"));
    }

    // ---- video ------------------------------------------------------------------------------------------------

    /** Splits H.264 access units into V1 video packets; chunk ids count up across frames. */
    public static final class VideoPacketizer {
        private long chunkId;

        public VideoPacketizer(long chunkId) { this.chunkId = chunkId & 0xFFFFFFFFL; }

        public interface Sequence { int next(); }

        /** One access unit (Annex-B, keyframes carrying SPS/PPS) as the bytes of its V1 packets, back to back. */
        public byte[] packetize(byte[] frame, Sequence seq, long timestampMs) {
            if (frame.length == 0) throw new IllegalArgumentException("Empty H.264 access unit");
            ByteArrayOutputStream out = new ByteArrayOutputStream(frame.length + frame.length / VIDEO_CHUNK * 45 + 64);
            boolean multi = frame.length > VIDEO_CHUNK;
            long ts = ((timestampMs + (1L << 31)) % (1L << 32)) - (1L << 31);   // signed 32-bit, sign-extended
            int n = 0;
            for (int offset = 0; offset < frame.length; offset += VIDEO_CHUNK, n++) {
                int len = Math.min(VIDEO_CHUNK, frame.length - offset);
                ByteBuffer h = ByteBuffer.allocate(VIDEO_HEADER_SIZE + len).order(ByteOrder.LITTLE_ENDIAN);
                h.put((byte) 0).put((byte) (multi ? 1 : 0)).put((byte) (offset + len == frame.length ? 1 : 0)).put((byte) 0);
                h.putInt((int) ((chunkId + n) & 0xFFFFFFFFL));
                h.putLong(ts);
                h.putInt(VIDEO_HEADER_SIZE);
                h.putInt(len);
                h.put((byte) (offset == 0 ? 1 : 0));
                h.position(VIDEO_HEADER_SIZE);
                h.put(frame, offset, len);
                byte[] pkt = new Packet(VIDEO, PC_TYPE, PC_ID, GOGGLES, 1, false, 0, seq.next(), h.array()).serialize();
                out.write(pkt, 0, pkt.length);
            }
            chunkId = (chunkId + n) & 0xFFFFFFFFL;
            return out.toByteArray();
        }
    }

    public static byte[] hex(String s) {
        byte[] b = new byte[s.length() / 2];
        for (int i = 0; i < b.length; i++) b[i] = (byte) Integer.parseInt(s.substring(2 * i, 2 * i + 2), 16);
        return b;
    }

    public static String toHex(byte[] b) {
        StringBuilder sb = new StringBuilder();
        for (byte x : b) sb.append(String.format("%02x", x & 0xFF));
        return sb.toString();
    }
}
