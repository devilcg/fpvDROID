// SPDX-License-Identifier: GPL-2.0-or-later
// Ported from AERORUSH goggles2-android-bridge (devilcg), re-released GPL-2.0-or-later for fpvDROID integration.
// The goggles control handshake, independent of the USB transport.
// Ported from goggles-bridge session.py (GPL-3.0): heartbeat -> identity (00/ff) -> simulator mode (0b/1a) -> ready.
package com.fpvdroid.goggles.core;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

public final class ControlSession {
    /** Identity codes that have shown video through the PC route. */
    public static final Map<String, String> MODELS = new LinkedHashMap<>();
    static {
        MODELS.put("ZV900", "DJI Goggles 2");
        MODELS.put("ZV901", "DJI Goggles Integra");
    }
    public static final String SIMULATOR_SILENT = "The goggles answered but ignored simulator mode. "
            + "Open More > DJI Virtual Flight on the goggles.";
    static final double HEARTBEAT_SECONDS = 0.5, RETRY_SECONDS = 0.5, HANDSHAKE_SECONDS = 4.0;

    public enum State { NEW, HEARTBEAT, IDENTITY, SIMULATOR, READY, FAILED }

    /** The session cannot go on. {@code retry} = true when a new session after a reconnect may work. */
    public static final class SessionError extends RuntimeException {
        private static final long serialVersionUID = 1L;
        public final boolean retry;
        SessionError(String m, boolean retry) { super(m); this.retry = retry; }
    }

    private static final class Pending {
        final Duml.Packet packet;
        double sentAt;
        int attempts = 1;
        Pending(Duml.Packet p, double t) { packet = p; sentAt = t; }
    }

    private int sequence;
    private State state = State.NEW;
    private String identity, model;
    private final Map<Integer, Pending> pending = new LinkedHashMap<>();
    private Double startedAt;
    private Integer unansweredHeartbeats;          // null until the goggles answer a heartbeat
    private double nextHeartbeat;

    public ControlSession(int sequence) { this.sequence = sequence & 0xFFFF; }

    public State state() { return state; }
    public String identity() { return identity; }
    public String model() { return model; }

    /** The next sequence number, shared with video, never one a request still waits on. */
    public int reserveSequence() {
        if (state == State.FAILED) throw new SessionError("Session has failed; create a new one after reconnect", false);
        for (int i = 0; i < 65536; i++) {
            int s = sequence;
            sequence = (sequence + 1) & 0xFFFF;
            if (!pending.containsKey(s)) return s;
        }
        throw new SessionError("Sequence space exhausted", false);
    }

    private Duml.Packet newRequest(int kind, double now) {
        int seq = reserveSequence();
        Duml.Packet p = kind == Duml.HEARTBEAT ? Duml.heartbeat(seq)
                : kind == Duml.DEVICE_INFO ? Duml.deviceInfo(seq) : Duml.simMode(seq);
        pending.put(seq, new Pending(p, now));
        return p;
    }

    private SessionError fail(String m, boolean retry) {
        state = State.FAILED;
        pending.clear();
        return new SessionError(m, retry);
    }

    /** Requests due at monotonic time {@code now} (seconds). */
    public List<Duml.Packet> poll(double now) {
        if (state == State.FAILED) throw new SessionError("Session has failed; create a new one after reconnect", false);
        if (startedAt == null) {
            startedAt = now;
            nextHeartbeat = now;
            state = State.HEARTBEAT;
        }
        if (state != State.READY && now - startedAt >= HANDSHAKE_SECONDS) throw fail("Control handshake timed out", true);
        List<Duml.Packet> out = new ArrayList<>();
        for (Map.Entry<Integer, Pending> e : new ArrayList<>(pending.entrySet())) {
            Pending it = e.getValue();
            if (now - it.sentAt < RETRY_SECONDS) continue;
            if (it.packet.command == Duml.HEARTBEAT) {
                pending.remove(e.getKey());               // the next heartbeat replaces it
                if (unansweredHeartbeats != null && ++unansweredHeartbeats >= 3)
                    throw fail("Three consecutive heartbeats got no reply", true);
            } else if (it.attempts >= 3) {
                if (it.packet.command == Duml.SIM_MODE) throw fail(SIMULATOR_SILENT, true);
                throw fail("Control request received no response after three attempts", true);
            } else {
                it.attempts++;
                it.sentAt = now;
                out.add(it.packet);
            }
        }
        if (now >= nextHeartbeat) {
            out.add(newRequest(Duml.HEARTBEAT, now));
            nextHeartbeat = now + HEARTBEAT_SECONDS;
        }
        return out;
    }

    /** Accepts a CRC-checked packet from the goggles; returns the next handshake request, if any. */
    public List<Duml.Packet> receive(Duml.Packet reply, double now) {
        List<Duml.Packet> out = new ArrayList<>();
        if (state == State.FAILED) return out;
        Pending p = pending.get(reply.sequence);
        if (p == null || !reply.isResponse) return out;
        Duml.Packet req = p.packet;
        if (reply.command != req.command || reply.senderType != req.receiverType || reply.senderId != req.receiverId
                || reply.receiverType != req.senderType || reply.receiverId != req.senderId) return out;
        pending.remove(reply.sequence);
        if (reply.payload.length == 0 || reply.payload[0] != 0) {
            // live on Goggles 2 fw 01.11: simulator mode asked again after a dropped session got d6 here
            throw fail(String.format("Goggles rejected %02x/%02x: %s", req.commandSet(), req.commandId(),
                    Duml.toHex(reply.payload)), false);
        }
        if (reply.command == Duml.HEARTBEAT) {
            unansweredHeartbeats = 0;
            if (state == State.HEARTBEAT) {
                state = State.IDENTITY;
                out.add(newRequest(Duml.DEVICE_INFO, now));
            }
        } else if (reply.command == Duml.DEVICE_INFO && state == State.IDENTITY) {
            int end = reply.payload.length;
            while (end > 1 && reply.payload[end - 1] == 0) end--;
            identity = new String(reply.payload, 1, end - 1, StandardCharsets.US_ASCII);
            for (Map.Entry<String, String> m : MODELS.entrySet())
                if (identity.toUpperCase().startsWith("E3T " + m.getKey())) model = m.getValue();
            if (model == null) throw fail("Unsupported goggles (" + identity + "). Supported: DJI Goggles 2, DJI Goggles Integra", false);
            state = State.SIMULATOR;
            out.add(newRequest(Duml.SIM_MODE, now));
        } else if (reply.command == Duml.SIM_MODE && state == State.SIMULATOR) {
            state = State.READY;
        }
        return out;
    }
}
