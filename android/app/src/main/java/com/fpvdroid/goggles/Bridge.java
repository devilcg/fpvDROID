// SPDX-License-Identifier: GPL-2.0-or-later
// Ported from AERORUSH goggles2-android-bridge (devilcg), re-released GPL-2.0-or-later for fpvDROID integration.
// Runs one session with the goggles: handshake (heartbeat -> identity -> simulator mode), then H.264 frames from
// the encoder, each checked by the 56 KB frame guard, as DUML V1 video packets. Heartbeats go on during video.
// Follows goggles-bridge's engine loop (GPL-3.0).
package com.fpvdroid.goggles;

import android.os.SystemClock;
import com.fpvdroid.goggles.core.AnnexB;
import com.fpvdroid.goggles.core.ControlSession;
import com.fpvdroid.goggles.core.Duml;
import com.fpvdroid.goggles.core.FrameGuard;
import java.util.Arrays;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.TimeUnit;

final class Bridge implements VideoEncoder.Sink {
    interface Listener {
        void status(String line);          // a line for the log
        void connected(String goggles);    // simulator mode on: the goggles' model and build
        void metrics(Metrics m);           // every 2 s while sending
        void stopped(String why);
    }

    /** Numbers for the screen, every 2 s. */
    static final class Metrics {
        final int step, steps, width, height;
        final double fps, mbps, slowestWriteMs;
        double pipelineMs = Double.NaN;      // picture drawn on the phone -> written to the goggles' USB (average)
        final long largestKeyKb, largestPKb, keyframes, dropped, behind;
        Metrics(int step, int steps, int width, int height, double fps, double mbps, long largestKeyKb, long largestPKb,
                long keyframes, long dropped, long behind, double slowestWriteMs) {
            this.step = step; this.steps = steps; this.width = width; this.height = height;
            this.fps = fps; this.mbps = mbps; this.largestKeyKb = largestKeyKb; this.largestPKb = largestPKb;
            this.keyframes = keyframes; this.dropped = dropped; this.behind = behind; this.slowestWriteMs = slowestWriteMs;
        }
    }

    private final GogglesLink link;
    private final Listener ui;
    private final int fps, width, height;
    private double restartAt;           // > 0: start the encoder again at this time (picture source lost)
    /** Encoder settings tried in order when a frame comes out over the cap: bitrate (bps), lowest QP of every frame.
     *  Galaxy Z Fold4 (c2.qti.avc.encoder): 8 Mbps / no floor gave keyframes of 58-68 KB; a keyframe-only floor
     *  still let P-frames reach 53-60 KB at 3 Mbps. */
    static final int[][] LADDER = {{6_000_000, 30}, {5_000_000, 34}, {4_000_000, 38}, {3_000_000, 42},
            {2_500_000, 46}, {2_000_000, 50}};
    private int step;
    private final BlockingQueue<byte[]> incoming = new ArrayBlockingQueue<>(256);
    private final BlockingQueue<byte[]> frames = new ArrayBlockingQueue<>(4);
    private final java.util.Map<byte[], Long> drawnAt = java.util.Collections.synchronizedMap(new java.util.IdentityHashMap<>());
    private double pipeSum;
    private int pipeN;
    private volatile byte[] config;
    private volatile boolean running;
    private volatile Exception encoderError;
    private volatile boolean behind;        // frames were lost to a full queue: wait for a keyframe
    private long behindCount;
    private Thread loop, reader;
    private volatile VideoEncoder encoder;
    private final java.util.function.Supplier<VideoEncoder.Source> sources;

    /** {@code sources} makes a fresh picture source each time the encoder (re)starts. */
    /** {@code firstStep}: where on the ladder to begin (a camera picture needs a lower step than the test picture). */
    Bridge(GogglesLink link, int width, int height, int fps, int firstStep, java.util.function.Supplier<VideoEncoder.Source> sources, Listener ui) {
        this.step = Math.max(0, Math.min(firstStep, LADDER.length - 1));
        this.link = link;
        this.sources = sources;
        this.fps = fps;
        this.width = width;
        this.height = height;
        this.ui = ui;
    }

    private void startEncoder() throws Exception {
        int bitrate = LADDER[step][0], qp = LADDER[step][1];
        config = null;
        frames.clear();
        behind = false;
        encoder = new VideoEncoder(width, height, fps, bitrate, qp, sources.get(), this);
        encoder.start();
        ui.status(String.format("Encoder step %d/%d, %s, %s: %dx%d, %d fps, %.1f Mbps, QP >= %d, keyframe every 1 s, cap %d bytes a frame.",
                step + 1, LADDER.length, encoder.sourceName(), encoder.encoderName(), width, height, encoder.fps(), bitrate / 1e6, qp,
                FrameGuard.MAX_FRAME_BYTES));
    }

    void start() {
        running = true;
        reader = new Thread(this::readUsb, "usb-in");
        loop = new Thread(this::run, "bridge");
        reader.start();
        loop.start();
    }

    void stop() {
        running = false;
        if (loop != null) loop.interrupt();
    }

    private static double now() { return SystemClock.elapsedRealtimeNanos() / 1e9; }

    private void readUsb() {
        byte[] buf = new byte[4096];
        while (running) {
            int n = link.read(buf);
            if (n > 0) incoming.offer(Arrays.copyOf(buf, n));
        }
    }

    private void send(Duml.Packet p) throws Exception { link.write(p.serialize()); }

    private void run() {
        ControlSession session = new ControlSession(0);
        Duml.Stream decoder = new Duml.Stream();
        Duml.VideoPacketizer packetizer = new Duml.VideoPacketizer(0);
        FrameGuard guard = new FrameGuard();
        long largestKey = 0, largestP = 0;
        String why = "Stopped.";
        long sent = 0, bytes = 0, keyframes = 0;
        double lastStats = now(), sendMsMax = 0;
        long lastSent = 0;
        try {
            ui.status("Handshake: heartbeat -> identity -> simulator mode. Open More > DJI Virtual Flight on the goggles.");
            while (running) {
                byte[] in;
                while ((in = incoming.poll()) != null)
                    for (Duml.Packet r : decoder.feed(in, in.length))
                        for (Duml.Packet p : session.receive(r, now())) send(p);
                for (Duml.Packet p : session.poll(now())) send(p);
                if (session.state() == ControlSession.State.READY && encoder == null) {
                    ui.status("Goggles answered: " + session.model() + " (" + session.identity() + "). Virtual Flight mode on.");
                    ui.connected(String.valueOf(session.model()));
                    startEncoder();
                }
                Exception err = encoderError;
                if (err instanceof VideoEncoder.SourceLost) {
                    // keep the goggles session (a new one is refused, d6): heartbeats go on, picture comes back later
                    encoderError = null;
                    encoder.stop();
                    restartAt = now() + 1;
                    ui.status(err.getMessage() + " Goggles session kept; trying the picture again every second.");
                } else if (err != null) throw err;
                if (restartAt > 0 && now() >= restartAt) {
                    try {
                        startEncoder();
                        restartAt = 0;
                    } catch (Exception e) {
                        encoder.stop();
                        restartAt = now() + 1;
                    }
                }
                if (restartAt > 0) {
                    Thread.sleep(2);
                    continue;
                }
                if (session.state() != ControlSession.State.READY) {
                    Thread.sleep(2);
                    continue;
                }
                byte[] au = frames.poll(2, TimeUnit.MILLISECONDS);
                if (au == null) continue;
                if (behind) {
                    if (!AnnexB.isIdr(au)) continue;           // later frames reference the lost ones
                    behind = false;
                }
                Long drawnUs = drawnAt.remove(au);
                au = AnnexB.withConfig(au, config);
                FrameGuard.Verdict v = guard.check(au, now());
                if (v == FrameGuard.Verdict.DROP_OVERSIZE) {
                    ui.status("A " + (AnnexB.isIdr(au) ? "keyframe" : "P-frame") + " of " + au.length
                            + " bytes was over the " + FrameGuard.MAX_FRAME_BYTES
                            + "-byte limit: not sent, sending goes on from the next keyframe.");
                    if (step + 1 < LADDER.length) {        // smaller keyframes: restart the encoder one step down
                        step++;
                        encoder.stop();
                        guard = new FrameGuard();
                        startEncoder();
                    }   // on the last step: wait for the encoder's own keyframe (a forced one came out big again)
                    continue;
                }
                if (v != FrameGuard.Verdict.SEND) continue;
                if (AnnexB.isIdr(au)) {
                    keyframes++;
                    largestKey = Math.max(largestKey, au.length);
                } else {
                    largestP = Math.max(largestP, au.length);
                }
                double t0 = now();
                byte[] wire = packetizer.packetize(au, session::reserveSequence, System.currentTimeMillis());
                link.write(wire);
                sendMsMax = Math.max(sendMsMax, (now() - t0) * 1000);
                if (drawnUs != null) {
                    double ms = (System.nanoTime() / 1000 - drawnUs) / 1000.0;
                    if (ms > 0 && ms < 1000) { pipeSum += ms; pipeN++; }
                }
                sent++;
                bytes += wire.length;
                if (now() - lastStats >= 2) {
                    double dt = now() - lastStats;
                    Metrics m = new Metrics(step + 1, LADDER.length, width, height, (sent - lastSent) / dt,
                            bytes * 8 / dt / 1e6, largestKey / 1000, largestP / 1000, keyframes,
                            guard.dropped, behindCount, sendMsMax);
                    if (pipeN > 0) m.pipelineMs = pipeSum / pipeN;
                    pipeSum = 0;
                    pipeN = 0;
                    ui.metrics(m);
                    lastStats = now();
                    lastSent = sent;
                    bytes = 0;
                    sendMsMax = 0;
                }
            }
        } catch (InterruptedException e) {
            why = "Stopped.";
        } catch (ControlSession.SessionError e) {
            why = e.getMessage() + (e.retry ? " (start again to retry)" : "");
        } catch (FrameGuard.TooManyDrops e) {
            why = e.getMessage();
        } catch (Exception e) {
            why = e.getClass().getSimpleName() + ": " + e.getMessage();
        } finally {
            running = false;
            if (encoder != null) encoder.stop();
            link.close();
            ui.stopped(why);
        }
    }

    // ---- VideoEncoder.Sink (encoder output thread) ----

    @Override public void onConfig(byte[] spsPps) {
        config = spsPps;
    }

    @Override public void onFrame(byte[] au, boolean keyframe, long encodedAtMs, long drawnAtUs) {
        if (drawnAt.size() > 16) drawnAt.clear();
        drawnAt.put(au, drawnAtUs);
        if (!frames.offer(au)) {           // the USB side fell behind: drop the queue, go on from a keyframe
            frames.clear();
            behind = true;
            behindCount++;
            VideoEncoder e = encoder;
            if (e != null) e.requestKeyframe();
            if (AnnexB.isIdr(au)) frames.offer(au);
        }
    }

    @Override public void onError(Exception e) { encoderError = e; }
}
