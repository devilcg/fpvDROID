// SPDX-License-Identifier: GPL-2.0-or-later
// Ported from AERORUSH goggles2-android-bridge (devilcg), re-released GPL-2.0-or-later for fpvDROID integration.
// Keeps every frame sent to the goggles at or under 56 000 bytes (encoded H.264).
// Goggles 2 showed frames up to 49 KB, but keyframes of about 65 KB froze it on Windows (goggles-bridge notes);
// shramko-goggles-link keeps this cap on by default. A frame over the cap is dropped whole and sending resumes at
// the next keyframe, inside the same session (a rebuilt session got simulator mode rejected, d6). Three drops
// within 10 s stop the stream: the encoder settings do not fit.
package com.fpvdroid.goggles.core;

public final class FrameGuard {
    public static final int MAX_FRAME_BYTES = 56_000;
    public static final int DROP_LIMIT = 3;
    public static final double DROP_WINDOW_S = 10.0;

    public enum Verdict { SEND, DROP_OVERSIZE, DROP_WAITING_FOR_KEYFRAME }

    public static final class TooManyDrops extends RuntimeException {
        private static final long serialVersionUID = 1L;
        TooManyDrops(String m) { super(m); }
    }

    private final int limit;
    private boolean resync;
    private final double[] drops = new double[DROP_LIMIT];
    private int dropCount;
    public long dropped, skipped, largest;

    public FrameGuard() { this(MAX_FRAME_BYTES); }
    public FrameGuard(int limit) { this.limit = limit; }

    public boolean waitingForKeyframe() { return resync; }

    /** What to do with one encoded access unit at monotonic time {@code now} (seconds). */
    public Verdict check(byte[] frame, double now) {
        boolean key = AnnexB.isIdr(frame);
        if (resync && !key) {
            skipped++;
            return Verdict.DROP_WAITING_FOR_KEYFRAME;   // later frames reference the dropped one; not sent, so not counted
        }
        if (frame.length > limit) {
            dropped++;
            resync = true;
            // keep the times of the drops within the window
            int k = 0;
            for (int i = 0; i < dropCount; i++) if (now - drops[i] < DROP_WINDOW_S) drops[k++] = drops[i];
            dropCount = k;
            if (dropCount < DROP_LIMIT) drops[dropCount++] = now;
            if (dropCount >= DROP_LIMIT)
                throw new TooManyDrops(String.format("%d frames over %d bytes within %.0f s: lower the bitrate",
                        dropCount, limit, DROP_WINDOW_S));
            return Verdict.DROP_OVERSIZE;
        }
        resync = false;
        largest = Math.max(largest, frame.length);
        return Verdict.SEND;
    }
}
