// SPDX-License-Identifier: GPL-2.0-or-later
// Ported from AERORUSH goggles2-android-bridge (devilcg), re-released GPL-2.0-or-later for fpvDROID integration.
// Small helpers for H.264 Annex-B access units (start code 00 00 01 or 00 00 00 01).
package com.fpvdroid.goggles.core;

public final class AnnexB {
    private AnnexB() {}

    public static final int NAL_SLICE = 1, NAL_IDR = 5, NAL_SEI = 6, NAL_SPS = 7, NAL_PPS = 8, NAL_AUD = 9;

    /** True when the access unit holds an IDR slice (NAL type 5). */
    public static boolean isIdr(byte[] au) { return has(au, NAL_IDR); }

    public static boolean has(byte[] au, int type) {
        for (int i = 0; i + 3 < au.length; i++) {
            if (au[i] == 0 && au[i + 1] == 0 && au[i + 2] == 1 && (au[i + 3] & 0x1F) == type) return true;
        }
        return false;
    }

    /** The NAL units of {@code data}, each with a 4-byte start code (for csd-0 = SPS, csd-1 = PPS of an MP4). */
    public static byte[][] split(byte[] data) {
        java.util.List<int[]> starts = new java.util.ArrayList<>();   // {start code index, payload index}
        for (int i = 0; i + 2 < data.length; i++)
            if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) { starts.add(new int[]{i > 0 && data[i - 1] == 0 ? i - 1 : i, i + 3}); i += 2; }
        byte[][] out = new byte[starts.size()][];
        for (int k = 0; k < starts.size(); k++) {
            int from = starts.get(k)[1], to = k + 1 < starts.size() ? starts.get(k + 1)[0] : data.length;
            byte[] n = new byte[4 + to - from];
            n[3] = 1;
            System.arraycopy(data, from, n, 4, to - from);
            out[k] = n;
        }
        return out;
    }

    /** A keyframe with the codec configuration (SPS + PPS) in front, as the goggles' decoder needs it; other
     *  access units, and keyframes that already carry an SPS, come back unchanged. */
    public static byte[] withConfig(byte[] au, byte[] config) {
        if (config == null || config.length == 0 || !isIdr(au) || has(au, NAL_SPS)) return au;
        byte[] out = new byte[config.length + au.length];
        System.arraycopy(config, 0, out, 0, config.length);
        System.arraycopy(au, 0, out, config.length, au.length);
        return out;
    }
}
