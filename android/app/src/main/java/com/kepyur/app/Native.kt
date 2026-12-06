package com.kepyur.app

import android.view.Surface

/** The native radio (native/jni/kepyur_jni.cpp). */
object Native {
    init { System.loadLibrary("kepyur") }

    @JvmStatic external fun init(logPath: String)
    /** USB 2 -> 3 switch on this fd: "requested" means the adapter is re-enumerating now. */
    @JvmStatic external fun usb3Switch(fd: Int): String
    /** Blocking (~5 s). Returns "" on success, else a message. */
    @JvmStatic external fun open(fd: Int): String
    @JvmStatic external fun close()
    @JvmStatic external fun superspeed(): Boolean
    const val ANALOG = 0   // kind
    const val HDZERO = 1
    const val DIV_ONE = 0      // setDiversity (kp::Diversity's order)
    const val DIV_COMBINE = 1
    const val DIV_BEST = 2
    const val SCAN_ANALOG = 1  // systems, a bit each
    const val SCAN_HDZERO = 2
    const val SCAN_BOTH = 3
    /** Scan for [systems] into the one list of pilots (status "pilots", each with its "kind"), then watch: the pilot at
     *  [preferHz] / [preferKind] if listed (0: what is being watched), else the best of this scan, else [preferHz]
     *  anyway, else idle. A watched channel a whole scan of its system no longer sees is dropped from the list and
     *  not watched again (radio.h scan). */
    @JvmStatic external fun scan(systems: Int, preferHz: Double, preferKind: Int)
    /** End a scan now: watch what it has found so far, else idle. Does nothing outside a scan. */
    @JvmStatic external fun stopScan()
    /** Tune to [hz] and decode it as [kind], whether or not a scan found anything there. */
    @JvmStatic external fun watch(hz: Double, kind: Int)
    /** The standard 5.8 GHz channels as JSON, [{"name":"R1","mhz":5658}, ...]: for tuning to one by name. */
    @JvmStatic external fun channels(): String
    @JvmStatic external fun streamTest(rateSel: Int, seconds: Double)
    /** Debug, analog: the rate watch uses (2 = 20 MS/s, 1 = 40 MS/s), from the next watch on. */
    @JvmStatic external fun setWatchRate(rateSel: Int)
    /** Gain from the next tune on: 999 = each system's own way (the default: analog the chip's AGC, HDZero following
     *  the signal); 0..49 = fixed, dB; < 0 = the chip's AGC for both. */
    @JvmStatic external fun setGain(db: Double)
    /** Analog: NTSC chroma comb (fewer rainbows on OSD text, ~60 % more decode CPU), from the next watch on. */
    @JvmStatic external fun setComb(on: Boolean)
    /** The adapter's two antennas, from the next watch on. DIV_COMBINE: both combined (through fades, more CPU).
     *  DIV_BEST: the better one at a time (about one antenna's CPU; the status says which: "ant_active").
     *  DIV_ONE: antenna A (debug). */
    @JvmStatic external fun setDiversity(mode: Int)
    @JvmStatic external fun setHdzFormat(format: Int)
    /** Debug, HDZero: the front-end thread kept on the fastest core: 1 always, 0 never, -1 when one core is the fastest (the default). */
    @JvmStatic external fun setPin(mode: Int)
    /** Debug: save the next [seconds] of watched IQ as [prefix].cs16 + .json (two antennas: + [prefix]-b.cs16). */
    @JvmStatic external fun record(seconds: Double, prefix: String)
    /** The watched HDZero VTX's OSD into [out] (2 + 53 * 20 shorts): columns, rows, then row by row the character code,
     *  + 256 for the second font page, 0 = empty. Returns a number that changes whenever the screen does. */
    @JvmStatic external fun osd(out: ShortArray): Int
    /** JSON. "watch" (while watching) has the same keys for both systems: kind, mhz, name, locked, fps, bars,
     *  antennas, latency_ms, load, dropped, usb. The rest is each system's own detail (native/radio/radio.h). */
    @JvmStatic external fun status(): String
    /** front: draw straight into the display's buffer where the phone can (no compositor queue, some tearing). */
    @JvmStatic external fun setSurface(surface: Surface?, front: Boolean)
    /** Settings' Low latency: the picture in strips where the front buffer is drawn into (the default), or whole. */
    @JvmStatic external fun setStrips(on: Boolean)
    /** The surface given is a Quest layer: it takes strips too, each posted as it comes (HDZero's larger ones). */
    @JvmStatic external fun setLayerStrips(on: Boolean)
    /** The display's refresh rate now (the latency's "screen" stage). */
    @JvmStatic external fun setRefresh(hz: Float)
    /** The refresh to ask for now, of `rates`, for the video's measured fps (quest::refresh_for, quest::RefreshHold:
     *  once, a change after 3 s); 0: nothing to ask. */
    @JvmStatic external fun refreshFor(rates: FloatArray, fps: Int): Float
    @JvmStatic external fun log(msg: String)
}
