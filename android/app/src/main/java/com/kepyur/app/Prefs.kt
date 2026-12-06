package com.kepyur.app

import android.content.Context

/** Diversity as stored (anything unknown: combine), or before it was ever stored what v0.0.1's switch
 *  ("antennas2") meant: on = combine, off (then antenna A alone) = best. */
fun diversityFrom(stored: String?, antennas2: Boolean?): String = when {
    stored == "best" || (stored == null && antennas2 == false) -> "best"
    else -> "combine"
}

class Prefs(ctx: Context) {
    private val p = ctx.getSharedPreferences("settings", Context.MODE_PRIVATE)

    var comb: Boolean
        get() = p.getBoolean("comb", false)
        set(v) = p.edit().putBoolean("comb", v).apply()
    /** hdz::Format in native order. */
    var hdzFormat: Int
        get() = p.getInt("hdz_format", 0).let { if (it in 0..4) it else 0 }
        set(v) = p.edit().putInt("hdz_format", v).apply()

    /** Low latency: the picture in strips as it is decoded, where the phone draws straight to the screen */
    var strips: Boolean
        get() = p.getBoolean("strips", true)
        set(v) = p.edit().putBoolean("strips", v).apply()
    /** "combine" | "best": what a watch does with the adapter's two antennas */
    var diversity: String
        get() = diversityFrom(p.getString("diversity", null), if (p.contains("antennas2")) p.getBoolean("antennas2", true) else null)
        set(v) = p.edit().putString("diversity", v).apply()
    var readout: Boolean
        get() = p.getBoolean("readout", true)
        set(v) = p.edit().putBoolean("readout", v).apply()
    /** "left" | "right" | "top" | "bottom" */
    var readoutPos: String
        get() = p.getString("readout_pos", "left") ?: "left"
        set(v) = p.edit().putString("readout_pos", v).apply()

    // Quest view (the quest build only)
    var passthrough: Boolean
        get() = p.getBoolean("passthrough", false)
        set(v) = p.edit().putBoolean("passthrough", v).apply()
    /** The picture's width in the view, degrees (sizeAt) */
    var pictureDeg: Int
        get() = p.getInt("picture_deg", 40)
        set(v) = p.edit().putInt("picture_deg", v).apply()
    var distanceCm: Int
        get() = p.getInt("distance_cm", 100)
        set(v) = p.edit().putInt("distance_cm", v).apply()

    val last: Tuned?
        get() = if (p.contains("last_hz")) Tuned(p.getLong("last_hz", 0).toDouble(), p.getInt("last_kind", 0)) else null
    val recent: List<Tuned> get() = decodeRecent(p.getString("recent", "") ?: "")

    fun remember(t: Tuned) {
        p.edit().putString("recent", encodeRecent(pushRecent(recent, t)))
            .putLong("last_hz", t.hz.toLong()).putInt("last_kind", t.kind).apply()
    }
}
