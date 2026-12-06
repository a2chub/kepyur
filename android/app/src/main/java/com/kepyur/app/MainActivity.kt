package com.kepyur.app

import android.annotation.SuppressLint
import android.app.Activity
import android.app.AlertDialog
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.graphics.Color
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.view.Gravity
import android.view.MotionEvent
import android.view.SurfaceHolder
import android.view.SurfaceView
import android.util.TypedValue
import android.view.View
import android.view.WindowInsets
import android.view.WindowInsetsController
import android.view.WindowManager
import android.view.animation.AccelerateInterpolator
import android.view.animation.DecelerateInterpolator
import android.widget.FrameLayout
import android.widget.TextView
import android.widget.Toast
import org.json.JSONObject
import java.util.concurrent.Executors
import kotlin.math.abs

/**
 * kepyur: one screen. The 4:3 video fills it; over it, signal edges, static, a status pill and the readout.
 * Start-up and errors show a status card, then the last channel watched comes back by itself. The channel panel
 * docks on the right: held open while nothing is watched (Last used, Scan, Tune manually, Settings), and it slides
 * away on a pick. A tap on the picture shows or hides
 * Tune / Stats / Settings; a swipe in from the right edge brings the panel back. Unplugging while watching
 * keeps the video view (last frame, red edges, "Adapter unplugged"); a replug returns to the last channel.
 *
 * Test mode (for the first hardware check):  adb shell am start -n com.kepyur.app/.MainActivity --es mode usbtest
 */
open class MainActivity : Activity() {
    private val tag = "kepyur"
    private val ui = Handler(Looper.getMainLooper())
    private val worker = Executors.newSingleThreadExecutor()
    private lateinit var usb: UsbManager

    internal var state = AppState.NO_ADAPTER
    private var errorTitle = ""
    private var errorDetail = ""
    private var errorBody = ""
    private var device: UsbDevice? = null
    private var conn: UsbDeviceConnection? = null
    private var expectReenumerate = false
    private var mode = "normal"
    private val testPlan = ArrayDeque<Pair<Int, Double>>()
    private var testRunning = false
    private val testResults = mutableListOf<String>()

    // views
    internal lateinit var root: FrameLayout
    private lateinit var videoFrame: AspectFrame
    private lateinit var pictureLayer: FrameLayout   // one layer so the channel panel can slide the picture and its overlays together
    private lateinit var readout: Readout
    private lateinit var stats: TextView
    private lateinit var controls: Controls
    internal var statsOn = false   // not saved
    private lateinit var stripes: EdgeStripes
    private lateinit var staticView: StaticView
    private lateinit var chrome: VideoChrome
    private val tracker = SignalTracker()
    private var lastWatchKey = ""
    private var placement = Placement.LEFT_STACK
    internal lateinit var card: StatusCard
    internal lateinit var panel: ChannelPanel   // the Quest swaps in its window's
    internal var panelHeld = false   // the panel is the start screen (nothing watched): it can't be closed
    internal var panelShown = false
    private var started = false
    private var flying = false   // watching, until the user leaves the video or the activity stops
    private var lastJson = "{}"  // the last status, replayed while unplugged (the radio is closed)
    private val unplugged get() = flying && state == AppState.NO_ADAPTER
    internal val channels by lazy { parseChannels(Native.channels()) }
    private val decel = DecelerateInterpolator()
    private val accel = AccelerateInterpolator()
    private var watchingHz = 0.0
    private var watchingKind = Native.ANALOG
    private lateinit var osd: OsdView

    private val permAction = "com.kepyur.app.USB_PERMISSION"

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        usb = getSystemService(USB_SERVICE) as UsbManager
        mode = intent?.getStringExtra("mode") ?: "normal"
        Native.init(getExternalFilesDir(null)!!.absolutePath + "/kepyur.log")
        Native.setComb(prefs.comb)  // the native Radio lives for the whole process
        Native.setStrips(prefs.strips)
        Native.setHdzFormat(prefs.hdzFormat)
        Native.setDiversity(diversityMode())
        Native.log("start, mode=$mode, ${Build.MANUFACTURER} ${Build.MODEL} Android ${Build.VERSION.RELEASE}")
        buildUi()
        val f = IntentFilter().apply {
            addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED)
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
        }
        if (Build.VERSION.SDK_INT >= 33) {
            registerReceiver(usbReceiver, f, RECEIVER_EXPORTED)
            registerReceiver(permReceiver, IntentFilter(permAction), RECEIVER_NOT_EXPORTED)
        } else {
            registerReceiver(usbReceiver, f)
            registerReceiver(permReceiver, IntentFilter(permAction))
        }
        ui.post(poll)
        ui.post(osdPoll)
        connect()
        intent?.let { debugExtras(it) }
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        intent.getStringExtra("mode")?.let { mode = it }
        if (intent.action == UsbManager.ACTION_USB_DEVICE_ATTACHED) connect()
        debugExtras(intent)
    }

    /** adb shell am start -n com.kepyur.app/.MainActivity --ei watchrate 1|2 --ef gain 30 --ez comb true --ei antennas 1|2 --es diversity combine|best --ef record 3
     *  --es scan analog|hdz|both          scan for those systems
     *  --ef watch 5769 --es kind analog|hdz   tune there and decode it as that system (default analog), found or not
     *  --ei pin 1|0|-1                    HDZero: Native.setPin
     *  --ez front false|true              the picture through the compositor's queue, or the front buffer (default)
     *  --ez strips false|true             on the front buffer or a Quest layer: each field or frame whole, or in strips (until the
     *                                     setting, Video > Low latency, is next changed or the app restarted)
     *  (gain 999: each system's own way again, the default; < 0: the chip's AGC) */
    private fun debugExtras(i: Intent) {
        if (i.hasExtra("front")) {
            front = i.getBooleanExtra("front", true)
            videoView?.holder?.surface?.takeIf { it.isValid }?.let { Native.setSurface(it, front) }
            Native.log("debug: front buffer $front")
        }
        if (i.hasExtra("strips")) {
            Native.setStrips(i.getBooleanExtra("strips", true))
            Native.log("debug: strips ${i.getBooleanExtra("strips", true)}")
        }
        if (i.hasExtra("pin")) {
            Native.setPin(i.getIntExtra("pin", -1))
            Native.log("debug: pin ${i.getIntExtra("pin", -1)}")
        }
        if (i.hasExtra("scan") && state == AppState.RUNNING) {
            Native.log("debug: scan ${i.getStringExtra("scan")}")
            scanFor(when (i.getStringExtra("scan")) { "analog" -> 1; "hdz" -> 2; else -> 0 })
        }
        if (i.hasExtra("watch") && state == AppState.RUNNING) {
            watchingHz = i.getFloatExtra("watch", 5769f) * 1e6
            watchingKind = if (i.getStringExtra("kind") == "hdz") Native.HDZERO else Native.ANALOG
            Native.log("debug: watch ${watchingHz / 1e6} MHz as ${i.getStringExtra("kind") ?: "analog"}")
            watch(watchingHz, watchingKind)
        }
        if (i.hasExtra("gain")) {
            val g = i.getFloatExtra("gain", -1f).toDouble()
            Native.setGain(g)
            Native.log("debug: gain ${if (g < 0) "AGC" else if (g >= 999) "auto" else "$g dB"}")
            if (watchingHz > 0 && state == AppState.RUNNING && !i.hasExtra("watchrate")) watch(watchingHz, watchingKind)
        }
        if (i.hasExtra("comb")) {
            val on = i.getBooleanExtra("comb", false)
            Native.setComb(on)
            Native.log("debug: comb ${if (on) "on" else "off"}")
            if (watchingHz > 0 && state == AppState.RUNNING && !i.hasExtra("watchrate")) watch(watchingHz, watchingKind)
        }
        if (i.hasExtra("antennas") || i.hasExtra("diversity")) {  // (neither is stored: the setting is back at the next start)
            val mode = when {
                i.getStringExtra("diversity") == "best" -> Native.DIV_BEST
                i.getStringExtra("diversity") == "combine" || i.getIntExtra("antennas", 1) == 2 -> Native.DIV_COMBINE
                else -> Native.DIV_ONE
            }
            Native.setDiversity(mode)
            Native.log("debug: diversity $mode")
            if (watchingHz > 0 && state == AppState.RUNNING && !i.hasExtra("watchrate")) watch(watchingHz, watchingKind)
        }
        if (i.hasExtra("watchrate")) {
            val r = i.getIntExtra("watchrate", 2)
            Native.setWatchRate(r)
            Native.log("debug: watch rate_sel $r")
            if (watchingHz > 0 && state == AppState.RUNNING) watch(watchingHz, watchingKind)
        }
        if (i.hasExtra("record")) {
            val secs = i.getFloatExtra("record", 3f).toDouble()
            val name = "rec-" + java.text.SimpleDateFormat("HHmmss", java.util.Locale.US).format(java.util.Date())
            Native.record(secs, getExternalFilesDir(null)!!.absolutePath + "/" + name)
        }
    }

    override fun onResume() {
        super.onResume()
        hideSystemBars()
    }

    override fun onStart() {
        super.onStart()
        started = true
    }

    override fun onStop() {
        started = false   // the poll keeps running while stopped; `started` stops it setting flying again
        flying = false
        super.onStop()
    }

    override fun onDestroy() {
        ui.removeCallbacksAndMessages(null)
        unregisterReceiver(usbReceiver)
        unregisterReceiver(permReceiver)
        worker.execute { Native.close() }
        conn?.close()
        super.onDestroy()
    }

    // ---------------------------------------------------------------------------------------- USB
    private fun ours(d: UsbDevice) = // T4U v3, T3U, T3U Plus; Realtek's own 8812BU id
        (d.vendorId == 0x2357 && d.productId in setOf(0x0115, 0x012d, 0x0138)) ||
            (d.vendorId == 0x0bda && d.productId == 0xb812)

    internal fun connect() {
        if (state == AppState.OPENING || state == AppState.RUNNING) return
        val d = usb.deviceList.values.firstOrNull { ours(it) }
        if (d == null) {
            setState(if (expectReenumerate) AppState.SWITCHING else AppState.NO_ADAPTER)
            return
        }
        device = d
        if (!usb.hasPermission(d)) {
            setState(AppState.PERMISSION)
            val pi = PendingIntent.getBroadcast(
                this, 0, Intent(permAction).setPackage(packageName),
                PendingIntent.FLAG_MUTABLE or PendingIntent.FLAG_UPDATE_CURRENT
            )
            usb.requestPermission(d, pi)
            return
        }
        val c = usb.openDevice(d)
        if (c == null) {
            fail("Could not open the adapter", "Is another app using it? Close other USB or Wi-Fi tools, then unplug the adapter and plug it back in.", "UsbManager.openDevice returned null")
            return
        }
        conn = c
        val fd = c.fileDescriptor
        Native.log("adapter ${d.deviceName} ${"%04x:%04x".format(d.vendorId, d.productId)} fd=$fd")
        setState(AppState.OPENING)
        worker.execute {
            val sw = Native.usb3Switch(fd)
            if (sw.startsWith("requested")) {
                // the adapter drops off the bus and comes back as SuperSpeed: a new device, a new permission
                ui.post {
                    expectReenumerate = true
                    c.close(); conn = null
                    setState(AppState.SWITCHING)
                    ui.postDelayed({ if (state == AppState.SWITCHING) connect() }, 4000)
                }
                return@execute
            }
            val err = Native.open(fd)
            ui.post {
                expectReenumerate = false
                when {
                    err.isNotEmpty() -> fail("The radio did not start", "Unplug the adapter, plug it back in and try again.", err)
                    !Native.superspeed() -> setState(AppState.USB2)
                    else -> {
                        setState(AppState.RUNNING)
                        startWork()
                        // the radio is up (an app start, a replug): back to the last channel; the start panel
                        // is for when nothing was ever watched
                        if (mode != "usbtest") prefs.last?.let { pick(it) }
                    }
                }
            }
        }
    }

    private fun startWork() {
        if (mode == "usbtest") {
            testPlan.clear(); testResults.clear()
            testPlan.add(1 to 60.0)   // 40 MS/s for 60 s
            testPlan.add(2 to 60.0)   // 20 MS/s for 60 s
            nextTest()
        }   // otherwise the channel panel (sheetFor) offers the scan
    }

    private fun nextTest() {
        val t = testPlan.removeFirstOrNull()
        if (t == null) {
            testRunning = false
            Native.log("usbtest: all done: ${testResults.joinToString(" | ")}")
            mode = "normal"
            // no scan, no panel under an open Settings: back to the last channel, else idle
            val last = prefs.last
            Native.log("usbtest: " + if (last != null) "back to the last channel" else "idle")
            if (last != null) pick(last)
            return
        }
        testRunning = true
        Native.log("usbtest: rate_sel ${t.first} for ${t.second} s")
        Native.streamTest(t.first, t.second)
    }

    private fun closeRadio() {
        worker.execute { Native.close() }
        conn?.close(); conn = null
    }

    private val usbReceiver = object : BroadcastReceiver() {
        override fun onReceive(ctx: Context, i: Intent) {
            val d: UsbDevice? = if (Build.VERSION.SDK_INT >= 33)
                i.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
            else @Suppress("DEPRECATION") i.getParcelableExtra(UsbManager.EXTRA_DEVICE)
            if (d == null || !ours(d)) return
            when (i.action) {
                UsbManager.ACTION_USB_DEVICE_DETACHED -> {
                    Native.log("adapter detached${if (expectReenumerate) " (USB 3 switch)" else ""}")
                    if (!expectReenumerate) endTest()
                    if (state == AppState.RUNNING || state == AppState.OPENING || state == AppState.USB2) closeRadio()
                    if (!expectReenumerate) setState(AppState.NO_ADAPTER)
                }
                UsbManager.ACTION_USB_DEVICE_ATTACHED -> {
                    Native.log("adapter attached")
                    if (state != AppState.RUNNING && state != AppState.OPENING) {
                        state = AppState.NO_ADAPTER
                        connect()
                    }
                }
            }
        }
    }

    private val permReceiver = object : BroadcastReceiver() {
        override fun onReceive(ctx: Context, i: Intent) {
            val ok = i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
            Native.log("usb permission ${if (ok) "granted" else "denied"}")
            if (ok) {
                state = AppState.NO_ADAPTER
                connect()
            } else fail("Permission was denied", "Kepyur needs the adapter to receive video. Try again and tap Allow when Android asks.", "USB permission denied")
        }
    }

    // every tune restarts the tracker's "tuning" and "back" timers
    private fun watch(hz: Double, kind: Int) { endTest(); tracker.tuned(SystemClock.elapsedRealtime()); Native.watch(hz, kind) }

    // a USB test cut short (unplug, a scan or watch): not rerun on the next open, the start panel back
    private fun endTest() {
        if (mode != "usbtest") return
        Native.log("usbtest: interrupted")
        testRunning = false; testPlan.clear(); mode = "normal"
    }

    // a row or Last used: the user's own choice
    internal fun pick(t: Tuned) {
        if (state != AppState.RUNNING) return
        watch(t.hz, t.kind)
        watchingHz = t.hz; watchingKind = t.kind
        prefs.remember(t)
        showPanel(false)
    }

    // no preference: from the start panel nothing is watched; on Rescan the radio keeps what is watched
    private fun scanFor(segment: Int) {
        if (state != AppState.RUNNING) return
        panel.segment = segment
        endTest()
        Native.scan(scanSystems(segment), 0.0, 0)
        showPanel(true)
    }

    internal var tune: TuneScreen? = null
    internal var watched: Tuned? = null   // from the last status, for the tune screen's tuned cell

    internal open fun closeTune() { tune?.let { root.removeView(it) }; tune = null }

    internal fun newTune(ctx: Context) = TuneScreen(ctx, channels, prefs.recent, watched,
        { picked -> closeTune(); pick(picked) },
        { closeTune(); showPanel(true) })   // back: the channel list, as it was

    internal open fun openTune() {
        if (state != AppState.RUNNING || tune != null) return
        val t = newTune(this)
        tune = t
        // above the video and the panel; the status card stays on top
        root.addView(t, root.indexOfChild(card), FrameLayout.LayoutParams(-1, -1))
    }

    internal fun fail(title: String, body: String, detail: String) {
        errorTitle = title; errorDetail = detail; errorBody = body
        Native.log("error: $title: $detail")
        setState(AppState.ERROR)
    }

    // ---------------------------------------------------------------------------------------- polling
    private val poll = object : Runnable {
        override fun run() {
            if (state == AppState.RUNNING) render(Native.status())
            else if (unplugged) render(lastJson)
            ui.postDelayed(this, 250)
        }
    }

    private val osdPoll = object : Runnable {
        override fun run() {
            if (state == AppState.RUNNING && watchingKind == Native.HDZERO) osd.poll()
            ui.postDelayed(this, 50)
        }
    }

    private fun render(json: String) {
        lastJson = json
        val s = JSONObject(json)
        val m = s.optString("mode")
        val rs = parseStatus(json)
        lastRs = rs
        testLine = if (m == "test") (s.optJSONObject("test")?.let { "%.0f MS/s  %.0f s  banks %d / %d  gaps %d  restarts %d  dropped %d".format(java.util.Locale.US,
            it.optDouble("rate_msps"), it.optDouble("seconds"), it.optLong("banks"), it.optLong("expected"),
            it.optLong("seq_gaps"), it.optLong("restarts"), it.optLong("queue_dropped")) } ?: "Starting\u2026") else if (testRunning) "Starting\u2026" else null
        settings?.refresh(state == AppState.RUNNING, testLine)
        // watch.locked: a picture is coming (video.locked is the decoder's own flag, true at times with no frame)
        val locked = s.optJSONObject("watch")?.optBoolean("locked") ?: (s.optJSONObject("video")?.optBoolean("locked") ?: false)
        watchingHz = if (m == "watch") s.optDouble("watch_hz") else watchingHz
        if (m == "watch") watchingKind = if (s.optString("watch_kind") == "hdzero") Native.HDZERO else Native.ANALOG
        pace(rs)
        // HDZero's OSD (the screen is kept through a lost lock, so it is hidden then)
        osd.visibility = if (m == "watch" && watchingKind == Native.HDZERO && locked && !unplugged) View.VISIBLE else View.INVISIBLE
        // a changed channel (scan end, Stop, a pick) is a new tune: no "Signal lost" for it
        val watching = if (m == "watch") rs.watch?.let { Tuned(it.mhz * 1e6, it.kind) } else null
        watched = watching
        val key = if (watching != null) "${watching.kind}/${watching.hz}" else ""
        // and a scan's (or Stop's) pick is remembered like the user's own
        if (key != lastWatchKey && watching != null) { tracker.tuned(SystemClock.elapsedRealtime()); prefs.remember(watching) }
        lastWatchKey = key
        val v = tracker.update(rs, SystemClock.elapsedRealtime(), unplugged)
        val letterboxDp = (root.width - videoFrame.width) / 2f / resources.displayMetrics.density
        placeReadout(prefs.readoutPos, letterboxDp).let { if (it != placement) { placement = it; placeReadoutView(); chrome.lineAbove(it == Placement.TOP_LINE) } }
        readout.visibility = if (prefs.readout && !panelShown) View.VISIBLE else View.GONE
        readout.show(v, placement)
        placeStats(rs)
        controls.setChannel(v.channel.substringBefore(" ·"))
        placeControls(letterboxDp)
        stripes.show(v.left, v.right, v.pulse)
        staticView.running = v.showStatic
        // the usb test runs idle: the panel stays out of its way
        val sheet = if (testRunning) Sheet.NONE else sheetFor(state, m, flying)
        if (m == "watch") { if (started) flying = true } else if (sheet == Sheet.PANEL) flying = false
        panelHeld = sheet == Sheet.PANEL
        panel.closable = !panelHeld
        if (panelHeld && !panelShown) showPanel(true)
        chrome.show(v.pill, v.stutterMs)
        // test sequencing
        if (testRunning && m == "idle") {
            s.optJSONObject("test")?.let { if (it.optBoolean("done")) { testResults.add(it.toString()); nextTest() } }
        }
        panel.render(rs, watching, channels, prefs.last)
        rendered(rs)
    }

    /** The end of each status render. */
    internal open fun rendered(rs: RadioStatus) {}

    // ---------------------------------------------------------------------------------------- UI
    private fun setState(s: AppState) {
        state = s
        if (s != AppState.RUNNING) { closeTune(); closeSettings() }
        if (s != AppState.RUNNING) { controls.hide(); if (panelShown) showPanel(false) }   // no stale panel after a replug
        if (s == AppState.RUNNING || unplugged) card.hide() else {   // unplugged mid-flight: the video view's own warning, no card
            card.visibility = View.VISIBLE
            staticView.running = false; stripes.show(Tone.NONE, Tone.NONE, false)   // nothing animates under the card
        }
        val again = { c: Context -> primaryButton(c, "Try again", R.drawable.ic_refresh) { closeRadio(); state = AppState.NO_ADAPTER; connect() } }
        when (s) {
            AppState.NO_ADAPTER -> showCard(CardSpec(R.drawable.ic_usb, Tone.TEXT, false, "Plug in the adapter",
                "Connect the TP-Link Archer T4U v3 to your phone's USB-C port with a USB 3 OTG cable.", "Waiting for the adapter…", emptyList()))
            AppState.PERMISSION -> showCard(CardSpec(R.drawable.ic_permission, Tone.TEXT, false, "Allow Kepyur to use the adapter",
                "Android will ask for permission. Tap Allow, and tick \u201cAlways open Kepyur\u201d to skip this next time.", null,
                listOf({ c: Context -> primaryButton(c, "Ask again") { connect() } })))
            AppState.SWITCHING -> showCard(CardSpec(R.drawable.ic_usb, Tone.ACCENT, true, "Switching the adapter to USB 3…",
                "The adapter disconnects and reconnects once. Leave it plugged in.", null, emptyList()))
            AppState.OPENING -> showCard(CardSpec(R.drawable.ic_pulse, Tone.ACCENT, true, "Starting the radio…",
                "Setting the adapter up as a 5.8 GHz video receiver.", null, emptyList()))
            AppState.USB2 -> showCard(CardSpec(R.drawable.ic_warning, Tone.CAUTION, false, "The adapter is running at USB 2",
                "Video needs USB 3. Plug it into a USB-C port that supports USB 3, with a USB 3 OTG cable (look for the SS mark). Most charging cables and hubs are USB 2 only.",
                null, listOf(again, { c: Context -> secondaryButton(c, "How to check your cable") { showCableHelp(c) } })))
            AppState.ERROR -> showCard(CardSpec(R.drawable.ic_warning, Tone.CRITICAL, false, errorTitle, errorBody, errorDetail,
                listOf(again, { c: Context -> secondaryButton(c, "Copy details") { copyDetails(c) } })))
            AppState.RUNNING -> {}
        }
    }

    /** The status card; its buttons are made for the context they show in. */
    internal open fun showCard(c: CardSpec) = card.show(c.icon, c.tone, c.ring, c.title, c.body, c.detail, c.buttons.map { it(this) })

    internal fun showCableHelp(ctx: Context) {
        AlertDialog.Builder(ctx)
            .setTitle("How to check your cable")
            .setMessage("USB 3 cables and ports are marked SS (a USB symbol with \u201cSS\u201d, often blue inside). Use a USB 3 OTG cable from the adapter straight into a phone USB-C port that supports USB 3. A charging cable, a USB 2 OTG adapter or a hub usually means USB 2.")
            .setPositiveButton("OK", null).show()
    }

    internal fun copyDetails(ctx: Context) {
        val log = getExternalFilesDir(null)!!.absolutePath + "/kepyur.log"
        (getSystemService(CLIPBOARD_SERVICE) as ClipboardManager)
            .setPrimaryClip(ClipData.newPlainText("Kepyur details", "$errorTitle\n$errorDetail\nlog: $log"))
        Toast.makeText(ctx, "Copied", Toast.LENGTH_SHORT).show()
    }

    @SuppressLint("ClickableViewAccessibility")
    private fun buildUi() {
        root = FrameLayout(this).apply { setBackgroundColor(Color.BLACK) }
        videoFrame = AspectFrame(this, 4f / 3f)
        videoFrame.addView(makeVideo(), FrameLayout.LayoutParams(-1, -1))
        pictureLayer = FrameLayout(this)
        pictureLayer.addView(videoFrame, FrameLayout.LayoutParams(-1, -1, Gravity.CENTER))
        osd = OsdView(this, videoFrame)
        osd.visibility = View.INVISIBLE
        pictureLayer.addView(osd, FrameLayout.LayoutParams(-1, -1))
        // static and the pill live over the 4:3 picture only
        val overlay = AspectFrame(this, 4f / 3f)
        staticView = StaticView(this)
        chrome = VideoChrome(this)
        overlay.addView(staticView, FrameLayout.LayoutParams(-1, -1))
        overlay.addView(chrome, FrameLayout.LayoutParams(-1, -1))
        pictureLayer.addView(overlay, FrameLayout.LayoutParams(-1, -1, Gravity.CENTER))
        root.addView(pictureLayer, FrameLayout.LayoutParams(-1, -1))
        stripes = EdgeStripes(this)
        root.addView(stripes, FrameLayout.LayoutParams(-1, -1))
        readout = Readout(this)
        root.addView(readout, FrameLayout.LayoutParams(-2, -2))
        placeReadoutView()
        stats = TextView(this).apply {
            typeface = Fonts.mono(context, 600); setTextSize(TypedValue.COMPLEX_UNIT_DIP, 12f); setTextColor(K.TEXT2)
            setShadowLayer(dp(2f), 0f, dp(1f), K.VOID); lineHeight = dpi(20f); visibility = View.GONE
        }
        root.addView(stats, FrameLayout.LayoutParams(-2, -2, Gravity.TOP or Gravity.START).apply { setMargins(dpi(14f), dpi(14f), 0, 0) })
        // under the controls, so Tune, Stats and Settings stay reachable while it is up
        controls = Controls(this, { showPanel(true) }, { statsOn = !statsOn; controls.setStats(statsOn) }, { openSettings() })
        root.addView(controls, FrameLayout.LayoutParams(-2, -2))

        // width 0 until the first layout sizes it, so it never flashes in
        panel = newPanel(this)
        root.addView(panel, FrameLayout.LayoutParams(0, -1, Gravity.END))

        // tap: hide the list; swipe in from the right edge: show the list
        var downX = 0f; var downY = 0f
        root.setOnTouchListener { v, e ->
            when (e.actionMasked) {
                MotionEvent.ACTION_DOWN -> { downX = e.x; downY = e.y }
                MotionEvent.ACTION_UP -> {
                    val dx = e.x - downX; val dy = e.y - downY
                    if (downX > v.width - dp(48f) && dx < -dp(60f) && abs(dy) < abs(dx)) { if (state == AppState.RUNNING) showPanel(true) }
                    else if (abs(dx) < dp(10f) && abs(dy) < dp(10f)) {
                        if (state == AppState.RUNNING) { if (!panelShown) controls.toggle() else if (!panelHeld) showPanel(false) }
                    }
                }
            }
            true
        }
        card = StatusCard(this)
        root.addView(card, FrameLayout.LayoutParams(-1, -1))   // above everything, hidden while running
        root.addOnLayoutChangeListener { _, _, _, r, _, _, _, oldR, _ -> if (r != oldR) layoutPanel() }
        showRoot(root)
        setState(AppState.NO_ADAPTER)
    }

    /** Where the screen goes: the activity's window here. */
    internal open fun showRoot(root: FrameLayout) = setContentView(root)

    /** The picture's view: a SurfaceView the radio draws into. */
    internal open fun makeVideo(): View {
        return SurfaceView(this).also { videoView = it }.apply {
            holder.addCallback(object : SurfaceHolder.Callback {
                override fun surfaceCreated(h: SurfaceHolder) = Native.setSurface(h.surface, front)
                override fun surfaceChanged(h: SurfaceHolder, f: Int, w: Int, ht: Int) = Native.setSurface(h.surface, front)
                override fun surfaceDestroyed(h: SurfaceHolder) = Native.setSurface(null, front)
            })
        }
    }

    // The display's refresh follows the video as the Quest's does (quest/refresh_rate.hpp: a whole multiple of the
    // measured fps, a new rate taken after 3 s), asked as this window's mode. Battery Saver, heat and the phone's own
    // refresh setting still come first: a hot vivo V2413 holds 90 Hz whatever is asked.
    private var shownHz = 0f               // last told to the screen (Native.setRefresh)
    private var videoView: SurfaceView? = null   // null: no phone picture (the Quest asks its headset, QuestXr)
    private var front = true               // debug (--ez front false): through the compositor's queue

    /** Each status: the display's mode for the video, and its actual rate for the latency's "screen" stage. */
    private fun pace(rs: RadioStatus) {
        if (videoView == null) return
        @Suppress("DEPRECATION") val d = windowManager.defaultDisplay
        val now = d.mode
        val modes = d.supportedModes.filter { it.physicalWidth == now.physicalWidth && it.physicalHeight == now.physicalHeight }
        val fps = videoFps(rs)
        val hz = Native.refreshFor(modes.map { it.refreshRate }.toFloatArray(), fps)
        modes.firstOrNull { it.refreshRate == hz }?.let { m ->
            window.attributes = window.attributes.apply { preferredDisplayModeId = m.modeId }
            Native.log("display: holding mode ${m.modeId} ($hz Hz) for the video's $fps fps")
        }
        if (d.refreshRate != shownHz) { shownHz = d.refreshRate; Native.setRefresh(shownHz) }
    }

    internal fun newPanel(ctx: Context) = ChannelPanel(ctx, { p -> pick(Tuned(p.mhz * 1e6, p.kind)) }, { scanFor(it) }, { Native.stopScan() },
        { openTune() }, { showPanel(false) }, { pick(it) }, { openSettings() })

    internal val prefs by lazy { Prefs(this) }

    internal var settings: SettingsScreen? = null
    private var lastRs: RadioStatus? = null
    private var testLine: String? = null

    @Deprecated("Deprecated in Java")
    override fun onBackPressed() {
        when {
            settings != null -> closeSettings()
            tune != null -> { closeTune(); showPanel(true) }
            panelShown && !panelHeld -> showPanel(false)
            else -> @Suppress("DEPRECATION") super.onBackPressed()
        }
    }

    internal open fun closeSettings() { settings?.let { root.removeView(it) }; settings = null }

    internal fun newSettings(ctx: Context, quest: QuestOptions? = null): SettingsScreen {
        val version = packageManager.getPackageInfo(packageName, 0).versionName ?: ""
        val adapter = { lastRs?.let { "${it.chip.ifEmpty { "Adapter" }} \u00b7 USB ${if (it.usb3) 3 else 2}" } ?: "" }
        return SettingsScreen(ctx, prefs, version, adapter, { settingChanged(it) }, { startUsbTest() }, { settingsBack() }, quest)
    }

    private fun diversityMode() = if (prefs.diversity == "best") Native.DIV_BEST else Native.DIV_COMBINE

    internal open fun settingChanged(key: String) {
        when (key) {
            "comb" -> { Native.setComb(prefs.comb); Native.log("settings: comb ${prefs.comb}") }
            "hdzFormat" -> Native.setHdzFormat(prefs.hdzFormat)
            "diversity" -> { Native.setDiversity(diversityMode()); Native.log("settings: diversity ${prefs.diversity}") }
            "strips" -> { Native.setStrips(prefs.strips); Native.log("settings: strips ${prefs.strips}") }  // (from the next field or frame)
        }
        // the decoder is rebuilt by a new watch; the readout follows prefs on the next poll
        // (watchingHz outlives the watch: only a watch in the last status is rebuilt)
        if ((key == "comb" || key == "diversity") && lastRs?.watch != null && state == AppState.RUNNING) watch(watchingHz, watchingKind)
    }

    /** Settings' Back. */
    internal open fun settingsBack() = closeSettings()

    internal fun startUsbTest() {
        if (state != AppState.RUNNING) return   // the test needs the radio (the Quest's Settings opens without it)
        if (!testRunning) {   // a second tap before the next status would restart the plan
            mode = "usbtest"; startWork()
            settings?.refresh(true, "Starting\u2026")
        }
    }

    internal open fun openSettings() {
        if (state != AppState.RUNNING || settings != null) return
        val s = newSettings(this)
        settings = s
        s.refresh(true, testLine)
        root.addView(s, root.indexOfChild(card), FrameLayout.LayoutParams(-1, -1))   // above the sheets, under the status card
    }

    /** Stats in the screen's top-left corner, under the readout when that is stacked there too. */
    private fun placeStats(rs: RadioStatus) {
        stats.visibility = if (statsOn && !panelShown) View.VISIBLE else View.GONE
        if (!statsOn) return
        stats.text = statsLines(rs).joinToString("\n")
        val under = placement == Placement.LEFT_STACK && readout.visibility == View.VISIBLE
        val top = if (under) dpi(14f) + readout.measuredHeight + dpi(8f) else dpi(14f)
        val lp = stats.layoutParams as FrameLayout.LayoutParams
        if (lp.topMargin != top) { lp.topMargin = top; stats.layoutParams = lp }
    }

    private fun placeReadoutView() {
        val lp = readout.layoutParams as FrameLayout.LayoutParams
        lp.gravity = when (placement) {
            Placement.LEFT_STACK -> Gravity.TOP or Gravity.START
            Placement.RIGHT_STACK -> Gravity.TOP or Gravity.END
            Placement.TOP_LINE -> Gravity.TOP or Gravity.CENTER_HORIZONTAL
            Placement.BOTTOM_LINE -> Gravity.BOTTOM or Gravity.CENTER_HORIZONTAL
        }
        val side = dpi(14f)
        lp.setMargins(if (placement == Placement.LEFT_STACK) side else 0, if (placement == Placement.BOTTOM_LINE) 0 else if (placement == Placement.TOP_LINE) dpi(6f) else side,
            if (placement == Placement.RIGHT_STACK) side else 0, if (placement == Placement.BOTTOM_LINE) dpi(6f) else 0)
        readout.layoutParams = lp
    }

    // Opposite the readout, centred in the letterbox; over the picture's edge when the letterbox is too narrow.
    private fun placeControls(letterboxDp: Float) {
        val lp = controls.layoutParams as FrameLayout.LayoutParams
        val g = Gravity.CENTER_VERTICAL or if (controlsSide(placement) == Side.LEFT) Gravity.START else Gravity.END
        val m = if (controlsOverPicture(letterboxDp)) dpi(8f) else dpi(((letterboxDp - 150f) / 2f).coerceAtLeast(4f))
        if (lp.gravity == g && lp.marginStart == m && lp.marginEnd == m) return
        lp.gravity = g; lp.marginStart = m; lp.marginEnd = m
        controls.layoutParams = lp
    }

    private fun panelWidth() = maxOf(dpi(260f), root.width * 340 / 880)
    // the picture slides into its left letterbox so it sits flush with the screen edge, beside the panel
    private fun pictureShift() = -(root.width - videoFrame.width) / 2f

    internal open fun layoutPanel() {
        val w = panelWidth()
        panel.layoutParams = (panel.layoutParams as FrameLayout.LayoutParams).apply { width = w }
        panel.translationX = if (panelShown) 0f else w.toFloat()
        pictureLayer.translationX = if (panelShown) pictureShift() else 0f
    }

    internal open fun showPanel(show: Boolean) {
        panelShown = show
        if (show) { controls.hide(); readout.visibility = View.GONE; stats.visibility = View.GONE }   // render brings them back
        val ms = dur(if (show) 240 else 200)
        val ip = if (show) decel else accel
        panel.animate().translationX(if (show) 0f else panelWidth().toFloat()).setDuration(ms).setInterpolator(ip).start()
        pictureLayer.animate().translationX(if (show) pictureShift() else 0f).setDuration(ms).setInterpolator(ip).start()
    }

    private fun hideSystemBars() {
        window.insetsController?.let {
            it.hide(WindowInsets.Type.systemBars())
            it.systemBarsBehavior = WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        }
    }
}

/** A status card: what it says, and its buttons as factories (the Quest shows them in another window's context). */
data class CardSpec(val icon: Int, val tone: Tone, val ring: Boolean, val title: String, val body: String, val detail: String?,
                    val buttons: List<(Context) -> android.widget.Button>)

/** Keeps its child at a fixed aspect ratio, as large as fits. */
class AspectFrame(ctx: Context, private val aspect: Float) : FrameLayout(ctx) {
    override fun onMeasure(widthMeasureSpec: Int, heightMeasureSpec: Int) {
        val w = MeasureSpec.getSize(widthMeasureSpec)
        val h = MeasureSpec.getSize(heightMeasureSpec)
        var cw = w
        var ch = (w / aspect).toInt()
        if (ch > h) { ch = h; cw = (h * aspect).toInt() }
        super.onMeasure(MeasureSpec.makeMeasureSpec(cw, MeasureSpec.EXACTLY), MeasureSpec.makeMeasureSpec(ch, MeasureSpec.EXACTLY))
    }
}
