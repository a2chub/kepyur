// The app's state and actions: MainActivity.kt's connect / render / pick / scan / settings, mapped to WebUSB.
import { parseStatus } from './status.js';
import { parseChannels } from './channels.js';
import { scanSystems } from './panel.js';
import { SignalTracker, AppState, Sheet, sheetFor } from './signal.js';
import { HDZERO, ANALOG, DIV_BEST, DIV_COMBINE } from './kinds.js';

// T4U v3, T3U, T3U Plus; Realtek's own 8812BU id
export const ADAPTERS = [0x0115, 0x012d, 0x0138].map((productId) => ({ vendorId: 0x2357, productId }))
  .concat({ vendorId: 0x0bda, productId: 0xb812 });
export const ours = (d) => ADAPTERS.some((a) => a.vendorId === d.vendorId && a.productId === d.productId);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const LOG_LINES = 300;

export function createApp({ radio, usb, prefs, now = () => performance.now() }) {
  const tracker = new SignalTracker();
  const log = []; // the last LOG_LINES lines, always (Copy details, ?debug)
  let switching = false; // the USB 3 switch: the adapter disconnects on purpose
  let lastWatchKey = '';
  let watchingHz = 0, watchingKind = ANALOG;
  let testPlan = [], testRunning = false, testResults = [];
  let connectGen = 0; // each connect's number: an unplug or a newer connect supersedes the one in flight
  let lastStatusAt = 0; // the radio's status comes every 250 ms; silence means the receiver stopped
  let lastRunning = null; // the last status while running: replayed while unplugged mid-flight (the radio is closed)

  const app = $state({
    state: AppState.NO_ADAPTER,
    errorTitle: '', errorBody: '', errorDetail: '', driverHint: false,
    status: null, // parsed (status.js), the last one
    raw: null, // the last status as the radio sent it (?debug)
    video: null, // SignalTracker's VideoState
    sheet: Sheet.STATUS_CARD,
    flying: false, panelShown: false, panelHeld: false, segment: 0,
    watched: null, // {hz, kind} watched now, from the last status
    osd: null, osdVisible: false,
    channels: [],
    testLine: null, statsOn: false, logTick: 0,
    needsPick: false, // replugged, but the browser no longer lists it: Connect (a click) picks it again
    settings: { hdzFormat: prefs.hdzFormat, comb: prefs.comb, diversity: prefs.diversity, readout: prefs.readout, readoutPos: prefs.readoutPos },
    recent: prefs.recent, last: prefs.last,
    letterbox: 0, placement: null, // set by the video stage
    painted: null, // {n, ms}: frames the worker drew in the last second, and their mean age when drawn (?debug)
    // the video's canvas, handed to the worker once: frames are drawn there, never copied to the page
    attachCanvas: (c) => { const off = c.transferControlToOffscreen(); radio.post({ t: 'canvas', canvas: off }, [off]); },

    connect, retry, pick, scanFor, command: (t) => cmd(t), stopScan, setPref, startUsbTest, details, logLines: () => log,
    get unplugged() { return app.flying && app.state === AppState.NO_ADAPTER; },
  });

  function addLog(line) {
    log.push(`${new Date().toLocaleTimeString()} ${line}`);
    if (log.length > LOG_LINES) log.shift();
    app.logTick++;
  }
  radio.on('log', addLog);
  radio.on('fatal', (msg) => fail('The receiver could not start', 'This browser could not run the receiver. Use a current Chrome or Edge.', msg));
  radio.on('status', (e) => (lastStatusAt = now()));
  radio.on('status', (e) => render({ ...e.st, sent: e.sent, skipped: e.skipped })); // + the bridge's frame counts (?debug)
  radio.on('osd', (e) => (app.osd = e));
  radio.on('painted', (m) => (app.painted = m));

  const cmd = (text) => radio.cmd(text);

  function setState(s) {
    app.state = s;
    if (s !== AppState.RUNNING) app.panelShown = false; // no stale panel after a replug
    app.sheet = sheetFor(s, app.status?.mode ?? 'idle', app.flying);
  }

  function fail(title, body, detail, driverHint = false) {
    addLog(`error: ${title}: ${detail}`);
    Object.assign(app, { errorTitle: title, errorBody: body, errorDetail: detail, driverHint });
    setState(AppState.ERROR);
  }

  async function paired() {
    return (await usb.getDevices()).filter(ours);
  }

  function waitForAdapter(ms) {
    return new Promise((resolve) => {
      const t = setTimeout(() => done(false), ms);
      const on = (e) => ours(e.device) && done(true);
      function done(v) {
        clearTimeout(t);
        usb.removeEventListener('connect', on);
        resolve(v);
      }
      usb.addEventListener('connect', on);
    });
  }

  // A frozen picture that still looks healthy is the worst failure: no status for 1.5 s while running stops the view.
  setInterval(() => {
    if (app.state === AppState.RUNNING && now() - lastStatusAt > 1500)
      fail('The receiver stopped', 'The receiver in this page stopped responding. Try again, or reload the page.',
        `no status for ${((now() - lastStatusAt) / 1000).toFixed(1)} s`);
  }, 500);

  async function connect(fromClick) {
    if ([AppState.OPENING, AppState.RUNNING, AppState.SWITCHING].includes(app.state)) return;
    const gen = ++connectGen;
    const stale = () => gen !== connectGen; // unplugged, or another connect took over: stop quietly
    try {
      if (!(await paired()).length) {
        if (stale()) return;
        if (!fromClick) return setState(AppState.NO_ADAPTER);
        try {
          await usb.requestDevice({ filters: ADAPTERS });
        } catch (e) {
          if (e.name === 'NotFoundError') return setState(AppState.NO_ADAPTER); // the chooser was closed
          throw e;
        }
      }
      if (stale()) return;
      setState(AppState.OPENING);
      await radio.ready();
      if (stale()) return;
      switching = true;
      const sw = await cmd('usb3');
      if (stale()) return (switching = false);
      if (sw.text.startsWith('Requested')) {
        setState(AppState.SWITCHING);
        const back = await waitForAdapter(8000);
        if (stale()) return (switching = false);
        if (!back || !(await paired()).length) {
          switching = false;
          return setState(AppState.NO_ADAPTER); // re-enumerated as a new device: Connect picks it again
        }
        await sleep(300);
        if (stale()) return (switching = false);
        setState(AppState.OPENING);
      }
      switching = false;
      const op = await cmd('open');
      if (stale()) return;
      if (!op.ok) {
        const access = /access|claim|busy|LIBUSB_ERROR|permission|denied/i.test(op.text);
        return access
          ? fail('Could not open the adapter', 'Close other programs or tabs using it. On Windows, set up the driver first.', op.text, true)
          : fail('The radio did not start', 'Unplug the adapter, plug it back in and try again.', op.text);
      }
      if (op.text === 'USB 2') {
        await cmd('close');
        return setState(AppState.USB2);
      }
      await cmd(`hdzformat ${prefs.hdzFormat}`);
      await cmd(`diversity ${prefs.diversity === 'best' ? DIV_BEST : DIV_COMBINE}`);
      await cmd(`comb ${prefs.comb ? 1 : 0}`);
      if (stale()) return;
      const ch = await cmd('channels');
      if (stale()) return;
      app.channels = parseChannels(ch.text);
      app.needsPick = false;
      lastStatusAt = now();
      setState(AppState.RUNNING);
      // a replug mid-flight: back to the channel, not the start panel
      if (app.flying && prefs.last) pick(prefs.last);
    } catch (e) {
      switching = false;
      if (stale()) return;
      fail('Could not connect', 'Unplug the adapter, plug it back in and try again.', e?.message ?? String(e));
    }
  }

  // the card's Try again: the radio closed, then a fresh connect (a click, so the chooser may open)
  function retry() {
    radio.cmd('close').catch(() => {});
    app.state = AppState.NO_ADAPTER;
    return connect(true);
  }

  // the adapter went away: the radio closed; mid-flight the video view stays (last frame, red edges, the pill)
  function unplugged() {
    if (switching || ![AppState.RUNNING, AppState.OPENING, AppState.USB2].includes(app.state)) return;
    addLog(`adapter unplugged${app.flying ? ' while watching' : ''}`);
    connectGen++; // a connect still in flight stops where it is
    cmd('close').catch(() => {});
    app.needsPick = false;
    setState(AppState.NO_ADAPTER);
    if (app.flying && lastRunning) render(lastRunning);
  }

  // it came back: open it again (a replug mid-flight returns to the channel); not listed, Connect asks for it
  async function replugged() {
    if (app.state !== AppState.NO_ADAPTER) return;
    if ((await paired()).length) connect(false);
    else app.needsPick = true;
  }

  usb?.addEventListener('disconnect', (e) => ours(e.device) && unplugged());
  usb?.addEventListener('connect', (e) => ours(e.device) && !switching && replugged());

  function render(st) {
    app.raw = st;
    if (app.unplugged) st = lastRunning; // the video view keeps the last picture's figures, marked lost
    else if (app.state !== AppState.RUNNING) return;
    else lastRunning = st;
    if (st.rx_state === 'lost' && !app.unplugged) return unplugged();
    const rs = parseStatus(st);
    app.status = rs;
    const m = rs.mode;
    const t = st.test;
    app.testLine = m === 'test'
      ? (t ? `${(t.rate_msps ?? 0).toFixed(0)} MS/s  ${(t.seconds ?? 0).toFixed(0)} s  banks ${t.banks} / ${t.expected}  gaps ${t.seq_gaps}  restarts ${t.restarts}  dropped ${t.queue_dropped}` : 'Starting…')
      : testRunning ? 'Starting…' : null;
    const watching = m === 'watch' && rs.watch ? { hz: st.watch_hz || rs.watch.mhz * 1e6, kind: rs.watch.kind } : null;
    if (watching) { watchingHz = watching.hz; watchingKind = watching.kind; }
    app.watched = watching;
    // a changed channel (scan end, Stop, a pick) is a new tune; a scan's (or Stop's) pick is remembered like the user's own
    const key = watching ? `${watching.kind}/${watching.hz}` : '';
    if (key !== lastWatchKey && watching) { tracker.tuned(now()); remember(watching); }
    lastWatchKey = key;
    app.video = tracker.update(rs, now(), app.unplugged);
    app.osdVisible = m === 'watch' && watchingKind === HDZERO && rs.watch?.locked === true && !app.unplugged;
    const sheet = testRunning ? Sheet.NONE : sheetFor(app.state, m, app.flying);
    app.sheet = sheet;
    if (m === 'watch') app.flying = true;
    else if (sheet === Sheet.PANEL) app.flying = false;
    app.panelHeld = sheet === Sheet.PANEL;
    if (app.panelHeld && !app.panelShown) app.panelShown = true;
    if (testRunning && m === 'idle' && t?.done) { testResults.push(JSON.stringify(t)); nextTest(); }
    if (st.rx_state === 'error' && !app.unplugged) fail('The adapter stopped', 'Unplug the adapter, plug it back in and try again.', st.rx_error || 'rx error');
  }

  function remember(t) {
    prefs.remember(t);
    app.recent = prefs.recent;
    app.last = prefs.last;
  }

  function watch(hz, kind) {
    endTest();
    tracker.tuned(now());
    return cmd(`watch ${Math.round(hz)} ${kind}`);
  }

  // a row, Last used, the tune grid: the user's own choice
  function pick(t) {
    if (app.state !== AppState.RUNNING) return;
    watch(t.hz, t.kind);
    watchingHz = t.hz; watchingKind = t.kind;
    remember(t);
    app.panelShown = false;
  }

  // no preference: from the start panel nothing is watched; on Rescan the radio keeps what is watched
  function scanFor(segment) {
    if (app.state !== AppState.RUNNING) return;
    app.segment = segment;
    endTest();
    cmd(`scan ${scanSystems(segment)} 0 0`);
    app.panelShown = true;
  }

  function stopScan() {
    if (app.state === AppState.RUNNING) cmd('stop');
  }

  async function setPref(key, v) {
    prefs[key] = v;
    app.settings[key] = prefs[key];
    // Radio rebuilds an active HDZero watch itself, leaving analog alone.
    if (key === 'hdzFormat') return cmd(`hdzformat ${v}`);
    if (key === 'comb') await cmd(`comb ${v ? 1 : 0}`);
    else if (key === 'diversity') await cmd(`diversity ${v === 'best' ? DIV_BEST : DIV_COMBINE}`);
    else return;
    // the decoder is rebuilt by a new watch (only a watch in the last status)
    if (app.status?.watch && app.state === AppState.RUNNING) await watch(watchingHz, watchingKind);
  }

  // a USB test cut short (a scan or watch): not rerun, the start panel back
  function endTest() {
    if (!testRunning) return;
    addLog('usbtest: interrupted');
    testRunning = false;
    testPlan = [];
  }

  function startUsbTest() {
    if (app.state !== AppState.RUNNING || testRunning) return;
    testPlan = [[1, 60], [2, 60]]; // 40 MS/s for 60 s, then 20 MS/s for 60 s
    testResults = [];
    nextTest();
  }

  function nextTest() {
    const t = testPlan.shift();
    if (!t) {
      testRunning = false;
      addLog(`usbtest: all done: ${testResults.join(' | ')}`);
      if (prefs.last) pick(prefs.last); // back to the last channel, else idle
      return;
    }
    testRunning = true;
    addLog(`usbtest: rate_sel ${t[0]} for ${t[1]} s`);
    cmd(`test ${t[0]} ${t[1]}`);
  }

  /** "Copy details": the error, the build, the browser and the log. */
  function details() {
    return [app.errorTitle, app.errorDetail, `build ${typeof __BUILD__ === 'string' ? __BUILD__ : 'dev'}  ${globalThis.navigator?.userAgent ?? ''}`,
      '', ...log].join('\n');
  }

  return app;
}
