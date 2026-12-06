// The radio client (createRadio) and the app's connect flow (createApp), against fakeworker.js.
import { test, expect, vi, afterEach } from 'vitest';
import { createRadio } from './radio.js';
import { createApp } from './app.svelte.js';
import { fakeWorker, fakeUsb } from './fakeworker.js';
import { makePrefs } from './prefs.js';
import { AppState } from './signal.js';

afterEach(() => vi.useRealTimers());

const memory = () => { const m = new Map(); return { getItem: (k) => m.get(k) ?? null, setItem: (k, v) => m.set(k, String(v)), removeItem: (k) => m.delete(k) }; };

function setup({ replies = {}, silent = [], devices = 1, timeoutMs = 15000 } = {}) {
  const worker = fakeWorker({ replies, silent });
  const radio = createRadio(worker, { timeoutMs });
  const usb = fakeUsb(devices);
  const prefs = makePrefs(memory());
  const app = createApp({ radio, usb, prefs, now: () => 0 });
  return { worker, radio, usb, prefs, app };
}

test('same_op_replies_in_order', async () => {
  const worker = fakeWorker({ replies: { watch: [{ ok: true, text: 'a' }, { ok: true, text: 'b' }] } });
  const radio = createRadio(worker);
  const [x, y] = await Promise.all([radio.cmd('watch 1 0'), radio.cmd('watch 2 0')]);
  expect([x.text, y.text]).toEqual(['a', 'b']);
});

test('cmd_times_out', async () => {
  vi.useFakeTimers();
  const radio = createRadio(fakeWorker({ silent: ['open'] }), { timeoutMs: 15000 });
  const p = radio.cmd('open');
  const caught = p.catch((e) => e.message);
  await vi.advanceTimersByTimeAsync(15000);
  expect(await caught).toBe('timeout: open');
});

test('connect_happy_path', async () => {
  let stateAtOpen = null;
  const s = setup({ replies: { open: () => { stateAtOpen = s.app.state; return { ok: true, text: 'USB 3' }; } } });
  await s.app.connect(false);
  expect(stateAtOpen).toBe(AppState.OPENING);
  expect(s.app.state).toBe(AppState.RUNNING);
  expect(s.worker.sent).toContain('diversity 1');
  expect(s.worker.sent).toContain('comb 0');
  expect(s.worker.sent).toContain('hdzformat 0');
  expect(s.app.channels.length).toBeGreaterThan(0);
});

test('connect_usb2', async () => {
  const s = setup({ replies: { open: 'USB 2' } });
  await s.app.connect(false);
  expect(s.app.state).toBe(AppState.USB2);
  expect(s.worker.sent).toContain('close');
});

test('connect_open_access_error', async () => {
  const s = setup({ replies: { open: { ok: false, text: 'LIBUSB_ERROR_ACCESS' } } });
  await s.app.connect(false);
  expect(s.app.state).toBe(AppState.ERROR);
  expect(s.app.errorBody).toMatch(/other programs or tabs/);
  expect(s.app.driverHint).toBe(true);
});

test('open_timeout_lands_on_error', async () => {
  vi.useFakeTimers();
  const s = setup({ silent: ['open'] });
  const done = s.app.connect(false);
  await vi.advanceTimersByTimeAsync(15000);
  await done;
  expect(s.app.state).toBe(AppState.ERROR);
  expect(s.app.errorDetail).toMatch(/timeout: open/);
});

test('no_paired_adapter_without_a_click_waits', async () => {
  const s = setup({ devices: 0 });
  await s.app.connect(false);
  expect(s.app.state).toBe(AppState.NO_ADAPTER);
  expect(s.worker.sent).not.toContain('open');
});

test('usb3_switch_then_open', async () => {
  const s = setup({ replies: { usb3: 'Requested' } });
  const done = s.app.connect(false);
  await vi.waitFor(() => expect(s.app.state).toBe(AppState.SWITCHING));
  s.usb.replug(); // the adapter comes back as SuperSpeed
  await done;
  expect(s.app.state).toBe(AppState.RUNNING);
});

test('a_new_watch_is_remembered', async () => {
  const s = setup();
  await s.app.connect(false);
  s.worker.emit({ ev: 'status', st: { mode: 'watch', watch: { kind: 'hdzero', mhz: 5658, name: 'R1', locked: true }, pilots: [] } });
  expect(s.prefs.last).toEqual({ hz: 5658e6, kind: 1 });
  expect(s.app.watched).toEqual({ hz: 5658e6, kind: 1 });
});

test('setting_change_rewatches', async () => {
  const s = setup();
  await s.app.connect(false);
  s.worker.emit({ ev: 'status', st: { mode: 'watch', watch: { kind: 'analog', mhz: 5695, name: 'R2', locked: true }, pilots: [] } });
  s.worker.sent.length = 0;
  await s.app.setPref('diversity', 'best');
  expect(s.worker.sent).toEqual(['diversity 2', 'watch 5695000000 0']);
  expect(s.prefs.diversity).toBe('best');
  s.worker.sent.length = 0;
  await s.app.setPref('hdzFormat', 4);
  expect(s.worker.sent).toEqual(['hdzformat 4']);
  expect(s.prefs.hdzFormat).toBe(4);
});

// ---- unplug and replug (Task 11) ----
const watchStatus = { mode: 'watch', watch_hz: 5658e6, watch: { kind: 'analog', mhz: 5658, name: 'R1', locked: true, fps: 59.9 }, ant_snr_db: [24, 18], pilots: [] };

async function flying() {
  const s = setup();
  await s.app.connect(false);
  s.worker.emit({ ev: 'status', st: watchStatus });
  expect(s.app.flying).toBe(true);
  return s;
}

test('unplug_while_flying_keeps_video', async () => {
  const s = await flying();
  s.usb.unplug();
  expect(s.worker.sent).toContain('close');
  expect(s.app.state).toBe(AppState.NO_ADAPTER);
  expect(s.app.sheet).toBe('none');
  expect(s.app.video.pill.title).toBe('Adapter unplugged');
  // the radio's own status (closed now) does not replace the last one: it is replayed
  s.worker.emit({ ev: 'status', st: { mode: 'idle', open: false, pilots: [] } });
  expect(s.app.video.pill.title).toBe('Adapter unplugged');
  expect(s.app.video.antennas.map((a) => a.text)).toEqual(['lost', 'lost']);
});

test('replug_listed_returns_to_channel', async () => {
  const s = await flying();
  s.usb.unplug();
  s.worker.sent.length = 0;
  s.usb.replug(true);
  await vi.waitFor(() => expect(s.app.state).toBe(AppState.RUNNING));
  await vi.waitFor(() => expect(s.worker.sent).toContain('watch 5658000000 0'));
});

test('replug_not_listed_shows_connect', async () => {
  const s = await flying();
  s.usb.unplug();
  s.usb.replug(false);
  await vi.waitFor(() => expect(s.app.needsPick).toBe(true));
  expect(s.app.state).toBe(AppState.NO_ADAPTER);
  expect(s.app.sheet).toBe('none'); // still the video view, with a Connect button
});

test('unplug_during_usb3_switch_ignored', async () => {
  const s = setup({ replies: { usb3: 'Requested' } });
  const done = s.app.connect(false);
  await vi.waitFor(() => expect(s.app.state).toBe(AppState.SWITCHING));
  s.usb.unplug();
  expect(s.app.state).toBe(AppState.SWITCHING);
  expect(s.worker.sent).not.toContain('close');
  s.usb.replug();
  await done;
  expect(s.app.state).toBe(AppState.RUNNING);
});

test('unplug_not_flying_shows_the_card', async () => {
  const s = setup();
  await s.app.connect(false);
  s.worker.emit({ ev: 'status', st: { mode: 'idle', pilots: [] } });
  s.usb.unplug();
  expect(s.app.state).toBe(AppState.NO_ADAPTER);
  expect(s.app.sheet).toBe('card');
});

// ---- the final review's fixes ----
test('worker_error_is_fatal', async () => {
  const worker = fakeWorker();
  const radio = createRadio(worker);
  let fatal = null;
  radio.on('fatal', (m) => (fatal = m));
  worker.onerror({ message: 'import failed' });
  expect(fatal).toMatch(/import failed/);
});

test('status_silence_stops_the_view', async () => {
  vi.useFakeTimers();
  let t = 0;
  const worker = fakeWorker();
  const radio = createRadio(worker);
  const app = createApp({ radio, usb: fakeUsb(1), prefs: makePrefs(memory()), now: () => t });
  await app.connect(false);
  worker.emit({ ev: 'status', st: watchStatus });
  t = 1000; await vi.advanceTimersByTimeAsync(1000);
  expect(app.state).toBe(AppState.RUNNING); // 1 s: still fine
  t = 3000; await vi.advanceTimersByTimeAsync(2000);
  expect(app.state).toBe(AppState.ERROR);
  expect(app.errorTitle).toBe('The receiver stopped');
});

test('unplug_during_open_bails_quietly', async () => {
  let answerOpen;
  const s = setup({ replies: { open: () => ({ ok: true, text: 'USB 3' }) }, silent: ['open'] });
  s.worker.onCmd = (line) => { if (line === 'open') answerOpen = () => s.worker.emit({ ev: 'reply', cmd: 'open', ok: false, text: 'LIBUSB_ERROR_NO_DEVICE' }); };
  const done = s.app.connect(false);
  await vi.waitFor(() => expect(answerOpen).toBeTypeOf('function'));
  s.usb.unplug();
  expect(s.app.state).toBe(AppState.NO_ADAPTER);
  answerOpen();
  await done;
  expect(s.app.state).toBe(AppState.NO_ADAPTER); // not the error card: the unplug won
});

test('unplug_during_open_then_success_does_not_run', async () => {
  let answerOpen;
  const s = setup({ silent: ['open'] });
  s.worker.onCmd = (line) => { if (line === 'open') answerOpen = () => s.worker.emit({ ev: 'reply', cmd: 'open', ok: true, text: 'USB 3' }); };
  const done = s.app.connect(false);
  await vi.waitFor(() => expect(answerOpen).toBeTypeOf('function'));
  s.usb.unplug();
  answerOpen();
  await done;
  expect(s.app.state).toBe(AppState.NO_ADAPTER);
  expect(s.worker.sent).not.toContain('channels');
});
