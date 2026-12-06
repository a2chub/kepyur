// Prefs.kt's keys and defaults over localStorage (kepyur.<key>), plus what a browser's storage can throw at it
import { test, expect } from 'vitest';
import { makePrefs } from './prefs.js';

function memory(init = {}) {
  const m = new Map(Object.entries(init));
  return { getItem: (k) => (m.has(k) ? m.get(k) : null), setItem: (k, v) => m.set(k, String(v)), removeItem: (k) => m.delete(k), m };
}

test('HDZero defaults to Legacy and persists each supported selection', () => {
  const s = memory(), p = makePrefs(s);
  expect(p.hdzFormat).toBe(0);
  for (let i = 0; i <= 4; ++i) {
    p.hdzFormat = i;
    expect(makePrefs(s).hdzFormat).toBe(i);
  }
  for (const v of [5, -1, 1.5, '4', null]) {
    p.hdzFormat = v;
    expect(p.hdzFormat).toBe(0);
  }
});

test('defaults', () => {
  const p = makePrefs(memory());
  expect([p.comb, p.diversity, p.readout, p.readoutPos, p.last, p.recent]).toEqual([false, 'combine', true, 'left', null, []]);
});

test('round_trip', () => {
  const s = memory();
  const p = makePrefs(s);
  p.comb = true; p.diversity = 'best'; p.readout = false; p.readoutPos = 'bottom';
  p.remember({ hz: 5658e6, kind: 1 });
  p.remember({ hz: 5695e6, kind: 0 });
  const q = makePrefs(s);
  expect([q.comb, q.diversity, q.readout, q.readoutPos]).toEqual([true, 'best', false, 'bottom']);
  expect(q.last).toEqual({ hz: 5695e6, kind: 0 });
  expect(q.recent).toEqual([{ hz: 5695e6, kind: 0 }, { hz: 5658e6, kind: 1 }]);
});

test('prefs_survive_throwing_storage', () => {
  const boom = () => { throw new Error('SecurityError'); };
  const p = makePrefs({ getItem: boom, setItem: boom, removeItem: boom });
  expect([p.comb, p.diversity, p.readout, p.readoutPos, p.last, p.recent]).toEqual([false, 'combine', true, 'left', null, []]);
  expect(() => { p.comb = true; p.remember({ hz: 5658e6, kind: 0 }); }).not.toThrow();
  expect(makePrefs(null).readout).toBe(true); // no storage at all
});

test('prefs_garbage_falls_back', () => {
  const p = makePrefs(memory({
    'kepyur.readout_pos': '"sideways"', 'kepyur.diversity': '"x"', 'kepyur.recent': '{not json',
    'kepyur.comb': '"yes"', 'kepyur.last_hz': '"abc"', 'kepyur.last_kind': '0',
  }));
  expect(p.readoutPos).toBe('left');
  expect(p.diversity).toBe('combine');
  expect(p.recent).toEqual([]);
  expect(p.comb).toBe(false);
  expect(p.last).toBeNull();
});

test('old_lastMhz_migrates_once', () => {
  const s = memory({ 'kepyur.lastMhz': '5800' });
  const p = makePrefs(s);
  expect(p.last).toEqual({ hz: 5800e6, kind: 0 });
  expect(s.m.has('kepyur.lastMhz')).toBe(false);
  // a later write wins over nothing left to migrate
  p.remember({ hz: 5658e6, kind: 1 });
  expect(makePrefs(s).last).toEqual({ hz: 5658e6, kind: 1 });
});

test('blocked_storage_property_is_no_storage', async () => {
  const { browserStorage } = await import('./prefs.js');
  // Chrome with site data blocked: reading localStorage itself throws
  const g = { get localStorage() { throw new DOMException('denied', 'SecurityError'); } };
  expect(browserStorage(g)).toBeNull();
  expect(makePrefs(browserStorage(g)).readout).toBe(true);
  const ls = { getItem: () => null };
  expect(browserStorage({ localStorage: ls })).toBe(ls);
});
