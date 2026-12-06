// Prefs.kt over the browser's storage: kepyur.<key> = JSON. Best effort: a private window or blocked storage
// throws, and anything unreadable is the default.
import { pushRecent, encodeRecent, decodeRecent } from './channels.js';

/** Diversity as stored (anything unknown: combine); antennas2 is v0.0.1's Android switch (on = combine, off = best). */
export const diversityFrom = (stored, antennas2) => (stored === 'best' || (stored == null && antennas2 === false) ? 'best' : 'combine');

/** The browser's localStorage, or null: with site data blocked, even reading the property throws. */
export function browserStorage(g = globalThis) {
  try {
    return g.localStorage ?? null;
  } catch {
    return null;
  }
}

export function makePrefs(storage) {
  const read = (k) => {
    try {
      const v = storage?.getItem(`kepyur.${k}`);
      return v == null ? undefined : JSON.parse(v);
    } catch {
      return undefined;
    }
  };
  const write = (k, v) => {
    try {
      storage?.setItem(`kepyur.${k}`, JSON.stringify(v));
    } catch {}
  };
  const bool = (k, d) => (typeof read(k) === 'boolean' ? read(k) : d);

  // the old web page's last channel (MHz, analog), once
  const old = read('lastMhz');
  if (typeof old === 'number' && read('last_hz') === undefined) {
    write('last_hz', Math.round(old * 1e6));
    write('last_kind', 0);
  }
  if (old !== undefined) try { storage?.removeItem('kepyur.lastMhz'); } catch {}

  return {
    get hdzFormat() {
      const v = read('hdz_format');
      return Number.isInteger(v) && v >= 0 && v <= 4 ? v : 0;
    },
    set hdzFormat(v) { write('hdz_format', v); },
    get comb() { return bool('comb', false); },
    set comb(v) { write('comb', !!v); },
    /** "combine" | "best" */
    get diversity() { return diversityFrom(read('diversity') ?? null, null); },
    set diversity(v) { write('diversity', v); },
    get readout() { return bool('readout', true); },
    set readout(v) { write('readout', !!v); },
    /** "left" | "right" | "top" | "bottom" */
    get readoutPos() { const v = read('readout_pos'); return ['left', 'right', 'top', 'bottom'].includes(v) ? v : 'left'; },
    set readoutPos(v) { write('readout_pos', v); },
    get last() {
      const hz = read('last_hz'), kind = read('last_kind');
      return typeof hz === 'number' && (kind === 0 || kind === 1) ? { hz, kind } : null;
    },
    get recent() { const v = read('recent'); return typeof v === 'string' ? decodeRecent(v) : []; },
    remember(t) {
      write('recent', encodeRecent(pushRecent(this.recent, t)));
      write('last_hz', Math.round(t.hz));
      write('last_kind', t.kind);
    },
  };
}
