<script>
  // ?debug: stream tests, idle, the live numbers and the log, and a report to copy (for bug reports)
  let { app } = $props();
  let prev = null;
  let msps = $state(0);
  $effect(() => {
    const s = app.raw;
    if (!s) return;
    const t = performance.now();
    if (prev && s.banks != null) msps = ((s.banks - prev.banks) * 8192) / ((t - prev.t) / 1000) / 1e6;
    prev = { banks: s.banks ?? 0, t };
  });
  const text = $derived.by(() => {
    app.logTick;
    const s = app.raw ?? {}, v = s.video ?? {};
    const build = typeof __BUILD__ === 'string' ? __BUILD__ : 'dev';
    return `build ${build}  ${navigator.userAgent.match(/(Chrome|Edg)\/[\d.]+/)?.[0] ?? ''}  isolated ${crossOriginIsolated}\n` +
      `state ${app.state}  open ${s.open}  usb3 ${s.usb3}  chip ${s.chip}  rx ${s.rx_state ?? ''} ${s.rx_error ?? ''}\n` +
      `mode ${s.mode}  fs ${((s.fs ?? 0) / 1e6).toFixed(0)} MS/s  watch ${s.watch_msps} MS/s${s.fallback ? ' (fallback)' : ''}\n` +
      (s.hdz_format ? `HDZero ${s.hdz_format}  VTX ${s.link?.format_code == null ? '-' : '0x' + s.link.format_code.toString(16)}  link packets ${s.link?.packets ?? 0}\n` : '') +
      `received ${msps.toFixed(2)} MS/s  banks ${s.banks}  dropped ${s.dropped}  decode_dropped ${s.decode_dropped}  restarts ${s.restarts}\n` +
      `last fault ${s.last_fault || '-'}\n` +
      `dsp ${(+s.dsp_load || 0).toFixed(2)}  decode ${(+s.decode_load || 0).toFixed(2)}  snr ${s.snr_db?.toFixed?.(1) ?? '-'} dB\n` +
      `video lock ${(100 * (v.lock || 0)).toFixed(1)} % ${v.std} colour ${v.colour} ${(v.fps || 0).toFixed(0)} fps  latency ${JSON.stringify(s.latency ?? {})}\n` +
      `frames sent ${s.sent ?? '-'} skipped ${s.skipped ?? '-'}  drawn ${app.painted?.n ?? '-'}/s  decode→drawn ${app.painted?.ms?.toFixed(1) ?? '-'} ms\n` +
      `test ${s.test ? JSON.stringify(s.test) : '-'}`;
  });
  const copy = () => navigator.clipboard?.writeText(`${text}\n\n${app.logLines().join('\n')}`);
</script>

<div class="debug">
  <div class="btns">
    <button onclick={() => app.command('test 2 20')}>Test 20 MS/s 20 s</button>
    <button onclick={() => app.command('test 1 20')}>Test 40 MS/s 20 s</button>
    <button onclick={() => app.command('idle')}>Idle</button>
    <button onclick={copy}>Copy report</button>
  </div>
  <pre>{text}</pre>
  <pre class="log">{(app.logTick, app.logLines().slice(-40).reverse().join('\n'))}</pre>
</div>

<style>
  .debug { position: fixed; left: 8px; bottom: 8px; max-width: min(720px, calc(100vw - 16px)); max-height: 45vh; overflow: auto; z-index: 40;
    background: rgb(4 6 8 / 88%); border: 1px solid var(--line); border-radius: 10px; padding: 8px; font: 400 11px/1.35 var(--mono); color: var(--text2); }
  .btns { display: flex; gap: 6px; flex-wrap: wrap; }
  button { font: 500 11px var(--mono); background: var(--raised); color: var(--text); border: 1px solid var(--button-line); border-radius: 6px; padding: 4px 8px; cursor: pointer; }
  pre { margin: 6px 0 0; white-space: pre-wrap; }
  .log { color: var(--text3); max-height: 12em; overflow: auto; }
</style>
