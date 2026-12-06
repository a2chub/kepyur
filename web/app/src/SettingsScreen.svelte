<script>
  // SettingsScreen.kt: Video, Link status, About. Changes apply and save at once.
  import Sheet from './widgets/Sheet.svelte';
  import Toggle from './widgets/Toggle.svelte';
  import Segmented from './widgets/Segmented.svelte';
  import Button from './widgets/Button.svelte';
  import Icon from './widgets/Icon.svelte';
  import { AppState } from './lib/signal.js';
  let { app, debug = false, onback } = $props();

  let page = $state(0);
  let dev = $state(false);
  const PAGES = ['Video', 'Link status', 'About'];
  const modes = ['combine', 'best'];
  const positions = ['left', 'right', 'top', 'bottom'];
  const adapter = $derived(app.status ? `${app.status.chip || 'Adapter'} · USB ${app.status.usb3 ? 3 : 2}` : '');
  const build = typeof __BUILD__ === 'string' ? __BUILD__ : 'dev';
</script>

<Sheet title="Settings" {onback}>
  <nav>
    {#each PAGES as p, i}
      <button class:on={page === i} aria-current={page === i ? 'page' : undefined} onclick={() => (page = i)}><span class="bar"></span>{p}</button>
    {/each}
  </nav>
  <div class="scroll">
    {#if page === 0}
      <h2>Video</h2><p class="sub">Settings that cost CPU or add latency say so.</p>
      <div class="row">
        <div class="col"><div class="head"><b>Colour filter</b><span class="tag"><Icon name="chip" size={12} />More CPU</span></div>
          <p>Fewer rainbow fringes on fine detail and OSD text. Uses more CPU.</p></div>
        <Toggle label="Colour filter" checked={app.settings.comb} onchange={(v) => app.setPref('comb', v)} />
      </div>
      <div class="row">
        <div class="col"><div class="head"><b>Diversity</b><span class="tag"><Icon name="chip" size={12} />More CPU</span></div>
          <p>Combine adds both antennas (A and B) together: the steadiest picture through fades, more CPU. Best receives on the better one alone: less CPU.</p></div>
        <div class="w200"><Segmented options={['Combine', 'Best']} selected={Math.max(modes.indexOf(app.settings.diversity), 0)} label="Diversity"
          onselect={(i) => app.setPref('diversity', modes[i])} /></div>
      </div>
      <p class="sub foot">If the readout shows dropped frames, turn these off first.</p>
      <div class="row">
        <div class="col"><div class="head"><b>HDZero format</b></div>
          <p>Legacy uses 62 cells per unit. Nano 720 uses 56. 540p60 is Narrow. Auto checks the current channel and needs VTX status to identify Wide formats.</p>
          <div class="formats">
            <Segmented options={['Legacy', 'Nano 720', '540p90', '540p60', 'Auto']} selected={app.settings.hdzFormat} label="HDZero format"
              onselect={(i) => app.setPref('hdzFormat', i)} />
          </div>
        </div>
      </div>
    {:else if page === 1}
      <h2>Link status</h2><p class="sub">Channel · frequency, signal A and B, FPS and latency.</p>
      <div class="row">
        <div class="col"><div class="head"><b>Show on video</b></div><p>Shown on the video view at all times.</p></div>
        <Toggle label="Show link status on video" checked={app.settings.readout} onchange={(v) => app.setPref('readout', v)} />
      </div>
      <div class="row">
        <div class="col"><div class="head"><b>Position</b></div>
          <p>Left and right sit in the black bars beside a 4:3 picture, stacked. Top and bottom run along the screen edge in one line.</p></div>
        <div class="w300"><Segmented options={['Left', 'Right', 'Top', 'Bottom']} selected={Math.max(positions.indexOf(app.settings.readoutPos), 0)}
          label="Position" onselect={(i) => app.setPref('readoutPos', positions[i])} /></div>
      </div>
    {:else}
      <h2>About</h2>
      <div class="row"><div class="col"><div class="head"><b>Kepyur</b></div><p>Version</p></div><span class="mono">{build}</span></div>
      <div class="row">
        <div class="col"><div class="head"><b>Adapter</b></div><p class="mono2">{adapter}</p></div>
        {#if app.state === AppState.RUNNING}<span class="ready"><Icon name="check" size={18} />Ready</span>{/if}
      </div>
      <button class="dev" aria-expanded={dev} onclick={() => (dev = !dev)}>
        <span class="chev" class:open={dev}><Icon name="back" size={18} /></span>Developer tools
      </button>
      {#if dev}
        <div class="devbody">
          <div class="row">
            <div class="col"><div class="head"><b>USB test</b><span class="tag"><Icon name="warning" size={12} />Stops video</span></div>
              <p>Measures adapter throughput for bug reports. For developers.</p>
              {#if app.testLine}<p class="mono2">{app.testLine}</p>{/if}</div>
            <Button label="Run test" small disabled={app.testLine != null} onclick={() => app.startUsbTest()} />
          </div>
          {#if debug}
            <div class="row">
              <div class="col"><div class="head"><b>Analog watch rate</b></div><p>From the next watch. 20 MS/s is the default.</p></div>
              <div class="btns"><Button label="40 MS/s" small onclick={() => app.command('watchrate 1')} />
                <Button label="20 MS/s" small onclick={() => app.command('watchrate 2')} /></div>
            </div>
          {/if}
        </div>
      {/if}
    {/if}
  </div>
</Sheet>

<style>
  nav { width: 188px; flex: none; border-right: 1px solid var(--line); padding-top: 8px; display: flex; flex-direction: column; }
  nav button { height: 48px; display: flex; align-items: center; gap: 12px; border: 0; background: none; color: var(--text2);
    font: 500 15px var(--sans); cursor: pointer; padding: 0; text-align: left; }
  nav button.on { background: #1a222a; color: var(--text); font-weight: 600; }
  nav .bar { width: 3px; align-self: stretch; }
  nav .on .bar { background: var(--accent); }
  nav button:focus-visible { outline: 2px solid var(--accent); outline-offset: -2px; }
  .scroll { flex: 1; overflow-y: auto; padding: 12px 24px 16px; max-width: 900px; }
  h2 { margin: 0; font: 600 20px var(--sans); }
  .sub { margin: 3px 0 0; font: 400 13px var(--sans); color: var(--text3); }
  .sub.foot { margin-top: 12px; }
  .row { display: flex; align-items: center; gap: 16px; padding: 12px 0; border-bottom: 1px solid var(--row-line); }
  .col { flex: 1; min-width: 0; }
  .head { display: flex; align-items: center; gap: 8px; }
  .head b { font: 600 16px var(--sans); }
  .col p { margin: 5px 0 0; font: 400 13px/1.2 var(--sans); color: var(--text2); }
  .tag { display: inline-flex; align-items: center; gap: 4px; height: 22px; padding: 0 7px; border-radius: 6px; border: 1px solid var(--caution);
    color: var(--caution); font: 600 11px var(--mono); }
  .formats { margin-top: 8px; overflow-x: auto; }
  .formats :global(.seg) { min-width: 360px; }
  .w200 { width: 200px; flex: none; }
  .w300 { width: 300px; flex: none; }
  .mono { font: 600 15px var(--mono); color: var(--text2); }
  .mono2 { font: 400 12px var(--mono) !important; color: var(--text2); }
  .ready { display: inline-flex; align-items: center; gap: 6px; color: var(--accent); font: 600 14px var(--sans); }
  .dev { display: flex; align-items: center; gap: 8px; height: 52px; border: 0; background: none; color: var(--text2); font: 600 14px var(--sans); cursor: pointer; padding: 0; }
  .chev { display: grid; transform: rotate(180deg); transition: transform 150ms; }
  .chev.open { transform: rotate(-90deg); }
  .devbody { border: 1px solid var(--button-line); border-radius: 10px; padding: 0 14px; }
  .devbody .row:last-child { border-bottom: 0; }
  .btns { display: flex; gap: 8px; }
</style>
