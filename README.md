# Kepyur

**Watch FPV video on your phone or Meta Quest, analog and HDZero, with a USB Wi-Fi adapter.**

![Scanning: live HDZero video on the left, the channels found so far on the right](docs/scanning.jpg)

<img src="docs/manual-tune.jpg" width="49%" alt="Tune manually: the channel grid, with recent channels on the left"> <img src="docs/settings.jpg" width="49%" alt="Settings: video options, each marked if it costs more CPU">

Plug a TP-Link Archer T4U v3 into your phone or headset, hit Scan, and Kepyur finds every analog and HDZero
video signal in the air and shows you the one you pick. Spectate a race, follow a friend's flight, or keep an
eye on your own quad, with no goggles and no receiver module.

## What it does

- **Analog and HDZero in one app.** One scan finds both: analog across the 5.8 GHz bands (NTSC and PAL, in
  colour) and HDZero on R1–R8 (960 × 720, with the pilot's OSD drawn over the picture).
- **Meta Quest 3 / 3S.** An immersive mode with the picture fixed in front of you like goggles, over black or
  your room (passthrough). Adjust the picture size and distance to taste.
- **Two antennas.** The adapter's two antennas are combined for a cleaner picture that holds through fades
  (Settings → Video → Diversity → Combine). Best is there if you want less CPU: it receives on the better
  antenna alone. For now the change from one antenna to the other is a bit rough on HDZero: the picture can
  glitch briefly when it switches.
- **Built for spectating.** Your last-used channels on the start screen, a manual tune grid, signal and
  latency at a glance, warning stripes at the screen's edges when the signal fades, and the last frame kept on screen after a
  signal loss, so you can see where the drone went down.
- **Low latency.** Measured and shown on screen: about 13 ms on a Quest 3S with HDZero.
- **In the browser too.** The [web version](https://gilankpam.github.io/kepyur/) runs the same receiver in
  Chrome or Edge on a computer, analog and HDZero, with the phone app's screens: a laptop ground station
  with nothing to install. It also works offline and can be installed as an app.

## What you need

- A supported **USB Wi-Fi adapter** (see below).
- An **Android phone** (Android 10 or newer, 64-bit) with a USB-C OTG adapter, or a **Meta Quest 3 / 3S**.

## Supported Wi-Fi adapters

| Adapter | USB ID | Status |
|---|---|---|
| TP-Link Archer T4U v3 | `2357:0115` | Tested |
| TP-Link Archer T3U | `2357:012d` | Tested |
| TP-Link Archer T3U Plus | `2357:0138` | Tested |
| Other RTL8812BU adapters with Realtek's own ID | `0bda:b812` | Should work, untested |

Have another USB 3 adapter that [devourer](https://github.com/OpenIPC/devourer) supports? It can be supported
too: [open an issue](https://github.com/gilankpam/kepyur/issues) with the adapter's name and USB ID.

## Get it

Download the latest APK from the [Releases page](https://github.com/gilankpam/kepyur/releases):

- `kepyur-vX.Y.Z-android.apk` for Android phones
- `kepyur-vX.Y.Z-quest.apk` for the Meta Quest 3 / 3S (sideload it with developer mode on)

Newer releases install over older ones. See what changed in the [changelog](CHANGELOG.md).

On the Quest, open the channel list and settings by pinching with your left hand, palm toward you, or by
pressing the left controller's ≡ button.

## Web version

**https://gilankpam.github.io/kepyur/**: plug the adapter into your computer, click Connect, and use your
monitor as the video receiver. Works in Chrome and Edge (Firefox and Safari have no WebUSB). It is the phone
app in a browser window: analog and HDZero (with its OSD), both antennas, the channel panel, manual tune,
Settings and the readout.

- **At the field without internet:** open the page once at home. After that it loads offline, and Chrome or
  Edge can install it as an app (the install icon in the address bar).
- **Keys:** `C` the channel list, `S` stats, `F` full screen, `Esc` closes. Move the mouse over the picture for
  Tune, Stats and Settings.
- **HDZero needs a fast enough computer** and a steady USB 3 link. Under Settings → Video → HDZero format,
  Legacy keeps the original 720p60 decoder at 40 MS/s. Nano 720 and 540p90 use the same rate. Narrow 540p60 uses
  20 MS/s. Auto tries to identify the format on the selected channel.
  [Format details and limitations](native/dsp/hdz/README.md#hdzero-format-selection). If yours can't keep up, the
  picture stutters and the readout and edges say so (dropped frames, "USB link unstable"). Analog is watched at
  20 MS/s, which leaves the link twice the time.

- **Windows:** swap the adapter's driver for WinUSB once with [Zadig](https://zadig.akeo.ie/) (Options → List All
  Devices → the adapter, e.g. "802.11ac NIC" with USB ID 2357 0115 → WinUSB → Replace Driver). The page walks
  you through it under "First time on Windows?". Untested so far: reports welcome (open the page with `?debug`
  and use Copy report).
- **Linux:** keep the `rtw88_8822bu` driver off the adapter and give your user access to it (a udev rule).
- **macOS:** nothing to set up.

## Known issues

- **Quest:** the picture freezes for about 2.5 s once every one to four minutes while the app restarts the
  adapter. How often depends on the USB-C adapter between the headset and the Wi-Fi adapter, so try another
  one or a shorter path.

## Building and technical notes

How it works, how to build it, and the measurements behind it are in [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).

The analog decoder's weak-signal work and comb filter are [fpvDROID](https://github.com/Auburn/fpvDROID)'s, a fork of
kepyur; its picture processing came from [Play RX](https://github.com/scerstt/PlayRX).

Kepyur stands on [wifi-sdr](https://github.com/snokvist/wifi-sdr) and [devourer](https://github.com/OpenIPC/devourer),
which turn the adapter's Wi-Fi chip into a software-defined radio.

## License

GPL-2.0 (wifi-sdr is GPL-2.0-only): see [LICENSE](LICENSE). The fonts included from other projects are listed
with their licenses in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

Kepyur is an independent project, not affiliated with or endorsed by HDZero, Divimath, TP-Link or Meta.
