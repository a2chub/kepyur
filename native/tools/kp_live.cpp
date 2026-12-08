// kp_live: kepyur's radio (scan / watch / stream test) on the desktop with the adapter plugged in; kp_sim is the
// same program against a recording played back as a tunable adapter (tools/sim_receiver.cpp).
//   kp_live --scan [analog|hdz|both]        scan for those systems (default both), then watch the best pilot
//   kp_live --watch 5769 [--kind analog|hdz]  watch one frequency (MHz) as that system (default analog), whether
//                                           or not anything is there
//   kp_live --test 1 60                     stream test: rate_sel (1 = 40 MS/s, 2 = 20 MS/s), seconds
//   kp_live --survey 5640 5940 [--dwell MS] --gain DB
//                                           sweep that range (MHz) again and again without decoding anything: one
//                                           JSON line per 20 MHz step on stderr with its spectrum (Radio::survey).
//                                           MS: how long each step is looked at (default 50). Without a fixed
//                                           gain the chip's AGC sets each step's level and steps do not compare
//   ... --antennas 2|best                   both of the adapter's antennas: combined, or the better one at a
//                                           time (default 1: antenna A)
//   ... --stop-after S                      end the scan after S seconds (watch what it found, else idle)
//   ... --retune S MHZ                      after S seconds, watch MHZ instead (the same kind)
//   ... --gain DB|auto|follow               fixed gain, each system's own way (the default: analog the chip's AGC,
//                                           HDZero following the level), or analog following the level too
//   ... --record SECONDS PREFIX             save the first SECONDS of the watch as PREFIX.cs16 + .json (two
//                                           antennas: + PREFIX-b.cs16), then stop
//   ... --strips [ROWS]                     the watched picture in strips as it is decoded (Radio::set_strips;
//                                           ROWS: HDZero's strip size in picture rows, 10 unless given);
//                                           --frames still writes whole pictures, each put together from its strips
//   ... --std auto|ntsc|pal                 analog: the video standard (auto: found from the line period)
//   ... --centre auto|KHZ                   where the watch takes its carrier from: the band's measured middle
//                                           (auto, the default), or the channel's frequency moved by KHZ
//   ... --comb                              analog: the comb filter (Radio::set_comb): one line later, no rainbow fringes
//   ... --smooth-lines                      analog: smooth lines (Radio::set_smooth_lines) instead of every line twice
//   ... --fields                            analog: each field as a picture of its own, its lines once each
//                                           (Radio::set_fields): 720 x 242 (NTSC) or 720 x 288 (PAL), half the rows
//                                           to draw and to read. Which field a picture is: --frame-headers, below
//   ... --commands                          read lines from stdin while running: "centre auto", "centre KHZ",
//                                           "std auto|ntsc|pal" (as the options above, in a running watch),
//                                           "smooth on|off"
//   ... --frames | ffplay -f rawvideo -pixel_format rgb0 -video_size 720x484 -framerate 60 -fflags nobuffer -i -
//                                           (HDZero: 960x720 or 720x540)
//   ... --format legacy|720p60|540p90|540p60|auto   HDZero format (legacy by default)
//   ... --frame-headers                     with --frames: 40 bytes before each picture, little-endian:
//                                             "KPFR", u16 version (1), u16 header bytes (40), u64 picture number
//                                             (from 0, one per picture written), u64 taken_ns, u64 written_ns,
//                                             u16 width, u16 height, u32 picture bytes (width x height x 4: R, G,
//                                             B, 0xff). taken_ns: when the samples that completed the picture
//                                             reached this computer (0: not known), written_ns: when this
//                                             header was written. Both on the clock a reader in another process
//                                             can read too: CLOCK_UPTIME_RAW on macOS (Python's time.monotonic
//                                             there), CLOCK_MONOTONIC elsewhere
//                                           With --fields every header is version 2, 48 bytes: the 40 above (u16
//                                           version 2, u16 header bytes 48; height is the picture's own, 242 or
//                                           288), then u8 field (1: the top field, whose row k is line 2k of the
//                                           2-field frame; 2: the bottom field, row k is line 2k + 1; 0: not a
//                                           field, a whole picture, as HDZero's are), u8 0, u16 lines of that
//                                           2-field frame (484 / 576; 0 when not a field), u32 0. Without --fields
//                                           the header is version 1 as it was
// Status JSON goes to stderr once a second.
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "log.h"
#include "radio.h"

using namespace kp;
static std::atomic<bool> g_stop{false};
// --commands: the lines read from stdin, for the main loop to carry out
static std::mutex g_cmd_m;
static std::vector<std::string> g_cmds;

// "auto", "ntsc" or "pal" as Radio::set_video_std's number; -1: none of them
static int parse_std(const std::string &v) { return v == "auto" ? 0 : v == "ntsc" ? 1 : v == "pal" ? 2 : -1; }

// "auto" or kHz, as Radio::set_centre takes them; false: neither
static bool parse_centre(const std::string &v, bool &automatic, double &offset_hz) {
  if (v == "auto") {
    automatic = true, offset_hz = 0;
    return true;
  }
  char *end = nullptr;
  const double khz = std::strtod(v.c_str(), &end);
  if (v.empty() || *end) return false;
  automatic = false, offset_hz = khz * 1e3;
  return true;
}

int main(int argc, char **argv) {
  std::string mode = "scan";
  double survey_lo = 0, survey_hi = 0, dwell_ms = 50;
  double mhz = 5769, secs = 60, rec_secs = 0, stop_after = -1, retune_s = -1, retune_mhz = 0, gain = Radio::kGainAuto;
  int systems = kBoth;
  Kind kind = Kind::Analog;
  const auto is_hdz = [](const std::string &v) { return v == "hdz" || v == "hdzero"; };
  std::string rec_prefix;
  int rate = 1;
#if KP_HDZ
  hdz::Format format = hdz::Format::Legacy;
#endif
  Diversity diversity = Diversity::One;
  bool frames = false, strips = false, frame_headers = false, commands = false, comb = false, smooth = false, fields = false;
  bool comb_chroma = false, fine_sync = false, click_repair = false, filter_tuned = false;
  int video_std = 0;
  bool centre_auto = true;
  double centre_hz = 0;
  int strip_rows = 0;
  for (int i = 1; i < argc; i++) {
    const std::string k = argv[i];
    if (k == "--scan") {
      mode = "scan";
      const std::string v = i + 1 < argc ? argv[i + 1] : "";
      if (v == "analog" || v == "both" || is_hdz(v)) systems = v == "analog" ? kAnalog : v == "both" ? kBoth : kHdz, i++;
    }
#if KP_HDZ
    else if (k == "--format" && i + 1 < argc) {
      if (!hdz::parse_format(argv[++i], format)) {
        std::fprintf(stderr, "unknown HDZero format %s\n", argv[i]);
        return 2;
      }
    }
#endif
    else if (k == "--kind" && i + 1 < argc) kind = is_hdz(argv[++i]) ? Kind::Hdz : Kind::Analog;
    else if (k == "--gain" && i + 1 < argc) {
      const std::string v = argv[++i];
      gain = v == "auto" ? Radio::kGainAuto : v == "follow" ? Radio::kGainFollow : std::atof(v.c_str());
    }
    else if (k == "--watch" && i + 1 < argc) { mode = "watch"; mhz = std::atof(argv[++i]); }
    else if (k == "--test" && i + 2 < argc) { mode = "test"; rate = std::atoi(argv[++i]); secs = std::atof(argv[++i]); }
    else if (k == "--stop-after" && i + 1 < argc) stop_after = std::atof(argv[++i]);
    else if (k == "--retune" && i + 2 < argc) { retune_s = std::atof(argv[++i]); retune_mhz = std::atof(argv[++i]); }
    else if (k == "--survey" && i + 2 < argc) {
      mode = "survey";
      survey_lo = std::atof(argv[++i]);
      survey_hi = std::atof(argv[++i]);
    } else if (k == "--dwell" && i + 1 < argc) dwell_ms = std::atof(argv[++i]);
    else if (k == "--frames") frames = true;
    else if (k == "--commands") commands = true;
    else if (k == "--std" && i + 1 < argc) {
      if ((video_std = parse_std(argv[++i])) < 0) {
        std::fprintf(stderr, "unknown video standard %s\n", argv[i]);
        return 2;
      }
    } else if (k == "--centre" && i + 1 < argc) {
      if (!parse_centre(argv[++i], centre_auto, centre_hz)) {
        std::fprintf(stderr, "--centre takes auto or kHz, not %s\n", argv[i]);
        return 2;
      }
    }
    else if (k == "--frame-headers") frame_headers = true;
    else if (k == "--comb") comb = true;
    else if (k == "--smooth-lines") smooth = true;
    else if (k == "--fields") fields = true;
    else if (k == "--comb-chroma") comb_chroma = true;
    else if (k == "--fine-sync") fine_sync = true;
    else if (k == "--click-repair") click_repair = true;
    else if (k == "--filter-tuned") filter_tuned = true;
    else if (k == "--strips") {
      strips = true;
      if (i + 1 < argc && std::atoi(argv[i + 1]) > 0) strip_rows = std::atoi(argv[++i]);
    }
    else if (k == "--antennas" && i + 1 < argc) {
      const std::string v = argv[++i];
      diversity = v == "best" ? Diversity::Best : v == "2" ? Diversity::Combine : Diversity::One;
    }
    else if (k == "--record" && i + 2 < argc) { rec_secs = std::atof(argv[++i]); rec_prefix = argv[++i]; }
    else if (k == "-v") set_log_debug(true);
    else {
      std::fprintf(stderr, "usage: kp_live [--scan [analog|hdz|both] [--stop-after SECONDS] | --watch MHZ [--kind analog|hdz] [--retune SECONDS MHZ] | --survey LO_MHZ HI_MHZ [--dwell MS] | --test RATE_SEL "
                           "SECONDS] [--format legacy|720p60|540p90|540p60|auto] [--antennas 1|2|best] [--gain DB|auto|follow] [--record SECONDS PREFIX] [--frames [--frame-headers]] [--strips [ROWS]] [--std auto|ntsc|pal] [--centre auto|KHZ] [--comb] [--smooth-lines] [--fields] [--comb-chroma] [--fine-sync] [--click-repair] [--filter-tuned] [--commands] [-v]\n");
      return 2;
    }
  }
  std::signal(SIGINT, [](int) { g_stop = true; });
  std::signal(SIGTERM, [](int) { g_stop = true; });
  std::signal(SIGPIPE, [](int) { g_stop = true; });
  uint64_t picture_no = 0;
  std::vector<uint8_t> pic;  // as a screen that draws only the lines a frame says are new (Frame::y0, y1)
  Radio radio([&](const Frame &f) {
    if (!frames || g_stop) return;
    const size_t rowb = static_cast<size_t>(f.width) * 4;
    pic.resize(rowb * f.height);
    std::memcpy(pic.data() + f.y0 * rowb, f.data + f.y0 * rowb, (f.y1 - f.y0) * rowb);
    if (f.y1 < f.height) return;  // (a picture's last strip, or all of it)
    if (frame_headers) {
      // The radio's times are std::chrono::steady_clock's. On macOS that clock also counts the time asleep, which
      // no other process's monotonic clock does: move both times onto the one named above.
      const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
#ifdef __APPLE__
      const double shift = clock_gettime_nsec_np(CLOCK_UPTIME_RAW) * 1e-9 - now;
#else
      const double shift = 0;
#endif
      const auto ns = [shift](double s) { return s > 0 ? static_cast<uint64_t>((s + shift) * 1e9 + 0.5) : 0; };
      uint8_t h[48] = {'K', 'P', 'F', 'R'};
      const int hbytes = fields ? 48 : 40;  // (version 2 with --fields: which field the picture is)
      const auto put = [&h](int at, uint64_t v, int bytes) {
        for (int i = 0; i < bytes; i++) h[at + i] = static_cast<uint8_t>(v >> (8 * i));
      };
      put(4, fields ? 2 : 1, 2), put(6, static_cast<uint64_t>(hbytes), 2), put(8, picture_no++, 8), put(16, ns(f.times.t_last), 8), put(24, ns(now), 8);
      put(32, static_cast<uint64_t>(f.width), 2), put(34, static_cast<uint64_t>(f.height), 2), put(36, pic.size(), 4);
      if (f.field >= 0) put(40, f.field == 1 ? 1 : 2, 1), put(42, static_cast<uint64_t>(2 * f.height), 2);
      std::fwrite(h, 1, static_cast<size_t>(hbytes), stdout);
    }
    std::fwrite(pic.data(), 1, pic.size(), stdout);
    std::fflush(stdout);
  });
  try {
    radio.open(-1);
  } catch (const std::exception &e) {
    std::fprintf(stderr, "open failed: %s\n", e.what());
    return 1;
  }
#if KP_HDZ
  radio.set_hdz_format(format);
#endif
  radio.set_diversity(diversity);
  radio.set_gain(gain);
  radio.set_strips(strips);
  radio.set_comb(comb);
  radio.set_smooth_lines(smooth);
  radio.set_fields(fields);
  radio.set_comb_chroma(comb_chroma);
  radio.set_analog_decoder(fine_sync, click_repair, filter_tuned);
  radio.set_video_std(video_std);
  radio.set_centre(centre_auto, centre_hz);
  if (commands)
    std::thread([] {  // (it only fills the list: the radio is the main loop's)
      std::string line;
      while (std::getline(std::cin, line)) {
        std::lock_guard<std::mutex> l(g_cmd_m);
        g_cmds.push_back(line);
      }
    }).detach();
  if (strip_rows) radio.set_hdz_strip_rows(strip_rows);
  if (rec_secs > 0) radio.record(rec_secs, rec_prefix);
  if (mode == "survey") {
    if (gain >= Radio::kGainAuto) std::fprintf(stderr, "survey: no --gain given: the chip's AGC sets each step's level, steps do not compare\n");
    radio.survey(survey_lo * 1e6, survey_hi * 1e6, dwell_ms / 1e3);
  } else if (mode == "scan") radio.scan(systems);
  else if (mode == "watch") radio.watch(mhz * 1e6, kind);
  else radio.stream_test(rate, secs);
  const auto t0 = std::chrono::steady_clock::now();
  for (int tick = 1; !g_stop; tick++) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::vector<std::string> cmds;
    {
      std::lock_guard<std::mutex> l(g_cmd_m);
      cmds.swap(g_cmds);
    }
    for (const std::string &c : cmds) {
      const size_t sp = c.find(' ');
      const std::string name = c.substr(0, sp), arg = sp == std::string::npos ? "" : c.substr(sp + 1);
      if (name == "std" && parse_std(arg) >= 0) radio.set_video_std(parse_std(arg));
      else if (name == "smooth" && (arg == "on" || arg == "off")) radio.set_smooth_lines(arg == "on");
      else if (name == "centre" && parse_centre(arg, centre_auto, centre_hz)) radio.set_centre(centre_auto, centre_hz);
      else std::fprintf(stderr, "command not understood: %s\n", c.c_str());
    }
    if (stop_after >= 0 && std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(stop_after)) {
      radio.stop_scan();
      stop_after = -1;
    }
    if (retune_s >= 0 && std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(retune_s)) {
      radio.watch(retune_mhz * 1e6, kind);
      retune_s = -1;
    }
    if (tick % 10) continue;
    const std::string st = radio.status_json();
    std::fprintf(stderr, "%s\n", st.c_str());
    if (mode == "test" && st.find("\"done\":true") != std::string::npos) break;
    // a recording: stop once its .json is there (written last)
    if (rec_secs > 0)
      if (FILE *j = std::fopen((rec_prefix + ".json").c_str(), "r")) {
        std::fclose(j);
        break;
      }
    if (mode == "test" && std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(secs + 30)) break;
  }
  radio.close();
  return 0;
}
