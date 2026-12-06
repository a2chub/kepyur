// kepyur web: the page's side of the radio. A dedicated worker (web/site/worker.js) hosts this module;
// kepyur's Radio (native/radio) runs on pthreads exactly as on Android and the desktop.
//
// Threads: Radio's own (USB stream, DSP, decode), a command thread, a 250 ms status tick and a 50 ms OSD poll are pthreads.
// libusb forwards their USB calls to the module's main thread (the worker's), which must never block: the
// exports below only queue work. Events and frames go to the worker with MAIN_THREAD_ASYNC_EM_ASM.
//
// Commands (one line of text each, as com.kepyur.app.Native), every one answered by a "reply" event:
//   usb3                       switch an 8812BU at USB 2 to USB 3 (it re-enumerates); text = wifi-sdr's result name
//   open                       bring the adapter up (~3 s); HDZero watches at 40 MS/s Wide or 20 MS/s Narrow
//   close | idle
//   scan SYSTEMS HZ KIND       scan (1 analog, 2 HDZero, 3 both), then watch the pilot at HZ/KIND if listed, ...
//   stop                       end a scan now
//   watch HZ KIND              tune and decode as KIND (0 analog, 1 HDZero)
//   channels                   text = the standard channels, [{"name":"R1","mhz":5658}, ...]
//   hdzformat 0..4             legacy / Nano 720 / 540p90 / 540p60 / auto
//   diversity 0|1|2            one / combine / best, from the next watch
//   comb 0|1                   NTSC chroma comb, from the next watch
//   watchrate 1|2              analog watch at 40 / 20 MS/s (?debug)
//   test RATE_SEL SECS         stream test (?debug)
// Events: "status" every 250 ms; "osd" (HDZero, cols, rows, cells) whenever the watched VTX's screen changes.
#include <emscripten.h>
#include <emscripten/threading.h>
#include <libusb.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "radio.h"
#include "spectrum.h"
#include "receiver.h"
#include "usbmode.h"

namespace {

std::unique_ptr<kp::Radio> g_radio;
std::mutex g_m;
std::condition_variable g_cv;
std::deque<std::string> g_cmds;
std::atomic<bool> g_frame_busy{false};
std::atomic<uint64_t> g_sent{0}, g_skipped{0};

void to_page(const std::string &json) {
  char *p = strdup(json.c_str());
  MAIN_THREAD_ASYNC_EM_ASM({ Module.onEvent(UTF8ToString($0)); _free($0); }, p);
}

std::string jstr(const std::string &s) {
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') o += '\\';
    if (static_cast<unsigned char>(c) < 0x20) continue;
    o += c;
  }
  return o + "\"";
}

void reply(const std::string &cmd, bool ok, const std::string &text) {
  to_page("{\"ev\":\"reply\",\"cmd\":" + jstr(cmd) + ",\"ok\":" + (ok ? "true" : "false") + ",\"text\":" +
          jstr(text) + "}");
}

// Decoder thread. One frame in flight to the worker (it draws it on the page's OffscreenCanvas, frees it and acks);
// the rest are skipped.
void on_frame(const kp::Frame &f) {
  if (g_frame_busy.exchange(true)) {
    g_skipped++;
    return;
  }
  const size_t px = static_cast<size_t>(f.width) * f.height;
  auto *p = static_cast<uint32_t *>(std::malloc(px * 4));
  const auto *s = reinterpret_cast<const uint32_t *>(f.data);
  for (size_t i = 0; i < px; i++) p[i] = s[i] | 0xff000000u;  // RGBX -> opaque RGBA
  g_sent++;
  // Date.now(): the same clock on every thread (performance.now() is per thread). worker.js frees p.
  MAIN_THREAD_ASYNC_EM_ASM({ Module.onFrame($0, $1, $2, $3); }, p, f.width, f.height, emscripten_date_now());
}

std::string port_path(libusb_device *d) {
  uint8_t ports[8];
  const int n = libusb_get_port_numbers(d, ports, 8);
  std::string s;
  for (int i = 0; i < n; i++) s += (i ? "." : "") + std::to_string(ports[i]);
  return s;
}

// The 8812BU enumerates at USB 2 after a plug; 40 MS/s scans need USB 3. Find the paired one and switch it.
std::string usb3() {
  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) != 0) return "Failed: libusb_init";
  libusb_device **list = nullptr;
  const ssize_t n = libusb_get_device_list(ctx, &list);
  int bus = -1, speed = 0;
  std::string port;
  for (ssize_t i = 0; i < n; i++) {
    libusb_device_descriptor dd{};
    if (libusb_get_device_descriptor(list[i], &dd) == 0 &&
        wsdr::realtek_pid(dd.idVendor, dd.idProduct) == wsdr::kPid8812bu) {
      bus = libusb_get_bus_number(list[i]);
      port = port_path(list[i]);
      speed = libusb_get_device_speed(list[i]);
      break;
    }
  }
  if (list) libusb_free_device_list(list, 1);
  libusb_exit(ctx);
  if (bus < 0) return "NotFound";
  if (speed >= LIBUSB_SPEED_SUPER) return "NotNeeded";
  std::string detail;
  const auto r = wsdr::request_usb3(wsdr::kPid8812bu, bus, port, &detail);
  return std::string(wsdr::usb3_switch_name(r)) + (detail.empty() ? "" : ": " + detail);
}

std::string channels_json() {
  std::string o = "[";
  for (const auto &c : kp::fpv_channels())
    o += std::string(o.size() > 1 ? "," : "") + "{\"name\":\"" + c.name + "\",\"mhz\":" +
         std::to_string(static_cast<int>(c.mhz)) + "}";
  return o + "]";
}

kp::Kind kind_of(int k) { return k == 1 ? kp::Kind::Hdz : kp::Kind::Analog; }

void run(const std::string &line) {
  std::istringstream in(line);
  std::string op;
  in >> op;
  // reads the command's numbers; false (and a "bad arguments" reply) if one is missing or not a number
  auto args = [&](auto &...v) {
    if ((in >> ... >> v)) return true;
    reply(op, false, "bad arguments");
    return false;
  };
  try {
    if (op == "usb3") {
      reply(op, true, usb3());
    } else if (op == "open") {
      g_radio->open(-1);
      reply(op, true, g_radio->superspeed() ? "USB 3" : "USB 2");
    } else if (op == "close") {
      g_radio->close();
      reply(op, true, "closed");
    } else if (op == "idle") {
      g_radio->idle();
      reply(op, true, "idle");
    } else if (op == "scan") {
      int systems = 0, kind = 0;
      double hz = 0;
      if (!args(systems, hz, kind)) return;
      g_radio->scan(systems, hz, kind_of(kind));
      reply(op, true, "scanning");
    } else if (op == "stop") {
      g_radio->stop_scan();
      reply(op, true, "stopped");
    } else if (op == "watch") {
      double hz = 0;
      int kind = 0;
      if (!args(hz, kind)) return;
      g_radio->watch(hz, kind_of(kind));
      reply(op, true, "watching");
    } else if (op == "channels") {
      reply(op, true, channels_json());
    } else if (op == "hdzformat") {
      int f = 0;
      if (!args(f)) return;
      if (f < 0 || f > int(hdz::Format::Auto)) return reply(op, false, "Unknown HDZero format");
      g_radio->set_hdz_format(hdz::Format(f));
      reply(op, true, hdz::format_name(hdz::Format(f)));
    } else if (op == "diversity") {
      int d = 0;
      if (!args(d)) return;
      g_radio->set_diversity(d == 2 ? kp::Diversity::Best : d == 1 ? kp::Diversity::Combine : kp::Diversity::One);
      reply(op, true, std::to_string(d));
    } else if (op == "comb") {
      int on = 0;
      if (!args(on)) return;
      g_radio->set_comb(on != 0);
      reply(op, true, on ? "on" : "off");
    } else if (op == "watchrate") {
      int r = 1;
      if (!args(r)) return;
      g_radio->set_watch_rate(r);
      reply(op, true, std::to_string(r));
    } else if (op == "test") {
      int r = 2;
      double secs = 20;
      if (!args(r, secs)) return;
      g_radio->stream_test(r, secs);
      reply(op, true, "stream test started");
    } else {
      reply(op, false, "unknown command");
    }
  } catch (const std::exception &e) {
    reply(op, false, e.what());
  }
}

// The watched HDZero VTX's OSD, to the page whenever it changes (Android polls Native.osd every 50 ms).
void osd_loop() {
  uint32_t last = 0;
  for (;;) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    hdz::Osd o;
    const uint32_t gen = g_radio->osd(o);
    if (gen == last) continue;
    last = gen;
    std::string j = "{\"ev\":\"osd\",\"gen\":" + std::to_string(gen) + ",\"cols\":" + std::to_string(o.cols) +
                    ",\"rows\":" + std::to_string(o.rows) + ",\"cells\":[";
    for (int r = 0; r < o.rows; r++)
      for (int c = 0; c < o.cols; c++) j += (r || c ? "," : "") + std::to_string(o.cell[r][c]);
    to_page(j + "]}");
  }
}

}  // namespace

extern "C" {

EMSCRIPTEN_KEEPALIVE void kp_init() {
  if (g_radio) return;
  g_radio = std::make_unique<kp::Radio>(on_frame);
  std::thread([] {
    for (;;) {
      std::unique_lock<std::mutex> l(g_m);
      g_cv.wait(l, [] { return !g_cmds.empty(); });
      const std::string c = std::move(g_cmds.front());
      g_cmds.pop_front();
      l.unlock();
      run(c);
    }
  }).detach();
  std::thread([] {
    for (;;) {
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
      to_page("{\"ev\":\"status\",\"t\":" + std::to_string(emscripten_date_now()) + ",\"sent\":" +
              std::to_string(g_sent.load()) + ",\"skipped\":" + std::to_string(g_skipped.load()) +
              ",\"st\":" + g_radio->status_json() + "}");
    }
  }).detach();
  std::thread(osd_loop).detach();
}

EMSCRIPTEN_KEEPALIVE void kp_cmd(const char *line) {
  {
    std::lock_guard<std::mutex> l(g_m);
    g_cmds.emplace_back(line);
  }
  g_cv.notify_one();
}

// The worker drew the last frame, display_ms after it was handed over (Radio::note_display).
EMSCRIPTEN_KEEPALIVE void kp_frame_ack(double display_ms) {
  if (g_radio && display_ms > 0) g_radio->note_display(display_ms);
  g_frame_busy = false;
}

}  // extern "C"
