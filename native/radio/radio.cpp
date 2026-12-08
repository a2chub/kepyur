// What both systems share: the adapter, the bank queue, the DSP thread's loop, the scan's steps, recording, status.
#include "radio.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <sstream>
#include <stdexcept>

#include "log.h"
#include "receiver.h"
#include "stream88xx.h"
#include "stream_cu.h"

#include <sys/resource.h>
#include <unistd.h>

namespace kp {

int64_t now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

double thread_cpu_s() {
  timespec ts{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}

void boost_thread(const char *what, int nice) {
#ifdef __APPLE__
  // macOS has no gettid and no per-thread nice (setpriority there is the whole process's): left as it is
  const int tid = 0;
  const int rc = -1;
#else
  const int tid = static_cast<int>(gettid());
  const int rc = setpriority(PRIO_PROCESS, tid, nice);
#endif
  KP_LOGI("radio: %s thread %d nice %d: %s", what, tid, nice, rc == 0 ? "ok" : "refused");
}

namespace {
constexpr double kStep = 20e6;  // analog scan: a hump up to ~13 MHz wide is fully inside some step's span
// The USB stream thread goes above the others: the chip gives up on a bank the host has not taken once the
// posted transfers are used up, while every queue after it holds far longer. With HDZero's two antennas on a
// Quest the threads here wait a fifth of their time for a core, and at equal priority the stream restarted 3-4
// times a minute.
constexpr int kUsbNice = -19;

std::string jstr(const std::string &s) {
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') o += '\\';
    if (static_cast<unsigned char>(c) < 0x20) continue;
    o += c;
  }
  return o + "\"";
}
}  // namespace

Radio::Radio(FrameSink frames) : _frames(std::move(frames)) {
#if KP_HDZ
  _on_cells = [this](const uint8_t *c, size_t n, int row0, int row1) { on_cells(c, n, row0, row1); };
#endif
}

Radio::~Radio() { close(); }

bool Radio::is_open() const {
  std::lock_guard<std::mutex> l(_m);
  return _open;
}

bool Radio::superspeed() const {
  std::lock_guard<std::mutex> l(_m);
  return _superspeed;
}

void Radio::open(int fd) {
  close();
  auto log = std::make_shared<Logger>();
  auto rx = std::make_unique<wsdr::Receiver>(log);
  wsdr::RxSettings s;
  s.freq = 5769e6;
  s.rate_sel = 1;  // 40 MS/s
  s.wide = true;
  s.agc = true;  // (the first tune sets the gain the system it is for wants)
#ifndef __EMSCRIPTEN__  // (WebUSB reads are queued from JavaScript; not tried there)
  // 31 ms of queued USB reads at 40 MS/s: on a loaded Quest 3S the stream thread is away > 8 ms a few times a
  // minute and the default 256 (10 ms) then missed the chip's deadline (2026-11-24)
  s.depth = 768;
#endif
  KP_LOGI("radio: opening adapter (%s)", fd >= 0 ? "Android fd" : "bus scan");
  rx->open(wsdr::kPid8812bu, s, -1, {}, fd);
  const auto caps = rx->caps();
  KP_LOGI("radio: %s, USB %s, fastest continuous rate %.1f MS/s", caps.chip.c_str(), caps.superspeed ? "3" : "2",
          wsdr::Receiver::rate_of(caps.min_rate_sel) / 1e6);
  if (!caps.superspeed) {
    // 40 MS/s does not stream on USB 2; open at a rate it can, so the stream still comes up for diagnostics
    s.rate_sel = caps.min_rate_sel;
    rx->set(s);
  }
  {
    std::lock_guard<std::mutex> l(_m);
    _superspeed = caps.superspeed;
    _gain_max = caps.gain_max;
    _gain_now = -1;
    _paths = caps.paths;
    _chip = caps.chip;
    _open = true;
    _mode = Mode::Idle;
    _mode_epoch++;
    _req_hz = s.freq;
    _req_rate = s.rate_sel;
    _fallback = false;
    _faults.clear();
    _dropped_at_watch = 0;
  }
  _fd = fd;
  _reopens = 0;
  _banks = 0;
  _dropped = 0;
  _ddropped = 0;
  for (auto &g : _usb_gaps) g = 0;
  _stop = false;
  _rx = std::move(rx);
#if KP_HDZ
  start_hdz();
#endif
  _dsp = std::thread([this] { dsp_loop(); });
  _decoder = std::thread([this] { decode_analog_loop(); });
  start_stream();
}

void Radio::start_stream() {
  _rx->start([this](const uint8_t *b, size_t n, const wsdr::BankMeta &m) {
    on_bank(b, n, m.seq, m.gen, m.fs, m.centre_hz, m.shift_hz);
  });
}

// On some USB 3 hosts (a Quest 3S; wifi-sdr FINDINGS, the C2H wedge) the chip's send path jams and no stream
// restart gets a packet out of it again: only a fresh bring-up does (about 1.6 s on the Quest). The receiver does
// this itself except with a granted fd (Android), which only its owner can open again.
bool Radio::reopen() {
  std::lock_guard<std::mutex> l(_rxm);
  if (_stop) return false;
  const auto t0 = now_ms();
  try {
    _rx->open(wsdr::kPid8812bu, _rx->settings(), -1, {}, _fd);
    start_stream();
  } catch (const std::exception &e) {
    KP_LOGE("radio: reopen failed: %s", e.what());
    return false;
  }
  _reopens++;
  KP_LOGI("radio: adapter reopened in %lld ms", (long long)(now_ms() - t0));
  return true;
}

void Radio::close() {
  _stop = true;
  _qcv.notify_all();
#if KP_HDZ
  _bcv.notify_all();  // (the DSP thread may be waiting for room in antenna B's queue)
#endif
  if (_rx) {
    std::lock_guard<std::mutex> l(_rxm);
    _rx->stop();
  }
  if (_dsp.joinable()) _dsp.join();
  _dqcv.notify_all();
  if (_decoder.joinable()) _decoder.join();
  {
    std::lock_guard<std::mutex> l(_dqm);
    _dq.clear();
  }
  _fe.reset();
#if KP_HDZ
  stop_hdz();
#endif
  for (FILE **f : {&_rec, &_rec_b})
    if (*f) std::fclose(*f), *f = nullptr;
  if (_rx) {
    _rx->close();
    _rx.reset();
    KP_LOGI("radio: closed");
  }
  std::lock_guard<std::mutex> l(_m);
  _open = false;
  _mode = Mode::Idle;
  std::lock_guard<std::mutex> q(_qm);
  _q.clear();
}

// Receiver stream thread: copy only.
void Radio::on_bank(const uint8_t *b, size_t n, uint64_t seq, uint32_t gen, double fs, double centre, double shift) {
  thread_local bool boosted = false;
  if (!boosted) {
    boosted = true;
    boost_thread("usb stream", kUsbNice);
  }
  // how long this thread went without a bank (they come every 0.2 ms): the chip's deadline is missed when it is
  // away for longer than the posted transfers last. Counted from 2, 5 and 8 ms; a restart's own gap is not.
  thread_local Clock::time_point last;
  thread_local uint32_t last_gen = ~0u;
  const auto t_now = Clock::now();
  if (gen == last_gen) {
    const double ms = std::chrono::duration<double, std::milli>(t_now - last).count();
    if (ms >= 2) _usb_gaps[ms >= 8 ? 2 : ms >= 5 ? 1 : 0]++;
  }
  last = t_now, last_gen = gen;
  std::vector<uint8_t> v;
  {
    std::lock_guard<std::mutex> l(_qm);
    if (!_pool.empty()) {
      v = std::move(_pool.back());
      _pool.pop_back();
    }
  }
  v.assign(b, b + n);
  {
    std::lock_guard<std::mutex> l(_qm);
    if (_q.size() >= _qcap) {
      _pool.push_back(std::move(_q.front().data));
      _q.pop_front();
      _dropped++;
    }
    _q.push_back(Bank{std::move(v), seq, gen, fs, centre, shift, t_now});
  }
  _banks++;
  _qcv.notify_one();
}

void Radio::tune(double hz, int rate_sel, Kind kind) {
  wsdr::RxSettings s = _rx->settings();
  s.freq = hz;
  s.rate_sel = rate_sel;
  s.wide = true;
  {
    std::lock_guard<std::mutex> l(_m);
    // (an analog scan step or survey, or a receiver without a gain range: the chip's AGC also when following)
    const bool follow = _gain_db >= kGainFollow && _mode == Mode::Watch && _gain_max > 0;
    s.agc = _gain_db < 0 || (_gain_db >= kGainAuto && kind == Kind::Analog && !follow);
    if (!s.agc) s.gain_db = _gain_db < kGainAuto ? _gain_db : kind == Kind::Analog ? _again.gain() : _agc.gain();
    _gain_now = s.agc ? -1 : s.gain_db;
  }
  _rx->set(s);
  std::lock_guard<std::mutex> l(_m);
  _req_hz = hz;
  _req_rate = rate_sel;
}

void Radio::scan(int systems, double prefer_hz, Kind prefer_kind) {
  std::lock_guard<std::mutex> l(_m);
  if (prefer_hz > 0) _resume_hz = prefer_hz, _resume_kind = prefer_kind;
  else if (_mode == Mode::Watch) _resume_hz = _watch_hz, _resume_kind = _watch_kind;
  else _resume_hz = 0;
  _scan_systems = systems & kBoth ? systems & kBoth : kBoth;
  _survey = false;
  _mode = Mode::Scan;
  _mode_epoch++;
}

void Radio::survey(double lo_hz, double hi_hz, double dwell_s) {
  std::lock_guard<std::mutex> l(_m);
  _survey = true;
  _survey_lo = lo_hz, _survey_hi = std::max(hi_hz, lo_hz), _survey_dwell = dwell_s;
  _resume_hz = 0;
  _mode = Mode::Scan;
  _mode_epoch++;
}

void Radio::watch(double hz, Kind kind) {
  std::lock_guard<std::mutex> l(_m);
  _watch_hz = hz;
  _watch_kind = KP_HDZ ? kind : Kind::Analog;
  _mode = Mode::Watch;
  _mode_epoch++;
}

void Radio::stream_test(int rate_sel, double seconds) {
  std::lock_guard<std::mutex> l(_m);
  _mode = Mode::Test;
  _mode_epoch++;
  _req_rate = rate_sel;
  _test_end_ms = static_cast<int64_t>(seconds * 1000);
}

void Radio::idle() {
  std::lock_guard<std::mutex> l(_m);
  _mode = Mode::Idle;
  _mode_epoch++;
}

void Radio::stop_scan() {
  std::lock_guard<std::mutex> l(_m);
  if (_mode != Mode::Scan) return;
  const Next n = next_watch(_pilots, _resume_hz, _resume_kind, _scan_t0_ms);
  KP_LOGI("scan: stopped at step %zu of %zu, %zu pilot(s) listed", _step, _plan.size(), _pilots.size());
  if (n.hz > 0) {
    _watch_hz = n.hz;
    _watch_kind = n.kind;
    _mode = Mode::Watch;
  } else {
    _mode = Mode::Idle;
  }
  _mode_epoch++;  // (so a step still in flight leaves the result alone)
}

void Radio::set_watch_rate(int rate_sel) {
  std::lock_guard<std::mutex> l(_m);
  _watch_rate = rate_sel;
  _fallback = false;
}

void Radio::set_gain(double db) {
  std::lock_guard<std::mutex> l(_m);
  _gain_db = db;
}

void Radio::set_comb(bool on) {
  std::lock_guard<std::mutex> l(_m);
  _comb = on;
}

void Radio::set_diversity(Diversity d) {
  std::lock_guard<std::mutex> l(_m);
  _div_req = d;
}

void Radio::record(double seconds, const std::string &prefix) {
  std::lock_guard<std::mutex> l(_m);
  _rec_req_s = seconds;
  _rec_req_prefix = prefix;
}

std::vector<Pilot> Radio::pilots() {
  std::lock_guard<std::mutex> l(_m);
  return _pilots;
}

uint64_t Radio::drops() const {
  uint64_t n = _dropped + _ddropped;
#if KP_HDZ
  n += _fdropped + _edropped;
#endif
  return n;
}

void Radio::dsp_loop() {
  boost_thread("dsp");
  Bank b;
  _load_t0_ms = now_ms();
  double cpu_t0 = thread_cpu_s();
  uint64_t faults = 0, fault_banks = ~0ull, reopen_banks = ~0ull;
  int reopens_in_a_row = 0;
  Kind kind = Kind::Analog;  // of the watch in hand
  // every stream fault's reason, as it happens (after a run of failed restarts only the last one is left).
  // True when this fault is a restart that failed: no bank since the fault before.
  const auto note_faults = [&](const wsdr::RxStatus &rs) {
    if (rs.restarts == faults) return false;
    const bool failed = _banks == fault_banks;
    faults = rs.restarts;
    fault_banks = _banks;
    KP_LOGW("radio: stream fault %llu: %s", (unsigned long long)faults, rs.last_fault.c_str());
    return failed;
  };
  while (!_stop) {
    bool idle;
    {
      std::unique_lock<std::mutex> l(_qm);
      _qcv.wait_for(l, std::chrono::milliseconds(200), [&] { return !_q.empty() || _stop; });
      idle = _q.empty();
      if (!idle) {
        b = std::move(_q.front());
        _q.pop_front();
      }
    }
    if (idle) {
      if (_stop) break;
      const wsdr::RxStatus rs = _rx->status();
      const bool failed = note_faults(rs);
#ifdef __EMSCRIPTEN__  // a reopen is not tried over WebUSB: as before, only a receiver that gave up ends the loop
      if (rs.running) continue;
      (void)failed, (void)reopen_banks, (void)reopens_in_a_row;
      KP_LOGE("radio: receiver stopped: %s", rs.error.c_str());
      break;
#else
      if (!failed && rs.running) continue;
      // a restart got nothing, or the receiver gave up: the jam above (or the adapter is gone, and reopen fails).
      // A Quest 3S has spells where every reopened stream jams again for minutes: stopping there left a dead
      // receiver until a replug, so it goes on for as long as the adapter opens, slower after three with no bank.
      reopens_in_a_row = _banks == reopen_banks ? reopens_in_a_row + 1 : 1;
      KP_LOGW("radio: stream jammed (%s): reopening the adapter", rs.last_fault.c_str());
      if (reopens_in_a_row > 3) {
        std::unique_lock<std::mutex> l(_qm);
        _qcv.wait_for(l, std::chrono::seconds(std::min(reopens_in_a_row - 3, 5)), [&] { return _stop.load(); });
        if (_stop) break;
      }
      if (!reopen()) {
        KP_LOGE("radio: receiver stopped: %s", rs.last_fault.c_str());
        break;
      }
      faults = 0, fault_banks = ~0ull, reopen_banks = _banks;
      _gen_seen = ~0u;  // the watch takes the new stream as a restart
      continue;
#endif
    }
    const auto t0 = Clock::now();
    Mode mode;
    uint64_t epoch;
    {
      std::lock_guard<std::mutex> l(_m);
      mode = _mode;
      epoch = _mode_epoch;
    }
    const bool fresh = epoch != _epoch_seen;
    _epoch_seen = epoch;
    if (fresh) {
      // a mode change: set the radio up for it (a new watch builds a new decoder)
      reset_analog();
#if KP_HDZ
      reset_hdz();
#endif
      _live = -1;
      _ants = 1;
      _ant_active = -1;
      _gen_seen = ~0u;
      _agc = GainControl(kGainStart, _gain_max);
      _again = GainControl(kGainStart, _gain_max, kAnalogGain);
      if (mode == Mode::Watch) {
        double hz;
        {
          std::lock_guard<std::mutex> l(_m);
          hz = _watch_hz;
          kind = _watch_kind;
          _faults.clear();
          _dropped_at_watch = drops();
        }
        int rate;
#if KP_HDZ
        if (kind == Kind::Hdz) rate = begin_watch_hdz();
        else
#endif
          rate = begin_watch_analog();
        KP_LOGI("radio: watch %.3f MHz as %s at %.0f MS/s", hz / 1e6, kind_name(kind),
                wsdr::Receiver::rate_of(rate) / 1e6);
        tune(hz, rate, kind);
        _live = static_cast<int>(kind);
      } else if (mode == Mode::Scan) {
        int systems;
        double lo, hi;
        {
          std::lock_guard<std::mutex> l(_m);
          systems = _scan_systems;
          _survey_now = _survey;
          lo = _survey_lo, hi = _survey_hi;
        }
        _plan.clear();
        _survey_sweep = 0;
        if (_survey_now) {  // steps of the analog scan's size, the first centred half a step above lo
          systems = 0;
          for (double c = lo + kStep / 2; c - kStep / 2 < hi; c += kStep) _plan.push_back({Kind::Analog, c, ""});
        }
        // HDZero's channels first: its eight steps are done in a third of a second
        if (KP_HDZ && (systems & kHdz))
          for (const auto &ch : kRaceband) _plan.push_back({Kind::Hdz, ch.second, ch.first});
        if (systems & kAnalog) {
          // the common analog bands first (A, B, E, F, R: 5645..5945), then the low band (L: 5362..5621)
          for (double c = 5652e6; c <= 5940e6; c += kStep) _plan.push_back({Kind::Analog, c, ""});
          for (double c = 5370e6; c <= 5630e6; c += kStep) _plan.push_back({Kind::Analog, c, ""});
        }
        _step = 0;
        _settle = -1;
        _scan_t0_ms = now_ms();
        KP_LOGI("radio: scan, %zu steps", _plan.size());
        if (_plan.empty()) scan_found({});  // (HDZero alone where it is not built: nothing to look at)
        else tune(_plan[0].hz, 1, _plan[0].kind);
      } else if (mode == Mode::Test) {
        int rate;
        {
          std::lock_guard<std::mutex> l(_m);
          rate = _req_rate;
          _test_result.clear();
        }
        _test_banks = _test_gaps = 0;
        _test_last_seq = 0;
        _test_t0_ms = 0;
        _test_fs = wsdr::Receiver::rate_of(rate);
        KP_LOGI("radio: stream test at %.1f MS/s", _test_fs / 1e6);
        tune(5769e6, rate, Kind::Analog);
      }
    }
    switch (mode) {
    case Mode::Watch:
#if KP_HDZ
      if (kind == Kind::Hdz) watch_hdz(b);
      else
#endif
        watch_analog(b);
      break;
    case Mode::Scan: handle_scan(b); break;
    case Mode::Test: handle_test(b); break;
    case Mode::Idle: break;
    }
    {
      std::lock_guard<std::mutex> l(_qm);
      if (_pool.size() < _qcap) _pool.push_back(std::move(b.data));
    }
    _busy_s += std::chrono::duration<double>(Clock::now() - t0).count();
    const int64_t t = now_ms();
    if (t - _load_t0_ms >= 1000) {
      note_faults(_rx->status());
      const double dt = (t - _load_t0_ms) / 1000.0, cpu = thread_cpu_s();
#if KP_HDZ
      tick_hdz(dt);
#endif
      std::lock_guard<std::mutex> l(_m);
      _load = _busy_s / dt;
      _cpu = (cpu - cpu_t0) / dt;
      cpu_t0 = cpu;
      _busy_s = 0;
      _load_t0_ms = t;
      tick_analog();
      if (++_status_ticks % 5 == 0 && _mode == Mode::Watch) {
#if KP_HDZ
        if (_watch_kind == Kind::Hdz) log_status_hdz();
        else
#endif
          log_status_analog();
      }
    }
  }
}

void Radio::handle_scan(Bank &b) {
  if (_step >= _plan.size()) return;
#if KP_HDZ
  if (_plan[_step].kind == Kind::Hdz) return scan_hdz(b);
#endif
  scan_analog(b);
}

Radio::ScanStep Radio::scan_next() {
  const ScanStep cur = _plan[_step++];
  // start the next retune now; the chip settles while this step is analysed
  if (_step < _plan.size()) {
    tune(_plan[_step].hz, 1, _plan[_step].kind);
    _settle = -1;
  }
  return cur;
}

void Radio::scan_found(const std::vector<Pilot> &found) {
  std::lock_guard<std::mutex> l(_m);
  merge_pilots(_pilots, found);
  if (_step < _plan.size() || _mode_epoch != _epoch_seen) return;  // (a mode asked for meanwhile stands)
  // the channel watched before the scan, not seen in it: off the air, not listed or resumed (a Stop keeps it)
  if (drop_gone(_pilots, _resume_hz, _resume_kind, _scan_systems, _scan_t0_ms)) {
    KP_LOGI("scan: %.0f MHz %s not seen again, dropped", _resume_hz / 1e6, kind_name(_resume_kind));
    _resume_hz = 0;
  }
  const Next n = next_watch(_pilots, _resume_hz, _resume_kind, _scan_t0_ms);
  KP_LOGI("scan: done, %zu pilot(s) listed%s", _pilots.size(), n.hz > 0 ? ", watching" : "");
  if (n.hz > 0) {
    _watch_hz = n.hz;
    _watch_kind = n.kind;
    _mode = Mode::Watch;
  } else {
    _mode = Mode::Idle;
  }
  _mode_epoch++;
}

size_t Radio::record_begin(const Bank &b, size_t ns, bool two) {
  // A format change can retune the sample rate. Each recording has one rate.
  if (_rec && b.fs != _rec_fs) {
    _rec_left = 0;
    record_wrote(0);
  }
  if (!_rec) {
    double secs;
    std::string prefix;
    {
      std::lock_guard<std::mutex> l(_m);
      secs = _rec_req_s;
      prefix = _rec_req_prefix;
      _rec_req_s = 0;
    }
    if (secs <= 0) return 0;
    _rec = std::fopen((prefix + ".cs16").c_str(), "wb");
    if (!_rec) {
      KP_LOGE("record: cannot open %s.cs16", prefix.c_str());
      return 0;
    }
    std::setvbuf(_rec, nullptr, _IOFBF, 1 << 20);
    if (two && !(_rec_b = std::fopen((prefix + "-b.cs16").c_str(), "wb"))) {
      KP_LOGE("record: cannot open %s-b.cs16", prefix.c_str());
      std::fclose(_rec);
      _rec = nullptr;
      return 0;
    }
    if (_rec_b) std::setvbuf(_rec_b, nullptr, _IOFBF, 1 << 20);
    _rec_prefix = prefix;
    _rec_left = static_cast<uint64_t>(secs * b.fs);
    _rec_samples = 0;
    _rec_fs = b.fs;
    _rec_centre = b.centre_hz;
    _rec_shift = b.shift_hz;
    KP_LOGI("record: %.1f s at %.0f MS/s -> %s.cs16", secs, b.fs / 1e6, prefix.c_str());
  }
  return std::min<uint64_t>(ns, _rec_left);
}

void Radio::record_wrote(size_t ns) {
  _rec_left -= ns;
  _rec_samples += ns;
  if (_rec_left > 0) return;
  std::fclose(_rec);
  _rec = nullptr;
  const int ants = _rec_b ? 2 : 1;
  if (_rec_b) std::fclose(_rec_b), _rec_b = nullptr;
  if (FILE *j = std::fopen((_rec_prefix + ".json").c_str(), "w")) {
    std::fprintf(j, "{\"format\":\"cs16\",\"sample_rate\":%.0f,\"centre_hz\":%.0f,\"shift_hz\":%.0f,\"samples\":%llu,"
                 "\"antennas\":%d,\"source\":\"kepyur watch\"}\n", _rec_fs, _rec_centre, _rec_shift,
                 (unsigned long long)_rec_samples, ants);
    std::fclose(j);
  }
  KP_LOGI("record: done, %llu samples -> %s.cs16", (unsigned long long)_rec_samples, _rec_prefix.c_str());
}

void Radio::handle_test(Bank &b) {
  if (std::fabs(b.fs - _test_fs) > 1) return;
  const int64_t t = now_ms();
  if (_test_t0_ms == 0) {
    _test_t0_ms = t;
    _test_last_seq = b.seq;
    _test_gen = b.gen;
    _test_runs = 1;
    KP_LOGI("test: first bank at %.1f MS/s (gen %u)", b.fs / 1e6, b.gen);
  } else if (b.gen != _test_gen) {
    _test_gen = b.gen;  // a stream restart (seq starts over): counted as a run, not as a gap
    _test_runs++;
    KP_LOGW("test: stream restarted (gen %u): %s", b.gen, _rx->status().last_fault.c_str());
  } else if (b.seq != _test_last_seq + 1) {
    _test_gaps++;
  }
  _test_last_seq = b.seq;
  _test_banks++;
  const double el = (t - _test_t0_ms) / 1000.0;
  const double expect = el * b.fs / wsdr::Stream8822b::kBankSamples;
  std::ostringstream o;
  o << "{\"rate_msps\":" << b.fs / 1e6 << ",\"seconds\":" << el << ",\"banks\":" << _test_banks
    << ",\"expected\":" << static_cast<uint64_t>(expect) << ",\"seq_gaps\":" << _test_gaps
    << ",\"stream_runs\":" << _test_runs
    << ",\"restarts\":" << _rx->status().restarts << ",\"queue_dropped\":" << _dropped.load()
    << ",\"done\":" << (el * 1000 >= _test_end_ms ? "true" : "false") << "}";
  std::lock_guard<std::mutex> l(_m);
  _test_result = o.str();
  if (el * 1000 >= _test_end_ms) {
    KP_LOGI("test: result %s", _test_result.c_str());
    _mode = Mode::Idle;
    _mode_epoch++;
  }
}

std::string Radio::status_json() {
  std::ostringstream o;
  wsdr::RxStatus rs;
  if (_rx) rs = _rx->status();
  const int64_t t = now_ms();
  std::lock_guard<std::mutex> l(_m);
  static const char *modes[] = {"idle", "scan", "watch", "test"};
  [[maybe_unused]] const bool hd = KP_HDZ && _watch_kind == Kind::Hdz;
  // the fallback is analog's alone
  const char *usb = _fallback && _watch_kind == Kind::Analog ? "fallback" : _faults.unstable(t) ? "unstable" : "ok";
  o << "{\"open\":" << (_open ? "true" : "false") << ",\"usb3\":" << (_superspeed ? "true" : "false")
    << ",\"chip\":" << jstr(_chip) << ",\"rx_state\":" << jstr(wsdr::rx_state_name(rs.state))
    << ",\"rx_error\":" << jstr(rs.error) << ",\"last_fault\":" << jstr(rs.last_fault)
    << ",\"mode\":\"" << modes[static_cast<int>(_mode)] << "\",\"freq_hz\":" << _req_hz
    << ",\"watch_hz\":" << _watch_hz << ",\"watch_kind\":\"" << kind_name(_watch_kind) << "\",\"fs\":" << rs.fs
    << ",\"banks\":" << _banks.load() << ",\"dropped\":" << _dropped.load()
    << ",\"decode_dropped\":" << _ddropped.load() << ",\"restarts\":" << rs.restarts
    << ",\"reopens\":" << _reopens.load() << ",\"usb_unstable\":" << (_faults.unstable(t) ? "true" : "false")
    << ",\"dsp_load\":" << _load << ",\"antennas\":" << _ants.load() << ",\"gain_db\":" << _gain_now
    << ",\"gain_auto\":" << (_gain_db >= kGainAuto ? "true" : "false") << ",\"gain_mode\":\""
    << (_gain_db >= kGainFollow ? "follow" : _gain_db >= kGainAuto ? "auto" : _gain_db < 0 ? "agc" : "fixed") << "\""
    << ",\"watch_msps\":" << (_mode == Mode::Watch ? wsdr::Receiver::rate_of(_req_rate) / 1e6 : 0)
    << ",\"fallback\":" << (_fallback ? "true" : "false");
  if (const int act = _ant_active; _mode == Mode::Watch && act >= 0) o << ",\"ant_active\":" << act;
  if (_mode == Mode::Scan) o << ",\"scan_step\":" << _step << ",\"scan_steps\":" << _plan.size();
  if (_mode == Mode::Watch) {
    // the same keys for both systems
#if KP_HDZ
    const WatchNow w = hd ? now_hdz() : now_analog();
#else
    const WatchNow w = now_analog();
#endif
    const auto *ch = nearest_channel(_watch_hz / 1e6);
    o << ",\"watch\":{\"kind\":\"" << kind_name(_watch_kind) << "\",\"mhz\":" << _watch_hz / 1e6
      << ",\"name\":" << jstr(ch ? ch->name : "") << ",\"locked\":" << (w.locked ? "true" : "false")
      << ",\"fps\":" << w.fps << ",\"bars\":" << w.bars << ",\"antennas\":" << _ants.load()
      << ",\"latency_ms\":" << w.latency_ms << ",\"load\":" << w.load
      << ",\"dropped\":" << drops() - _dropped_at_watch << ",\"usb\":\"" << usb << "\"}";
    // where the watch takes its carrier from (set_centre): Hz from the channel's own frequency
    o << ",\"centre\":{\"auto\":" << (_ctr_auto ? "true" : "false") << ",\"adj_hz\":" << _ctr_now.load() << "}";
  }
  // each system's own detail ("video" and what its pipeline measures), of the system watched last
#if KP_HDZ
  if (hd) status_hdz(o);
  else
#endif
    status_analog(o);
  o << ",\"test\":" << (_test_result.empty() ? "null" : _test_result);
  o << ",\"pilots\":[";
  for (size_t i = 0; i < _pilots.size(); i++) {
    const auto &p = _pilots[i];
    o << (i ? "," : "") << "{\"kind\":\"" << kind_name(p.kind) << "\",\"mhz\":" << p.hz / 1e6
      << ",\"name\":" << jstr(p.name) << ",\"std\":" << jstr(p.std_name) << ",\"bars\":" << p.bars();
    if (p.kind == Kind::Hdz) o << ",\"evm\":" << p.evm_db;
    else o << ",\"snr\":" << p.snr_db;
    o << ",\"age_s\":" << (t - p.seen_ms) / 1000 << "}";
  }
  o << "]}";
  return o.str();
}

}  // namespace kp
