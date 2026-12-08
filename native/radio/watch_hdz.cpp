// The HDZero half of the radio: its watch (resampler on the DSP thread, then the front-end, equalizer and decode
// threads) and its scan step (the decoder's lock test on a channel). Copied from kepyur-hd's radio.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>

#include "blocks.h"
#include "cores.h"
#include "log.h"
#include "radio.h"
#include "receiver.h"
#include "stream_cu.h"
#include "tables.h"

namespace kp {

namespace {
constexpr double kScanCapture = 0.03; // s of IQ per scan step: the decoder's lock-on reads ~10 ms, then tracks
constexpr int kGainBanks = 488;       // the gain controller's stretch: 100 ms
constexpr int kAvgCycles = 8;         // scattered-pilot cycles the front end's channel estimate averages
// Latency's fixed part, ms: the mean age of `rows` picture rows when the equalizer gives them out together (a
// whole frame, or a strip). Half of their share of the symbols a frame's picture takes (its first 17 are the
// header: FrontEnd::equalize_symbol), and the symbols it waits for after their last before that one is equalized
// (FrontEnd: look_ = half the channel window - 1).
double rows_age_ms(int rows, const hdz::PictureLayout &p) {
  return ((p.symbols - 17) * rows / double(p.rows()) / 2 + (4 * kAvgCycles / 2 - 1)) * hdz::T / (p.msps * 1e3);
}
float ms_between(Radio::Clock::time_point a, Radio::Clock::time_point b) {
  return std::chrono::duration<float, std::milli>(b - a).count();
}

// One bank of LA words -> int16 I, Q as wsdr_probe writes .cs16 (the LA value x 16): what the decoder was checked on.
void unpack16(const std::vector<uint8_t> &data, std::vector<int16_t> &out) {
  const size_t ns = data.size() / 8;
  out.resize(2 * ns);
  const uint8_t *p = data.data();
  for (size_t i = 0; i < ns; i++) {
    uint64_t w;
    std::memcpy(&w, p + 8 * i, 8);
    out[2 * i] = static_cast<int16_t>(wsdr::la_i(w) * 16);
    out[2 * i + 1] = static_cast<int16_t>(wsdr::la_q(w) * 16);
  }
}

// The same with path B beside it: the 8812BU's word carries both antennas (wifi-sdr stream_cu.h).
void unpack16b(const std::vector<uint8_t> &data, std::vector<int16_t> &a, std::vector<int16_t> &b) {
  const size_t ns = data.size() / 8;
  a.resize(2 * ns), b.resize(2 * ns);
  const uint8_t *p = data.data();
  for (size_t i = 0; i < ns; i++) {
    uint64_t w;
    std::memcpy(&w, p + 8 * i, 8);
    a[2 * i] = static_cast<int16_t>(wsdr::la_i(w) * 16);
    a[2 * i + 1] = static_cast<int16_t>(wsdr::la_q(w) * 16);
    b[2 * i] = static_cast<int16_t>(wsdr::path_b_i(w, false) * 16);
    b[2 * i + 1] = static_cast<int16_t>(wsdr::path_b_q(w, false) * 16);
  }
}
}  // namespace

void Radio::start_hdz() {
  _fdropped = 0;
  _edropped = 0;
  {
    std::lock_guard<std::mutex> l(_bm);
    _b_quit = false;
  }
  _dsp_b = std::thread([this] { resample_b_loop(); });
  _frontend = std::thread([this] { frontend_loop(); });
  _equalizer = std::thread([this] { equalize_loop(); });
  _hdecoder = std::thread([this] { decode_hdz_loop(); });
}

void Radio::stop_hdz() {
  {
    std::lock_guard<std::mutex> l(_bm);
    _b_quit = true;
  }
  _bcv.notify_all();
  if (_dsp_b.joinable()) _dsp_b.join();
  _fqcv.notify_all();
  if (_frontend.joinable()) _frontend.join();
  {
    std::lock_guard<std::mutex> l(_fqm);
    _fq.clear();
  }
  _eqcv.notify_all();
  if (_equalizer.joinable()) _equalizer.join();
  {
    std::lock_guard<std::mutex> l(_eqm);
    _eq.clear();
  }
  _hdqcv.notify_all();
  if (_hdecoder.joinable()) _hdecoder.join();
  {
    std::lock_guard<std::mutex> l(_hdqm);
    _hdq.clear();
  }
  _rs.reset();
  std::lock_guard<std::mutex> l(_bm);
  _bq.clear();
}

// A mode change: what is on its way through the pipeline is of the watch before.
void Radio::reset_hdz() {
  ++_watch_id;
  _probe = {};
  _probe_a.clear();
  _probe_b.clear();
  _next_probe = 0;
  _rs.reset();
  _lv_power = _lv_power_b = 0;
  _lv_banks = 0;
  {
    std::scoped_lock l(_bm, _fqm);
    for (auto &f : _bq) _bpool.push_back(std::move(f.iq_b)), recycle(f);
    _bq.clear();
    for (auto &f : _fq) recycle(f);
    _fq.clear();
  }
  {
    std::lock_guard<std::mutex> l(_eqm);
    for (auto &e : _eq) _epool.push_back(std::move(e.syms));
    _eq.clear();
  }
  {
    std::lock_guard<std::mutex> l(_hdqm);
    for (auto &c : _hdq) _hdpool.push_back(std::move(c.cells));
    _hdq.clear();
  }
}

void Radio::set_hdz_format(hdz::Format format) {
  std::lock_guard<std::mutex> l(_m);
  if (_format_req == format) return;
  _format_req = format;
  if (_mode == Mode::Watch && _watch_kind == Kind::Hdz) ++_mode_epoch;
}

int Radio::begin_watch_hdz() {
  std::lock_guard<std::mutex> l(_m);
  _auto_format = _format_req == hdz::Format::Auto;
  _format = _auto_format ? hdz::Format::Legacy : _format_req;
  _link_seen = 0;
  _vstat = {};
  _last_frame_ms = -1;
  _osd = {}, _osd_gen++;
  for (auto &v : _hlat) v = 0;
  return _format == hdz::Format::Narrow60 ? 2 : 1;
}

// Only the DSP thread changes the active layout. Reuse the USB stream for
// Wide -> Wide changes. A fade alone must never change the mode or channel.
bool Radio::detect_hdz(const Bank &b, double hz) {
  const int64_t t = now_ms();
  hdz::Format next = _format;
  bool recent;
  {
    std::lock_guard<std::mutex> l(_m);
    if (_mode_epoch != _epoch_seen) return false;
    recent = _link_seen && t - _link_seen < 500;
    if (recent && _osd.format_count >= 2)
      next = hdz::status_format(_osd.status[0]).value_or(_format);
  }
  if (recent) {
    _probe = {};
    _probe_a.clear();
    _probe_b.clear();
  } else if (t >= _next_probe) {
    if (b.seq != _probe_seq + 1 && !_probe_a.empty()) {
      _probe_a.clear();
      _probe_b.clear();
    }
    _probe_seq = b.seq;
    const size_t n = std::min(2 * hdz::BandProbe::PAIRS - _probe_a.size(), _hiq.size());
    _probe_a.insert(_probe_a.end(), _hiq.begin(), _hiq.begin() + n);
    if (_two || _best) _probe_b.insert(_probe_b.end(), _hiq_b.begin(), _hiq_b.begin() + n);
    if (_probe_a.size() == 2 * hdz::BandProbe::PAIRS) {
      next = _probe.check(_format, _probe_a.data(), _probe_b.empty() ? nullptr : _probe_b.data());
      _probe_a.clear();
      _probe_b.clear();
      _next_probe = t + 250;
    }
  }
  if (next == _format) return false;
  const bool retune = hdz::picture(next).msps != hdz::picture(_format).msps;
  KP_LOGI("radio: HDZero auto %s -> %s (%s)", hdz::format_name(_format), hdz::format_name(next),
          recent ? "VTX status" : "cyclic prefix");
  reset_hdz();
  {
    std::lock_guard<std::mutex> l(_m);
    _format = next;
    _osd = {}, ++_osd_gen;
    _vstat = {};
    _link_seen = 0;
    _last_frame_ms = -1;
  }
  if (retune) tune(hz, next == hdz::Format::Narrow60 ? 2 : 1, Kind::Hdz);
  return true;
}

void Radio::tick_hdz(double dt) {
  double busy_b, cpu_b;
  {
    std::lock_guard<std::mutex> l(_bm);
    busy_b = _b_busy_s, cpu_b = _b_cpu_s;
    _b_busy_s = 0;
  }
  std::lock_guard<std::mutex> l(_m);
  _load_b = busy_b / dt;
  _cpu_b = (cpu_b - _cpu_b_t0) / dt;
  _cpu_b_t0 = cpu_b;
}

void Radio::watch_hdz(Bank &b) {
  const auto t_in = Clock::now();
  double req;
  bool bad;  // nothing locked, or locked beside the carrier (reads noise: no link packets)
  const int64_t t_ms = now_ms();
  {
    std::lock_guard<std::mutex> l(_m);
    req = _req_hz;
    bad = !_vstat.locked || (_vstat.evm_db > -12 && (!_link_seen || t_ms - _link_seen > 1500));
  }
  // ignore banks from before the retune
  const auto &p = hdz::picture(_format);
  if (std::fabs(b.centre_hz + b.shift_hz - req) > 1e3 || b.fs != p.input_msps() * 1e6) return;
  if (!_rs) {  // a new watch: measure where its carrier is before anything else
    _ctr_adj = 0, _ctr_t = 0, _ctr_try = 0;
    _ce = std::make_unique<hdz::CentreEstimate>(b.fs, 889.0 * p.msps * 1e6 / 1024);
    _ctr_was_auto = true;
  }
  // set_centre: not automatic, the carrier is taken where it was asked for and nothing is read
  const bool ctr_auto = _ctr_auto;
  if (!ctr_auto) {
    _ctr_adj = _ctr_manual;
    _ce.reset();
  } else if (!_ctr_was_auto) {  // automatic again: read it afresh
    _ctr_adj = 0, _ctr_t = 0, _ctr_try = 0;
    _ce = std::make_unique<hdz::CentreEstimate>(b.fs, 889.0 * p.msps * 1e6 / 1024);
  }
  _ctr_was_auto = ctr_auto;
  _ctr_now = _ctr_adj;
  const double shift = b.shift_hz + _ctr_adj;
  if (!_rs || shift != _rs_shift) {
    // the carrier sits at shift_hz (requested - hardware centre) in the samples, plus what was measured
    _rs = std::make_unique<hdz::Resampler>(shift, p.msps, p.input_msps());
    _rs_shift = shift;
    _watch_id++;
    bool two, best, asked;
    {
      std::lock_guard<std::mutex> l(_m);
      asked = _div_req != Diversity::One;
      two = _div_req == Diversity::Combine && _paths >= 2;
      best = _div_req == Diversity::Best && _paths >= 2;
    }
    if (asked && !two && !best) KP_LOGW("radio: one antenna (the adapter has one path)");
    _rs->remove_dc();  // the adapter's offset is taken out (resample.h); B's side: resample_b_loop
    // (Best: the selector takes each antenna's own offset out before the one resampler)
    _two = two;
    _best = best;
    _sel = hdz::AntennaSelect(p.input_msps());
    _fe_locked = false, _fe_reading = 0;
    _ants = two || best ? 2 : 1;
    _ant_active = best ? 0 : -1;
    _lv_power = _lv_power_b = 0;
    _lv_banks = 0;
    KP_LOGI("radio: watching, carrier at %+.3f MHz of the centre %.1f MHz, %s", shift / 1e6, b.centre_hz / 1e6,
            two ? "two antennas, combined" : best ? "two antennas, the better one at a time" : "one antenna");
  } else if (b.gen != _gen_seen) {
    // same settings: keep the front end; it re-locks onto the restarted stream within a frame
    std::string why;
    if (_rx) why = _rx->status().last_fault;
    KP_LOGW("radio: stream restarted (gen %u, %s), front end keeps going", b.gen, why.c_str());
    std::lock_guard<std::mutex> l(_m);
    _faults.add(now_ms());
  }
  if (b.gen != _gen_seen) {
    _probe = {};
    _probe_a.clear();
    _probe_b.clear();
  }
  _gen_seen = b.gen;
  if (_two || _best) unpack16b(b.data, _hiq, _hiq_b);
  else unpack16(b.data, _hiq);
  // Debug recording: the watched IQ as .cs16 (int16 I, Q = LA value x 16), whole banks, each antenna as it came
  // (hdz_replay REC.cs16 --b REC-b.cs16 lines B up itself).
  if (const size_t ns = record_begin(b, _hiq.size() / 2, _two || _best)) {
    std::fwrite(_hiq.data(), 4, ns, _rec);
    if (_rec_b) std::fwrite(_hiq_b.data(), 4, ns, _rec_b);
    record_wrote(ns);
  }
  // read the band's middle (centre.h) at the start of a watch, and again while nothing good is locked.
  if (!bad) _ctr_try = 0;
  else if (ctr_auto && !_ce && t_ms - _ctr_t > 2500) _ce = std::make_unique<hdz::CentreEstimate>(b.fs, 889.0 * p.msps * 1e6 / 1024);
  if (_ce) {
    _ce->push(_hiq.data(), _hiq.size() / 2);
    if (_ce->done()) {
      const auto c = _ce->carrier_hz();
      _ce.reset();
      _ctr_t = t_ms;
      static constexpr double kStart[] = {hdz::CentreEstimate::kBiasHz, -80e3, 40e3};  // the first, then to its sides
      if (!c) KP_LOGW("radio: centre: no band of this format's width in the samples");
      else {
        const double adj = std::round((*c + kStart[_ctr_try % 3] - b.shift_hz) / 1e3) * 1e3;
        if (std::fabs(adj) > 600e3) KP_LOGW("radio: centre: band at %+.0f kHz of the channel, too far to be it", adj / 1e3);
        else if (std::fabs(adj - _ctr_adj) > 15e3) {
          KP_LOGI("radio: centre: band's middle %+.0f kHz of the channel (try %d), starting there", (*c - b.shift_hz) / 1e3, _ctr_try);
          _ctr_adj = adj;  // the next bank rebuilds the resampler and the front end
        }
        _ctr_try++;
      }
    }
  }
  if (_spec_on < 0) _spec_on = std::getenv("KP_SPECTRUM") != nullptr;
  if (_spec_on) {  // for tools/viewer
    if (!_spec && t_ms - _spec_t >= 100) _spec = std::make_unique<hdz::CentreEstimate>(b.fs, 0, 16), _spec_t = t_ms;
    if (_spec) {
      _spec->push(_hiq.data(), _hiq.size() / 2);
      if (_spec->done()) {
        const auto db = _spec->db(512);
        std::string o = "{\"spectrum\":{\"centre_hz\":" + std::to_string(int64_t(b.centre_hz)) + ",\"fs\":" + std::to_string(int64_t(b.fs)) +
                        ",\"start_hz\":" + std::to_string(int64_t(shift)) + ",\"db\":[";
        char v[16];
        for (size_t i = 0; i < db.size(); i++) std::snprintf(v, sizeof v, i ? ",%.1f" : "%.1f", db[i]), o += v;
        o += "]}}\n";
        std::fputs(o.c_str(), stderr);
        _spec.reset();
      }
    }
  }
  if (_auto_format && detect_hdz(b, req)) return;
  gain_bank();
  if (_best) {  // one antenna from here on: the one in use, as the front end reads it now (select.h)
    _sel.process(_hiq.data(), _hiq_b.data(), _hiq.size() / 2, _fe_locked, _fe_reading);
    _ant_active = _sel.active();
  }
  std::vector<std::complex<float>> y;
  {
    std::lock_guard<std::mutex> l(_fqm);
    if (!_fpool.empty()) {
      y = std::move(_fpool.back());
      _fpool.pop_back();
    }
  }
  const size_t pairs = _hiq.size() / 2;
  y.resize(_rs->capacity(pairs));
  y.resize(_rs->process(_hiq.data(), pairs, y.data()));
  FBlock blk{std::move(y), {}, {}, _watch_id, _format, _rs_shift, {b.t, t_in}};
  if (_two) {  // on to antenna B's resampler (resample_b_loop), which queues it for the front end
    {
      std::unique_lock<std::mutex> l(_bm);
      _bcv.wait(l, [&] { return _bq.size() < kBQueue || _stop; });
      blk.iq_b = std::move(_hiq_b);
      if (!_bpool.empty()) {
        _hiq_b = std::move(_bpool.back());
        _bpool.pop_back();
      }
      _bq.push_back(std::move(blk));
    }
    _bcv.notify_all();
    return;
  }
  queue_block(blk);
}

void Radio::queue_block(FBlock &blk) {
  {
    std::lock_guard<std::mutex> l(_fqm);
    if (_fq.size() >= kFrontEndQueue) {  // the front end is behind: drop the oldest block (it re-locks), never wait
      recycle(_fq.front());
      _fq.pop_front();
      _fdropped++;
    }
    blk.ts[2] = Clock::now();
    _fq.push_back(std::move(blk));
  }
  _fqcv.notify_one();
}

void Radio::recycle(FBlock &f) {
  if (_fpool.size() >= 2 * kFrontEndQueue) return;
  _fpool.push_back(std::move(f.y));
  if (f.y_b.capacity()) _fpool.push_back(std::move(f.y_b));
}

// Antenna B's half of handle_watch: each block's bank of B through the delay and B's resampler, then the block to
// the front end's queue. A's resampler and this one are built for the same watch and see the same banks, so the two
// halves of a block come out the same length.
void Radio::resample_b_loop() {
  boost_thread("dsp b");
  std::unique_ptr<hdz::Resampler> rs;
  hdz::AntennaPrep prep;
  uint64_t watch = 0;
  std::unique_lock<std::mutex> l(_bm);
  for (;;) {
    _bcv.wait(l, [&] { return !_bq.empty() || _b_quit; });
    if (_bq.empty()) return;
    FBlock blk = std::move(_bq.front());
    _bq.pop_front();
    l.unlock();
    _bcv.notify_all();  // room for the DSP thread
    const auto t0 = Clock::now();
    if (!rs || blk.watch != watch) {
      const auto &p = hdz::picture(blk.format);
      rs = std::make_unique<hdz::Resampler>(blk.shift, p.msps, p.input_msps());
      rs->remove_dc();
      prep = hdz::AntennaPrep(p.input_msps());
      watch = blk.watch;
    }
    {
      std::lock_guard<std::mutex> f(_fqm);
      if (!_fpool.empty()) {
        blk.y_b = std::move(_fpool.back());
        _fpool.pop_back();
      }
    }
    const size_t pairs = blk.iq_b.size() / 2;
    prep.process(blk.iq_b.data(), pairs);
    blk.y_b.resize(rs->capacity(pairs));
    rs->process(blk.iq_b.data(), pairs, blk.y_b.data());
    blk.y_b.resize(blk.y.size());  // (the same count by construction; the front end reads this many of both)
    std::vector<int16_t> iq_b = std::move(blk.iq_b);
    queue_block(blk);
    const double s = std::chrono::duration<double>(Clock::now() - t0).count();
    const double cpu = thread_cpu_s();
    l.lock();
    _bpool.push_back(std::move(iq_b));
    _b_busy_s += s, _b_cpu_s = cpu;
  }
}

void Radio::gain_bank() {
  // shortcut: every 16th sample and no DC removal (the chip's DC is ~2.4 of 2048, far under kLow)
  for (size_t i = 0; i + 1 < _hiq.size(); i += 32) {
    const double a = _hiq[i] / 16.0, q = _hiq[i + 1] / 16.0;
    _lv_power += a * a + q * q;
  }
  if (_two || _best)
    for (size_t i = 0; i + 1 < _hiq_b.size(); i += 32) {
      const double a = _hiq_b[i] / 16.0, q = _hiq_b[i + 1] / 16.0;
      _lv_power_b += a * a + q * q;
    }
  if (++_lv_banks < kGainBanks) return;
  // two antennas share the gain: it follows the stronger one, or that one would be pushed into overload
  const double n = kGainBanks * (_hiq.size() / 32), rms_a = std::sqrt(_lv_power / n), rms_b = std::sqrt(_lv_power_b / n);
  const double rms = std::max(rms_a, rms_b);
  _lv_power = _lv_power_b = 0;
  _lv_banks = 0;
  bool follow;
  {
    std::lock_guard<std::mutex> l(_m);
    _level_rms = rms, _level_a = rms_a, _level_b = rms_b;
    follow = _gain_db >= kGainAuto && _gain_max > 0;
  }
  if (!follow) return;
  const double before = _agc.gain(), g = _agc.update(rms);
  if (g == before) return;
  // the gain alone: the stream applies it while it runs (wifi-sdr FINDINGS "Gain changes while streaming")
  wsdr::RxSettings s = _rx->settings();
  s.gain_db = g;
  _rx->set(s);
  KP_LOGD("gain: level %.0f, %.0f -> %.0f dB", rms, before, g);
  std::lock_guard<std::mutex> l(_m);
  _gain_now = g;
}

void Radio::frontend_loop() {
  boost_thread("front end");
  // One core faster than the rest (a phone's X925, the only one with margin for the front end: dsp/hdz/README.md):
  // the front end stays on it. Cores alike (a Quest 3S): the scheduler's choice. Pinned to one of four there, the
  // thread stood still for milliseconds whenever that core was given to something else.
  bool alone = false;
  const int fastest = fastest_core(&alone);
  int core = -2;  // where it is kept: -1 nowhere, -2 not decided yet
  std::shared_ptr<hdz::FrontEnd> fe;  // shared with the batches the equalizer thread still holds
  uint64_t watch = 0;
  double busy = 0;
  int64_t t0 = now_ms(), t_pin = t0;
  auto t_prev = Clock::now();  // the block before: when it was taken, the cpu time then
  double cpu_prev = thread_cpu_s(), cpu_t0 = cpu_prev;
  bool deep = false;  // the queue is half full and that was logged
  while (!_stop) {
    FBlock blk;
    bool have = false;
    size_t depth = 0;
    {
      std::unique_lock<std::mutex> l(_fqm);
      _fqcv.wait_for(l, std::chrono::milliseconds(200), [&] { return !_fq.empty() || _stop; });
      if (!_fq.empty()) {
        blk = std::move(_fq.front());
        _fq.pop_front();
        have = true;
        depth = _fq.size();
      }
    }
    if (!have && fe) {  // 200 ms without samples: not watching (or the stream stalled): drop the old status
      fe.reset();
      _fe_locked = false, _fe_reading = 0;
      std::lock_guard<std::mutex> l(_m);
      _vstat = {};
    }
    if (have && blk.watch == _watch_id) {
      const auto ta = Clock::now();
      // A stall, for reading after a flight: a block 20 ms after the one before (they come every 0.2 ms), or the queue
      // half full. Long with the cpu = a slow path here; long without = this thread did not run (queue deep) or no
      // samples came (queue empty); deep without a long block = every block slow (see the load).
      const double gap = std::chrono::duration<double>(ta - t_prev).count(), cpu = thread_cpu_s();
      const bool was_deep = deep;
      deep = depth >= (deep ? kFrontEndQueue / 8 : kFrontEndQueue / 2);
      if (fe && blk.watch == watch && (gap >= 0.020 || (deep && !was_deep)))
        KP_LOGW("stall: front end: %.1f ms since the block before, %.1f ms of it on the cpu, queue %zu of %zu, busy "
                "%.0f of the last %lld ms, dropped front end %llu",
                gap * 1e3, (cpu - cpu_prev) * 1e3, depth, kFrontEndQueue, busy * 1e3, (long long)(now_ms() - t0),
                (unsigned long long)_fdropped.load());
      t_prev = ta;
      cpu_prev = cpu;
      if (!fe || blk.watch != watch) {
        fe = std::make_shared<hdz::FrontEnd>(blk.shift, kAvgCycles, blk.y_b.empty() ? 1 : 2,
                                              blk.format, hdz::picture(blk.format).input_msps());
        watch = blk.watch;
      }
      std::vector<hdz::EqIn> syms;
      {
        std::lock_guard<std::mutex> l(_eqm);
        if (!_epool.empty()) {
          syms = std::move(_epool.back());
          _epool.pop_back();
        }
      }
      syms.clear();
      fe->push_sync(blk.y.data(), blk.y.size(), syms, blk.y_b.empty() ? nullptr : blk.y_b.data());
      {  // for Best's selector on the DSP thread: is the antenna in use weak?
        const hdz::Status st = fe->status();
        _fe_locked = st.locked, _fe_reading = st.ant_snr_db[0];
      }
      busy += std::chrono::duration<double>(Clock::now() - ta).count();
      {
        std::lock_guard<std::mutex> l(_eqm);
        if (syms.empty()) {
          _epool.push_back(std::move(syms));
        } else {
          if (_eq.size() >= kEqQueue) {  // the equalizer is behind: drop the oldest batch, never wait
            _epool.push_back(std::move(_eq.front().syms));
            _eq.pop_front();
            _edropped++;
            _eq.front().gap = true;  // the batch after the drop
          }
          blk.ts[3] = Clock::now();
          _eq.push_back(EBatch{fe, std::move(syms), watch, false, blk.ts});
        }
      }
      _eqcv.notify_one();
      std::lock_guard<std::mutex> l(_fqm);
      recycle(blk);
    }
    const int64_t t = now_ms();
    if (t - t_pin >= 100) {  // Android resets the affinity as often as every second (vivo X200 Pro): check often
      t_pin = t;
      const int mode = _pin, want = mode > 0 || (mode < 0 && alone) ? fastest : -1;
      if (want != core) {
        core = want;
        if (core < 0) any_core(), KP_LOGI("radio: front end thread not pinned");
        else KP_LOGI("radio: front end thread pinned to cpu%d: %s", core, keep_on_core(core) ? "ok" : "not pinned");
      } else if (keep_on_core(core) && _repins++ == 0) {
        KP_LOGW("radio: front end thread moved off cpu%d by Android: re-pinned (counted in status)", core);
      }
    }
    if (t - t0 >= 1000) {
      std::lock_guard<std::mutex> l(_m);
      if (fe && watch == _watch_id) _vstat = fe->status();
      _fload = busy / ((t - t0) / 1000.0);
      _fcpu = (cpu_prev - cpu_t0) / ((t - t0) / 1000.0);
      cpu_t0 = cpu_prev;
      busy = 0;
      t0 = t;
    }
  }
}

void Radio::equalize_loop() {
  boost_thread("equalizer");
  double busy = 0;
  uint64_t link_packets = 0;  // of the front end whose data link _osd holds
  const void *link_fe = nullptr;
  std::vector<std::vector<hdz::EqIn>> done;  // batches the front end's equalizer side gave back
  int64_t t0 = now_ms();
  double cpu_t0 = thread_cpu_s();
  while (!_stop) {
    EBatch b;
    {
      std::unique_lock<std::mutex> l(_eqm);
      _eqcv.wait_for(l, std::chrono::milliseconds(200), [&] { return !_eq.empty() || _stop; });
      if (!_eq.empty()) {
        b = std::move(_eq.front());
        _eq.pop_front();
      }
    }
    if (b.fe && b.watch == _watch_id) {
      const auto ta = Clock::now();
      if (b.gap) b.fe->equalize_gap();  // symbols are missing: as an unlock, the frame in progress is dropped and the next start awaited
      done.clear();
      _eq_ts = b.ts;
      _eq_watch = b.watch;
      _eq_layout = &b.fe->layout();
      b.fe->set_strips(_strips ? _hdz_rows.load() : 0);
      b.fe->equalize(std::move(b.syms), _on_cells, done);  // (it keeps the batch a few rounds: hdz::EqIn)
      if (const hdz::Osd &o = b.fe->osd(); o.packets != link_packets || b.fe.get() != link_fe) {
        std::lock_guard<std::mutex> l(_m);
        if (b.watch != _watch_id) continue;
        if (o.packets) _link_seen = now_ms();
        if (o.serial != _osd.serial || b.fe.get() != link_fe) _osd_gen++;
        _osd = o, link_packets = o.packets, link_fe = b.fe.get();
      }
      busy += std::chrono::duration<double>(Clock::now() - ta).count();
      b.fe.reset();
      std::lock_guard<std::mutex> l(_eqm);
      for (auto &v : done)
        if (_epool.size() < kEqQueue) _epool.push_back(std::move(v));
    }
    const int64_t t = now_ms();
    if (t - t0 >= 1000) {
      std::lock_guard<std::mutex> l(_m);
      const double cpu = thread_cpu_s();
      _eload = busy / ((t - t0) / 1000.0);
      _ecpu = (cpu - cpu_t0) / ((t - t0) / 1000.0);
      cpu_t0 = cpu;
      busy = 0;
      t0 = t;
    }
  }
}

void Radio::on_cells(const uint8_t *cells, size_t n, int row0, int row1) {
  std::vector<uint8_t> v;
  {
    std::lock_guard<std::mutex> l(_hdqm);
    if (!_hdpool.empty()) {
      v = std::move(_hdpool.back());
      _hdpool.pop_back();
    }
  }
  // the new rows' cells only, in their place: decode_rows reads no others (and what a vector from the pool has
  // before them is of an older frame)
  const size_t from = std::min(n, size_t(row0) * _eq_layout->row_cells);
  v.resize(n);
  std::copy(cells + from, cells + n, v.begin() + from);
  {
    std::lock_guard<std::mutex> l(_hdqm);
    size_t rows = 0;
    for (const HFrame &h : _hdq) rows += h.row1 - h.row0;
    if (rows >= kDecodeQueue * _eq_layout->rows()) {  // the decoder is behind: drop the oldest frame (or strip), never wait
      _hdpool.push_back(std::move(_hdq.front().cells));
      _hdq.pop_front();
      _ddropped++;
    }
    Stamps ts = _eq_ts;  // of the batch whose symbols completed these rows
    ts[4] = Clock::now();
    _hdq.push_back(HFrame{std::move(v), ts, _eq_watch, _eq_layout, row0, row1});
  }
  _hdqcv.notify_one();
}

void Radio::decode_hdz_loop() {
  boost_thread("decode");
  std::vector<uint8_t> rgbx(size_t(hdz::W) * hdz::H * 4);
  // Two threads decode each frame: this one and a helper each take the next picture row not yet taken, so the
  // split follows whichever core is faster at the moment and a helper that wakes late costs nothing (whole frames
  // kept one Quest 3S core at 1.65 GHz 82-88 % busy).
  std::mutex hm;
  std::condition_variable hcv;
  const std::vector<uint8_t> *job = nullptr;  // under hm: a frame the helper has not joined yet
  bool helping = false, quit = false;         // under hm
  std::atomic<int> next_row{0}, end_row{0};  // of the rows in hand: the next not taken, and where they end
  const hdz::PictureLayout *layout = nullptr;
  uint64_t rendered_watch = 0;
  const auto rows = [&](const std::vector<uint8_t> &cells) {
    for (int r; (r = next_row.fetch_add(1)) < end_row;) layout->decode_rows(cells.data(), cells.size(), rgbx.data(), r, r + 1, nullptr);
  };
  std::thread helper([&] {
    boost_thread("decode helper");
    std::unique_lock<std::mutex> l(hm);
    for (;;) {
      hcv.wait(l, [&] { return job || quit; });
      if (!job) return;
      const std::vector<uint8_t> *cells = job;
      job = nullptr, helping = true;
      l.unlock();
      rows(*cells);
      l.lock();
      helping = false;
      hcv.notify_all();
    }
  });
  double busy = 0, cpu_t0 = thread_cpu_s();
  int64_t t0 = now_ms();
  uint64_t decoded_at_last = _decoded;
  double lat_sum[7] = {};  // this second's frames (or strips): usb_q, resample, front_end, equalize, decode_q, decode, frame
  int lat_n = 0;
  while (!_stop) {
    std::vector<uint8_t> cells;
    Stamps ts;
    uint64_t watch = 0;
    int row0 = 0, row1 = 0;
    {
      std::unique_lock<std::mutex> l(_hdqm);
      _hdqcv.wait_for(l, std::chrono::milliseconds(200), [&] { return !_hdq.empty() || _stop; });
      if (!_hdq.empty()) {
        cells = std::move(_hdq.front().cells);
        ts = _hdq.front().ts;
        watch = _hdq.front().watch;
        layout = _hdq.front().layout;
        row0 = _hdq.front().row0, row1 = _hdq.front().row1;
        _hdq.pop_front();
      }
    }
    if (!cells.empty() && watch == _watch_id) {
      const auto ta = Clock::now();
      // Renderers may copy the whole buffer on a resize, even for the first strip.
      const bool first = watch != rendered_watch;
      if (first) std::fill(rgbx.begin(), rgbx.end(), 0);
      next_row = row0, end_row = row1;
      if (row1 - row0 > kHdzStripRows) {  // (a strip of that size is a ninth of the work: not worth waking the helper for)
        {
          std::lock_guard<std::mutex> l(hm);
          job = &cells;
        }
        hcv.notify_all();
      }
      rows(cells);
      {
        std::unique_lock<std::mutex> l(hm);
        job = nullptr;  // if the helper never woke, this thread did every row
        hcv.wait(l, [&] { return !helping; });
      }
      if (watch != _watch_id || _live != static_cast<int>(Kind::Hdz)) continue;
      rendered_watch = watch;
      Frame out{rgbx.data(), layout->width, layout->height, nullptr, 8 * row0, std::min(8 * row1, layout->height)};
      // when the bank that completed these rows arrived (the adapter gives no time of its own)
      out.times.t_first = out.times.t_last = std::chrono::duration<double>(ts[0].time_since_epoch()).count();
      _frames(out);
      if (row1 == layout->rows()) {  // a frame is done: with its last strip
        _decoded++;
        _last_frame_ms = now_ms();
      }
      const auto tb = Clock::now();
      for (int i = 0; i < 4; i++) lat_sum[i] += ms_between(ts[i], ts[i + 1]);
      lat_sum[4] += ms_between(ts[4], ta);
      lat_sum[5] += ms_between(ta, tb);
      lat_sum[6] += rows_age_ms(row1 - row0, *layout);
      lat_n++;
      busy += std::chrono::duration<double>(tb - ta).count();
      std::lock_guard<std::mutex> l(_hdqm);
      if (_hdpool.size() < 2 * kDecodeQueue) _hdpool.push_back(std::move(cells));
    }
    const int64_t t = now_ms();
    if (t - t0 >= 1000) {
      const uint64_t d = _decoded;
      std::lock_guard<std::mutex> l(_m);
      _hfps = static_cast<float>((d - decoded_at_last) * 1000.0 / (t - t0));
      decoded_at_last = d;
      for (int i = 0; i < 7; i++) _hlat[i] = lat_n ? static_cast<float>(lat_sum[i] / lat_n) : 0, lat_sum[i] = 0;
      lat_n = 0;
      const double cpu = thread_cpu_s();
      _hdload = busy / ((t - t0) / 1000.0);
      _hdcpu = (cpu - cpu_t0) / ((t - t0) / 1000.0);
      cpu_t0 = cpu;
      busy = 0;
      t0 = t;
    }
  }
  {
    std::lock_guard<std::mutex> l(hm);
    quit = true;
  }
  hcv.notify_all();
  helper.join();
}

void Radio::scan_hdz(Bank &b) {
  const double req = _plan[_step].hz;
  if (std::fabs(b.centre_hz + b.shift_hz - req) > 1e3 || b.fs != kFs) return;
  if (_settle < 0) {
    _settle = kSettleBanks;
    _hcap.clear();
    std::lock_guard<std::mutex> l(_m);
    _scan_best = _format_req != hdz::Format::Legacy && _paths >= 2 && _div_req != Diversity::One;
    if (_scan_best) _sel = hdz::AntennaSelect();
  }
  if (_settle > 0) {
    _settle--;
    _cap_last_seq = b.seq;
    return;
  }
  if (!_hcap.empty() && b.seq != _cap_last_seq + 1) _hcap.clear();  // a gap: start the capture over
  _cap_last_seq = b.seq;
  _cap_centre = b.centre_hz;
  _cap_shift = b.shift_hz;
  const size_t need = 2 * static_cast<size_t>(kScanCapture * kFs);
  if (_scan_best) {
    unpack16b(b.data, _hiq, _hiq_b);
    _sel.process(_hiq.data(), _hiq_b.data(), _hiq.size() / 2, false, 0);
  } else unpack16(b.data, _hiq);
  _hcap.insert(_hcap.end(), _hiq.begin(), _hiq.begin() + std::min(_hiq.size(), need - _hcap.size()));
  if (_hcap.size() >= need) scan_hdz_done();
}

void Radio::scan_hdz_done() {
  const ScanStep ch = scan_next();
  hdz::Format requested;
  {
    std::lock_guard<std::mutex> l(_m);
    requested = _format_req;
  }
  const auto check = [&](hdz::Format f) {
    hdz::FrontEnd fe(_cap_shift, kAvgCycles, 1, f, 40);
    fe.push(_hcap.data(), _hcap.size() / 2, [](const uint8_t *, size_t, int, int) {});
    return fe.status();
  };
  hdz::Status st = check(requested);
  if (!st.locked && requested == hdz::Format::Auto) st = check(hdz::Format::Narrow60);
  KP_LOGI("scan: %s %.0f MHz centre %.1f -> %s evm %.1f dB", ch.name, ch.hz / 1e6, _cap_centre / 1e6,
          st.locked ? "HDZERO" : "no lock", st.evm_db);
  _hcap.clear();
  std::vector<Pilot> found;
  if (st.locked) {
    Pilot pl;
    pl.kind = Kind::Hdz;
    pl.hz = ch.hz;
    pl.name = ch.name;
    pl.std_name = "HDZero";
    pl.evm_db = static_cast<float>(st.evm_db);
    pl.seen_ms = now_ms();
    found.push_back(pl);
  }
  scan_found(found);
}

uint32_t Radio::osd(hdz::Osd &out) {
  std::lock_guard<std::mutex> l(_m);
  out = _osd;
  return _osd_gen;
}

void Radio::log_status_hdz() {
  KP_LOGI("status: watch %.1f MHz, antennas %d%s, cpu resample %.0f%% resample b %.0f%% front end %.0f%% equalize %.0f%% decode %.0f%%, dropped "
          "usb %llu front end %llu equalize %llu decode %llu, restarts %llu, late banks %llu, missing packets %llu, reopens %llu, gain retries %u, re-pins %llu, %s carrier %.0f Hz "
          "clock %.1f ppm evm %.1f dB, frames %llu dropped %llu, fps %.0f, gain %.0f dB level %.0f (a %.0f b %.0f), cpu time: "
          "resample %.0f%% b %.0f%% front end %.0f%% equalize %.0f%% decode %.0f%%, usb gaps 2/5/8 ms: %llu/%llu/%llu, "
          "latency usb queue %.1f resample %.1f front end %.1f equalize %.1f decode queue %.1f decode %.1f frame %.1f "
          "display %.1f screen %.1f = %.1f ms",
          _watch_hz / 1e6, _ants.load(), _ant_active < 0 ? "" : _ant_active ? " (best, receiving B)" : " (best, receiving A)",
          _load * 100, _load_b * 100, _fload * 100, _eload * 100, _hdload * 100,
          (unsigned long long)_dropped.load(), (unsigned long long)_fdropped.load(),
          (unsigned long long)_edropped.load(), (unsigned long long)_ddropped.load(),
          (unsigned long long)(_rx ? _rx->status().restarts : 0), (unsigned long long)(_rx ? _rx->status().late_banks : 0),
          (unsigned long long)(_rx ? _rx->status().missing_packets : 0),
          (unsigned long long)_reopens.load(), _rx ? _rx->status().gain_retries : 0u, (unsigned long long)_repins.load(),
          _vstat.locked ? "locked" : "searching", _vstat.carrier_hz, _vstat.clock_ppm, _vstat.evm_db,
          (unsigned long long)_vstat.frames, (unsigned long long)_vstat.dropped, _hfps, _gain_now, _level_rms, _level_a, _level_b,
          _cpu * 100, _cpu_b * 100, _fcpu * 100, _ecpu * 100, _hdcpu * 100, (unsigned long long)_usb_gaps[0].load(),
          (unsigned long long)_usb_gaps[1].load(), (unsigned long long)_usb_gaps[2].load(), _hlat[0], _hlat[1], _hlat[2],
          _hlat[3], _hlat[4], _hlat[5], _hlat[6], _display_ms.load(), _screen_ms.load(), now_hdz().latency_ms);
}

Radio::WatchNow Radio::now_hdz() {
  WatchNow w;
  // the front end's lock is its timing alone: on a transmitter a channel away it comes and goes with no frame
  // ever decoded. Here locked is a picture: frames in the last second too.
  w.locked = _vstat.locked && _hfps > 0;
  w.fps = _hfps;
  w.bars = w.locked ? evm_bars(static_cast<float>(_vstat.evm_db)) : 0;
  w.load = std::max({_load, _load_b, _fload, _eload, _hdload});
  w.latency_ms = 0;
  if (_hlat[6] > 0) {
    for (float v : _hlat) w.latency_ms += v;
    w.latency_ms += _display_ms + _screen_ms;
  }
  return w;
}

void Radio::status_hdz(std::ostream &o) {
  o << ",\"hdz_format\":\"" << hdz::format_name(_format) << "\",\"fe_dropped\":" << _fdropped.load() << ",\"eq_dropped\":" << _edropped.load() << ",\"repins\":" << _repins.load()
    << ",\"resample_b\":" << _load_b << ",\"level_a\":" << _level_a << ",\"level_b\":" << _level_b
    << ",\"fe_load\":" << _fload << ",\"eq_load\":" << _eload << ",\"decode_load\":" << _hdload
    << ",\"level\":" << _level_rms;
  if (_mode == Mode::Watch && _hlat[6] > 0) {
    o << ",\"latency\":{\"usb_q\":" << _hlat[0] << ",\"resample\":" << _hlat[1] << ",\"front_end\":" << _hlat[2]
      << ",\"equalize\":" << _hlat[3] << ",\"decode_q\":" << _hlat[4] << ",\"decode\":" << _hlat[5]
      << ",\"frame\":" << _hlat[6] << ",\"display\":" << _display_ms.load();
    if (_screen_ms > 0) o << ",\"screen\":" << _screen_ms.load();
    o << ",\"total\":" << now_hdz().latency_ms << "}";
  }
  if (const int act = _ant_active; _mode == Mode::Watch && _vstat.ants > 0 && act >= 0) {
    // Best: the front end reads the antenna in use alone. The idle one's figure is an estimate: that reading
    // moved by the two levels' ratio (what the selector compares). None without a reading or a level (no nan).
    const double r = _vstat.ant_snr_db[0], lv[2] = {_level_a, _level_b};
    const double idle = r > 0 && lv[0] > 0 && lv[1] > 0 ? r + 20 * std::log10(lv[!act] / lv[act]) : 0;
    o << ",\"ant_snr_db\":[" << (act ? idle : r) << "," << (act ? r : idle) << "]";
  } else if (_mode == Mode::Watch && _vstat.ants > 0) {
    o << ",\"ant_snr_db\":[" << _vstat.ant_snr_db[0];
    if (_vstat.ants == 2) o << "," << _vstat.ant_snr_db[1];
    o << "]";
  }
  o << ",\"video\":{\"locked\":" << (_vstat.locked ? "true" : "false") << ",\"carrier_hz\":" << _vstat.carrier_hz
    << ",\"clock_ppm\":" << _vstat.clock_ppm << ",\"evm_db\":" << _vstat.evm_db << ",\"frames\":" << _vstat.frames
    << ",\"dropped\":" << _vstat.dropped << ",\"fps\":" << _hfps << ",\"frame_age_ms\":"
    << (_last_frame_ms < 0 ? -1 : now_ms() - _last_frame_ms) << "}";
  std::string fc;  // the flight controller's name as the VTX sends it ("BTFL"; ff ff ff ff without one): bytes off the air
  for (int i = 1; i < 5 && _osd.have_status; i++)
    if (_osd.status[i] > 0x20 && _osd.status[i] < 0x7f) fc += char(_osd.status[i]);
  o << ",\"link\":{\"packets\":" << _osd.packets << ",\"bad\":" << _osd.bad << ",\"fc\":\"" << fc
    << "\",\"format_code\":" << (_osd.have_status ? std::to_string(_osd.status[0]) : "null")
    << ",\"cols\":" << _osd.cols << ",\"rows\":" << _osd.rows << ",\"vtx_temp\":" << int(_osd.status[6]) << "}";
}

}  // namespace kp
