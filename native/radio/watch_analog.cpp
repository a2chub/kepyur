// The analog half of the radio: its watch (demod on the DSP thread, the video decoder on a thread of its own)
// and its scan step (a spectrum of 40 MHz, a sync check on every hump).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "log.h"
#include "radio.h"
#include "receiver.h"
#include "stream_cu.h"

namespace kp {

namespace {
constexpr double kEdge = 16.5e6;     // usable +- span at 40 MS/s (BW40 DFIR is flat to ~17 MHz)
constexpr double kCapture = 0.09;    // s of IQ per scan step (60 ms acquisition + ~300 lines)
constexpr double kPsdSpan = 0.012;   // s of it for the spectrum
constexpr int64_t kSnrEveryMs = 500;  // live SNR while watching (~2 % of a core at 20 MS/s)
constexpr double kSnrSpan = 8e6;      // +- span the BW20 RX filter passes flat (-3 dB at ~9.2 MHz)
// The automatic centre: how far from the channel's frequency a hump may be and still be its VTX, how far a
// reading must be from where the watch is before the decoder is moved (a discriminator does not mind less), and
// how often the spectrum is read again while nothing is locked.
constexpr double kCentreReach = 3e6, kCentreStep = 150e3;
constexpr int64_t kCentreEveryMs = 2500;
constexpr int kSpecFrames = 16;       // KP_SPECTRUM: FFT frames averaged into one spectrum
constexpr double kLevelSpan = 0.05;   // s of samples per level reading: the gain follower's stretch (3 fields)
constexpr size_t kLevelEvery = 16;    // ... of which every 16th sample is looked at
bool locked(const DecoderStats &s);
}  // namespace

void Radio::reset_analog() {
  _fe.reset();
  _combiner.reset();
}

// Watch at 20 MS/s with the chip's AGC: the same picture as at 40 (the BW20 RX filter is +-10 MHz either way) for
// half the samples, and a bank has 390 us to be shipped in instead of 185, which no host has missed (at 40 a phone
// drawing by GPU was late 50 times a minute, 2026-12-03). 40 MS/s is the debug rate (set_watch_rate), with its
// fallback to 20 (watch_fault). Both on a 40 MHz channel: at
// 20 MHz width the OFDM CCA/AGC froze the LA in 120-sample runs (wifi-sdr RxSettings::wide).
int Radio::begin_watch_analog() {
  _snr_psd.reset();
  _snr_t_ms = 0;
  std::lock_guard<std::mutex> l(_m);
  _watch_comb = _comb;  // a decoder rebuilt later in this watch (fallback, shift) keeps it
  for (auto &v : _lat) v = 0;
  _snr_db = -1;
  _actr_adj = 0, _actr_read = false, _actr_t = 0;  // (DSP-thread state)
  _ctr_was_auto = _ctr_auto;
  _lva = _lvb = {}, _lv_n = 0;
  _level_rms = _level_a = _level_b = _level_clip = 0, _gain_changes = 0;
  _vstats = {}, _fps = 0;  // the last channel's lock until the new decoder's first second: not this one's
  return _fallback && _watch_rate == 1 ? 2 : _watch_rate;
}

// out_b: path B beside it (the 8812BU's word carries both antennas: wifi-sdr stream_cu.h).
// The fields are wsdr::la_i / la_q / path_b_i / path_b_q's (12 bits each, from bit 0, 12, 24 and 36 of the
// little-endian word), cut from its 32-bit halves, each antenna in a loop of its own: those the NDK's Clang
// vectorises (2.5 x faster than through the 64-bit word; the same numbers).
void Radio::unpack(const Bank &b, std::vector<cf> &out, std::vector<cf> *out_b) {
  const size_t ns = b.data.size() / 8;
  const uint8_t *p = b.data.data();
  const auto s12 = [](uint32_t x, int lsb) { return static_cast<float>(static_cast<int32_t>(x << (20 - lsb)) >> 20); };
  out.resize(ns);
  float *a = reinterpret_cast<float *>(out.data());  // re, im, re, im ...
  for (size_t i = 0; i < ns; i++) {
    uint32_t lo;
    __builtin_memcpy(&lo, p + 8 * i, 4);
    a[2 * i] = s12(lo, 0);
    a[2 * i + 1] = s12(lo, 12);
  }
  if (!out_b) return;
  out_b->resize(ns);
  float *bb = reinterpret_cast<float *>(out_b->data());
  for (size_t i = 0; i < ns; i++) {
    uint32_t lo, hi;
    __builtin_memcpy(&lo, p + 8 * i, 4);
    __builtin_memcpy(&hi, p + 8 * i + 4, 4);
    const uint32_t x = lo >> 24 | hi << 8;  // bits 24 .. 55
    bb[2 * i] = s12(x, 0);
    bb[2 * i + 1] = s12(x, 12);
  }
}

// A stream restart during a watch. At 40 MS/s, three of them within 5 s (rules.h FaultWindow) switch the watch to
// 20 MS/s for the rest of the session (same picture: the BW20 RX filter is +-10 MHz either way); true when it
// did (the bank in hand is from the old stream). A link that cannot carry 40 MS/s restarts every 0.2-0.3 s
// (Chrome's WebUSB: ~14k transfers/s against the 24.4k needed); a healthy one runs minutes without one. (Only
// with the debug rate now: a watch is at 20 MS/s unless asked otherwise.)
bool Radio::watch_fault(double hz) {
  {
    const int64_t t = now_ms();
    std::lock_guard<std::mutex> l(_m);
    _faults.add(t);
    if (_fe_fs != 40e6 || !_faults.unstable(t)) return false;
    _fallback = true;
    _faults.clear();
  }
  KP_LOGW("radio: 40 MS/s restarted 3 times in 5 s: watching at 20 MS/s from now on");
  _fe.reset();
  _gen_seen = ~0u;
  tune(hz, 2, Kind::Analog);
  return true;
}

// The automatic centre: the FM hump nearest the channel's frequency, from the spectrum the SNR is read from.
// Read once at the start of a watch, and again every kCentreEveryMs while no picture is locked.
void Radio::read_centre_analog(const std::vector<float> &db, double fs, double shift_hz) {
  if (!_ctr_auto) return;
  const int64_t t = now_ms();
  if (_actr_read) {
    bool lk;
    {
      std::lock_guard<std::mutex> l(_m);
      lk = locked(_vstats);
    }
    if (lk || t - _actr_t < kCentreEveryMs) return;
  }
  _actr_read = true;
  _actr_t = t;
  const Hump *best = nullptr;
  const std::vector<Hump> humps = find_humps(db, fs, fs / 2);
  for (const Hump &h : humps) {
    const double off = std::fabs(h.offset_hz - shift_hz);
    if (off <= kCentreReach && (!best || off < std::fabs(best->offset_hz - shift_hz))) best = &h;
  }
  if (!best) {
    KP_LOGI("radio: centre: no FM hump within %.0f MHz of the channel, staying on it", kCentreReach / 1e6);
    return;
  }
  const double adj = std::round((best->offset_hz - shift_hz) / 10e3) * 10e3;
  if (std::fabs(adj - _actr_adj) < kCentreStep) return;
  KP_LOGI("radio: centre: hump %.1f MHz wide, its middle %+.0f kHz of the channel, watching there",
          best->width_hz / 1e6, adj / 1e3);
  _actr_adj = adj;  // the next bank makes the decoder again
}

// KP_SPECTRUM: the watched samples' spectrum, the line HDZero's watch prints (512 values across the rate, lowest
// frequency first; start_hz: where the watch takes its carrier from).
void Radio::spectrum_analog(const Bank &b, double shift) {
  const int64_t t = now_ms();
  if (!_aspec) {
    if (t - _aspec_t < 100) return;
    _aspec = std::make_unique<Psd>(1024);
    _aspec_t = t;
  }
  _aspec->add(_iq.data(), _iq.size());
  if (_aspec->frames() < kSpecFrames) return;
  const std::vector<float> db = _aspec->db();
  _aspec.reset();
  std::string o = "{\"spectrum\":{\"centre_hz\":" + std::to_string(int64_t(b.centre_hz)) + ",\"fs\":" + std::to_string(int64_t(b.fs)) +
                  ",\"start_hz\":" + std::to_string(int64_t(shift)) + ",\"db\":[";
  char v[16];
  for (size_t i = 0; i + 1 < db.size(); i += 2) {
    const double p = (std::pow(10.0, db[i] / 10.0) + std::pow(10.0, db[i + 1] / 10.0)) / 2;
    std::snprintf(v, sizeof v, i ? ",%.1f" : "%.1f", 10 * std::log10(p + 1e-20));
    o += v;
  }
  o += "]}}\n";
  std::fputs(o.c_str(), stderr);
}

void Radio::LevelSum::add(const std::vector<cf> &iq) {
  for (size_t k = 0; k < iq.size(); k += kLevelEvery) {
    const double a = iq[k].real(), b = iq[k].imag();
    i += a, q += b, p += a * a + b * b;
    clipped += std::fabs(a) >= kClipSample || std::fabs(b) >= kClipSample;
  }
}

// The DC is not the signal's: with no carrier at all this adapter reads rms 14 (A) and 27 (B) at any gain, all
// but 3 of it DC (MEASURED 2026-12-08), which would hide a weak carrier from the follower.
double Radio::LevelSum::rms(size_t n) const {
  return n ? std::sqrt(std::max(0.0, p / n - (i / n) * (i / n) - (q / n) * (q / n))) : 0;
}

// Two antennas share the gain: it follows the stronger one, or that one would be pushed into the ADC's limit.
// A gain change needs no word to the decoder: its levels are frequencies (sync_levels.h), which the gain does
// not move.
void Radio::level_analog(double fs) {
  _lva.add(_iq);
  if (_combiner) _lvb.add(_iq_b);
  _lv_n += (_iq.size() + kLevelEvery - 1) / kLevelEvery;
  if (_lv_n < static_cast<size_t>(kLevelSpan * fs / kLevelEvery)) return;
  const double rms_a = _lva.rms(_lv_n), rms_b = _lvb.rms(_lv_n), rms = std::max(rms_a, rms_b);
  const double clip = static_cast<double>(std::max(_lva.clipped, _lvb.clipped)) / _lv_n;
  _lva = _lvb = {}, _lv_n = 0;
  bool follow;
  {
    std::lock_guard<std::mutex> l(_m);
    _level_rms = rms, _level_a = rms_a, _level_b = rms_b, _level_clip = clip;
    follow = _gain_db >= kGainFollow && _gain_max > 0;
  }
  if (!follow) return;
  const double before = _again.gain(), g = _again.update(rms, clip > kClipShare || rms >= kClipRms);
  if (g == before) return;
  // the gain alone: the stream applies it while it runs, some banks later (as HDZero's watch does: gain_bank)
  wsdr::RxSettings s = _rx->settings();
  s.gain_db = g;
  _rx->set(s);
  KP_LOGD("gain: level %.0f (a %.0f b %.0f, %.1f%% clipped), %.0f -> %.0f dB", rms, rms_a, rms_b, clip * 100, before, g);
  std::lock_guard<std::mutex> l(_m);
  _gain_now = g;
  _gain_changes = _again.changes();
}

void Radio::measure_snr(const std::vector<cf> &iq, double fs, double shift_hz) {
  if (!_snr_psd) {
    if (now_ms() - _snr_t_ms < kSnrEveryMs) return;
    _snr_psd = std::make_unique<Psd>(1024);
    _snr_have = 0;
    _snr_need = static_cast<size_t>(kPsdSpan * fs);
  }
  _snr_psd->add(iq.data(), iq.size());
  _snr_have += iq.size();
  if (_snr_have < _snr_need) return;
  const std::vector<float> db = _snr_psd->db();
  const float snr = carrier_snr(db, fs, std::min(kSnrSpan, 0.4 * fs));
  _snr_psd.reset();
  _snr_t_ms = now_ms();
  read_centre_analog(db, fs, shift_hz);
  std::lock_guard<std::mutex> l(_m);
  _snr_db = snr;
}

void Radio::watch_analog(Bank &b) {
  const auto t_in = Clock::now();
  double req;
  int req_rate;
  {
    std::lock_guard<std::mutex> l(_m);
    req = _req_hz;
    req_rate = _req_rate;
  }
  // ignore banks from before the retune (or the rate change of a fallback)
  if (std::fabs(b.centre_hz + b.shift_hz - req) > 1e3 || b.fs != wsdr::Receiver::rate_of(req_rate)) return;
  // where the carrier is taken from (set_centre): the channel's frequency moved by what was read, or by what was
  // asked for
  const bool ctr_auto = _ctr_auto;
  if (!ctr_auto) _actr_adj = _ctr_manual;
  else if (!_ctr_was_auto) _actr_adj = 0, _actr_read = false;  // automatic again: read it afresh
  _ctr_was_auto = ctr_auto;
  _ctr_now = _actr_adj;
  const double shift = b.shift_hz + _actr_adj;
  const int std_force = _std_force;
  if (!_fe || b.fs != _fe_fs || shift != _fe_shift || std_force != _fe_std) {
    DecoderOpts dopts{.std_force = std_force};
    dopts.fine_sync = _fine_sync.load();
    dopts.click_repair = _click_repair.load();
    if (_filter_tuned.load()) dopts.filter = ChannelFilterTuning::tuned();
    _fe = std::make_shared<FrontEnd>(b.fs, shift, [this](const Frame &f) { on_frame(f); }, dopts,
                                     PictureOpts{.comb = _watch_comb.load(), .comb_chroma = _comb_chroma.load(), .smooth_lines = _smooth.load(), .strips = _strips.load(),
                                                 .field_pictures = _fields.load()});
    _fe_fs = b.fs;
    _fe_shift = shift;
    _fe_std = std_force;
    bool two, asked, best;
    {
      std::lock_guard<std::mutex> l(_m);
      asked = _div_req != Diversity::One;
      two = asked && _paths >= 2;
      best = two && _div_req == Diversity::Best;
    }
    if (asked && !two) KP_LOGW("radio: one antenna (the adapter has one path)");
    _combiner = two ? std::make_unique<Combiner>(Combiner::skew_for(b.fs), best) : nullptr;
    _ants = two ? 2 : 1;
    _ant_active = best ? 0 : -1;
    if (two) KP_LOGI("radio: two antennas, %s", best ? "the cleaner one at a time" : "combined");
  } else if (b.gen != _gen_seen) {
    // same settings: keep the decoder; it re-phases onto the restarted stream within a few lines
    std::string why;
    if (_rx) why = _rx->status().last_fault;
    KP_LOGW("radio: stream restarted (gen %u, %s), decoder keeps going", b.gen, why.c_str());
    if (watch_fault(req)) return;
  }
  _gen_seen = b.gen;
  unpack(b, _iq, _combiner ? &_iq_b : nullptr);
  // Debug recording: the watched IQ as int16 (LA value << 4, as wsdr_probe writes .cs16), whole banks, each
  // antenna as it came (B not delayed: kp_replay --b lines it up itself).
  if (const size_t ns = record_begin(b, _iq.size(), _combiner != nullptr)) {
    std::vector<int16_t> buf(2 * ns);
    const auto write = [&](const std::vector<cf> &iq, FILE *f) {
      for (size_t i = 0; i < ns; i++) {
        buf[2 * i] = static_cast<int16_t>(static_cast<int>(iq[i].real()) * 16);
        buf[2 * i + 1] = static_cast<int16_t>(static_cast<int>(iq[i].imag()) * 16);
      }
      std::fwrite(buf.data(), 4, ns, f);
    };
    write(_iq, _rec);
    if (_rec_b) write(_iq_b, _rec_b);
    record_wrote(ns);
  }
  level_analog(b.fs);  // (before the combiner: it puts its sum where antenna A's samples were)
  if (_combiner) {
    _combiner->process(_iq.data(), _iq_b.data(), _iq.size());
    if (_ant_active >= 0) _ant_active = _combiner->selected();
  }
  measure_snr(_iq, b.fs, b.shift_hz);
  if (_aspec_on < 0) _aspec_on = std::getenv("KP_SPECTRUM") != nullptr;
  if (_aspec_on) spectrum_analog(b, shift);
  std::vector<float> d;
  {
    std::lock_guard<std::mutex> l(_dqm);
    if (!_dpool.empty()) {
      d = std::move(_dpool.back());
      _dpool.pop_back();
    }
  }
  _fe->demod(_iq.data(), _iq.size(), d);
  {
    std::lock_guard<std::mutex> l(_dqm);
    if (_dq.size() >= 128) {  // ~26 ms behind: drop the oldest (the decoder re-phases)
      _dpool.push_back(std::move(_dq.front().d));
      _dq.pop_front();
      _ddropped++;
    }
    const auto t_done = Clock::now();
    _dq.push_back(DBlock{_fe, std::move(d), std::chrono::duration<float, std::milli>(t_in - b.t).count(),
                         std::chrono::duration<float, std::milli>(t_done - t_in).count(), t_done,
                         std::chrono::duration<double>(b.t.time_since_epoch()).count()});
  }
  _dqcv.notify_one();
}

void Radio::decode_analog_loop() {
  boost_thread("decode");
  std::shared_ptr<FrontEnd> cur;
  double busy = 0, cpu_t0 = thread_cpu_s();
  int64_t t0 = now_ms();
  while (!_stop) {
    DBlock blk;
    {
      std::unique_lock<std::mutex> l(_dqm);
      _dqcv.wait_for(l, std::chrono::milliseconds(200), [&] { return !_dq.empty() || _stop; });
      if (_dq.empty()) continue;
      blk = std::move(_dq.front());
      _dq.pop_front();
    }
    const auto ta = Clock::now();
    if (blk.fe != cur) {
      cur = blk.fe;
      _frames_at_last = 0;
      _fps_t0_ms = now_ms();
      for (auto &s : _lat_sum) s = 0;
      _lat_n = 0;
    }
    _lat_blk[0] = blk.usb_q_ms, _lat_blk[1] = blk.demod_ms;
    _lat_blk[2] = std::chrono::duration<float, std::milli>(ta - blk.t_done).count();
    _lat_t = ta;
    cur->set_picture({.comb = _watch_comb.load(), .comb_chroma = _comb_chroma.load(), .smooth_lines = _smooth.load(), .strips = _strips.load(),
                      .field_pictures = _fields.load()});
    cur->decode(blk.d, blk.t_end);  // (so each picture says when its lines were taken: Frame::times)
    busy += std::chrono::duration<double>(Clock::now() - ta).count();
    {
      std::lock_guard<std::mutex> l(_dqm);
      if (_dpool.size() < 256) _dpool.push_back(std::move(blk.d));
    }
    const int64_t t = now_ms();
    if (t - _fps_t0_ms >= 1000) {
      const auto s = cur->stats();
      std::lock_guard<std::mutex> l(_m);
      _vstats = s;
      for (int i = 0; i < 5; i++) _lat[i] = _lat_n ? static_cast<float>(_lat_sum[i] / _lat_n) : 0, _lat_sum[i] = 0;
      _lat_n = 0;
      _fps = static_cast<float>((s.frames - _frames_at_last) * 1000.0 / (t - _fps_t0_ms));
      _frames_at_last = s.frames;
      _fps_t0_ms = t;
    }
    if (t - t0 >= 1000) {
      const double cpu = thread_cpu_s();
      std::lock_guard<std::mutex> l(_m);
      _dload = busy / ((t - t0) / 1000.0);
      _dcpu = (cpu - cpu_t0) / ((t - t0) / 1000.0);
      cpu_t0 = cpu;
      busy = 0;
      t0 = t;
    }
  }
}

// Decode thread, from inside decode(): a frame is complete. The block in hand carried the end of its field.
void Radio::on_frame(const Frame &f) {
  for (int i = 0; i < 3; i++) _lat_sum[i] += _lat_blk[i];
  _lat_sum[3] += std::chrono::duration<double, std::milli>(Clock::now() - _lat_t).count();
  // the field went out when the next one's vertical sync began: its lines are from (lines a field - its first line) down
  // to (lines a field - its first line - its lines) line periods old then. A strip went out at its last line: its
  // (y1 - y0) / 2 field lines (a field picture's: y1 - y0) are from none to that many line periods old
  const bool strip = f.y1 - f.y0 < f.height;
  _lat_sum[4] += (strip ? (f.y1 - f.y0) / (f.field >= 0 ? 2.0 : 4.0) : f.std->field_lines + 0.5 - f.std->window.first_line - f.std->window.lines / 2.0) * f.std->T_us / 1e3;
  _lat_n++;
  if (_live == static_cast<int>(Kind::Analog)) _frames(f);
}

void Radio::scan_analog(Bank &b) {
  const double req = _plan[_step].hz;
  if (std::fabs(b.centre_hz + b.shift_hz - req) > 1e3 || b.fs != kFs) return;
  if (_settle < 0) {
    _settle = kSettleBanks;
    _cap.clear();
    _cap_need = static_cast<size_t>((_survey_now ? _survey_dwell : kPsdSpan) * kFs);  // first just enough for the spectrum
    _humps.clear();
  }
  if (_settle > 0) {
    _settle--;
    _cap_last_seq = b.seq;
    return;
  }
  if (!_cap.empty() && b.seq != _cap_last_seq + 1) _cap.clear();  // a gap: start the capture over
  _cap_last_seq = b.seq;
  _cap_centre = b.centre_hz;
  const size_t ns = b.data.size() / 8;
  const uint8_t *p = b.data.data();
  for (size_t i = 0; i < ns && _cap.size() < _cap_need; i++) {
    uint64_t w;
    std::memcpy(&w, p + 8 * i, 8);
    _cap.emplace_back(static_cast<int16_t>(wsdr::la_i(w)), static_cast<int16_t>(wsdr::la_q(w)));
  }
  if (_cap.size() < _cap_need) return;
  if (_survey_now) return survey_step();
  if (_cap_need < static_cast<size_t>(kCapture * kFs)) {
    // spectrum first: a step with no candidate is done now; otherwise keep capturing for the sync check
    std::vector<cf> x(_cap.size());
    for (size_t i = 0; i < _cap.size(); i++) x[i] = cf(_cap[i].real(), _cap[i].imag());
    Psd psd(1024);
    psd.add(x.data(), x.size());
    _humps = find_humps(psd.db(), kFs, kEdge);
    if (!_humps.empty()) {
      _cap_need = static_cast<size_t>(kCapture * kFs);
      return;
    }
  }
  scan_analog_done();
}

// A survey's step: its spectrum out, then the next step, or the first again (radio.h).
void Radio::survey_step() {
  std::vector<cf> x(_cap.size());
  float peak = 0;
  for (size_t i = 0; i < _cap.size(); i++) {
    x[i] = cf(_cap[i].real(), _cap[i].imag());
    peak = std::max(peak, std::max(std::fabs(x[i].real()), std::fabs(x[i].imag())));
  }
  Psd psd(1024);
  psd.add(x.data(), x.size());
  const auto db = psd.db();
  double gain;
  {
    std::lock_guard<std::mutex> l(_m);
    gain = _gain_now;
  }
  char head[256];
  std::snprintf(head, sizeof head,
                "{\"survey\":{\"sweep\":%llu,\"step\":%zu,\"steps\":%zu,\"centre_hz\":%.0f,\"fs\":%.0f,\"gain_db\":%.1f,"
                "\"seconds\":%.4f,\"peak\":%.0f,\"db\":[",
                (unsigned long long)_survey_sweep, _step, _plan.size(), _cap_centre, kFs, gain, x.size() / kFs, peak);
  std::string o = head;
  char v[16];
  for (size_t i = 0; i < db.size(); i++) std::snprintf(v, sizeof v, i ? ",%.1f" : "%.1f", db[i]), o += v;
  o += "]}}\n";
  std::fputs(o.c_str(), stderr);
  _cap.clear();
  if (_step + 1 < _plan.size()) {
    scan_next();
  } else {  // the sweep is done: again from the first step
    _survey_sweep++;
    _step = 0;
    _settle = -1;
    tune(_plan[0].hz, 1, _plan[0].kind);
  }
}

void Radio::scan_analog_done() {
  const double centre = _cap_centre;  // the samples are centred on the hardware centre, not the request
  scan_next();
  std::vector<cf> x(_humps.empty() ? 0 : _cap.size());
  for (size_t i = 0; i < x.size(); i++) x[i] = cf(_cap[i].real(), _cap[i].imag());
  std::vector<Pilot> found;
  for (const auto &h : _humps) {
    const auto vc = check_video(x.data(), x.size(), kFs, h.offset_hz);
    const double mhz = (centre + h.offset_hz) / 1e6;
    KP_LOGI("scan: %.1f MHz hump %+.2f MHz (%.1f MHz wide, %.1f dB) -> %s %s lock %.2f", centre / 1e6,
            h.offset_hz / 1e6, h.width_hz / 1e6, h.snr_db, vc.video ? "VIDEO" : "no video", vc.std_name, vc.lock);
    if (!vc.video) continue;
    Pilot pl;
    pl.kind = Kind::Analog;
    pl.hz = mhz * 1e6;
    const auto *ch = nearest_channel(mhz);
    pl.name = ch ? ch->name : "";
    pl.std_name = vc.std_name;
    pl.snr_db = h.snr_db;
    pl.seen_ms = now_ms();
    found.push_back(pl);
  }
  _cap.clear();
  scan_found(found);
}

void Radio::tick_analog() {
  for (int a = 0; a < 2; a++) _ant_snr[a] = _combiner ? _combiner->snr_db(a) : 0;
}

void Radio::log_status_analog() {
  KP_LOGI("status: watch %.1f MHz, antennas %d (a %.0f b %.0f dB), cpu demod %.0f%% decode %.0f%%, dropped usb "
          "%llu decode %llu, restarts %llu, late banks %llu, missing packets %llu, "
          "reopens %llu, gain retries %u, gain %.0f dB (%u changes) level %.0f (a %.0f b %.0f, %.1f%% clipped), %s %s%s lock %.2f fps %.0f, acq %llu lost %llu rephase %llu, holds %llu, fields "
          "coasted %llu, sync snr %.0f, filter %.0f MHz (%llu changes), cpu time: demod %.0f%% "
          "decode %.0f%%, usb gaps 2/5/8 ms: %llu/%llu/%llu, latency usb queue %.1f demod %.1f decode queue %.1f "
          "decode %.1f field %.1f display %.1f screen %.1f = %.1f ms", _watch_hz / 1e6, _ants.load(), _ant_snr[0],
          _ant_snr[1], _load * 100, _dload * 100,
          (unsigned long long)_dropped.load(), (unsigned long long)_ddropped.load(),
          (unsigned long long)(_rx ? _rx->status().restarts : 0), (unsigned long long)(_rx ? _rx->status().late_banks : 0),
          (unsigned long long)(_rx ? _rx->status().missing_packets : 0),
          (unsigned long long)_reopens.load(), _rx ? _rx->status().gain_retries : 0u, _gain_now, _gain_changes, _level_rms, _level_a, _level_b, _level_clip * 100, _vstats.std_name, _vstats.colour ? "colour" : "grey", _vstats.holding ? " held" : "", _vstats.lock_recent, _fps,
          (unsigned long long)_vstats.acquisitions, (unsigned long long)_vstats.losses,
          (unsigned long long)_vstats.rephases, (unsigned long long)_vstats.holds,
          (unsigned long long)_vstats.fields_coasted, _vstats.sync_snr, _vstats.filter_mhz,
          (unsigned long long)_vstats.filter_changes, _cpu * 100, _dcpu * 100,
          (unsigned long long)_usb_gaps[0].load(), (unsigned long long)_usb_gaps[1].load(),
          (unsigned long long)_usb_gaps[2].load(), _lat[0], _lat[1], _lat[2], _lat[3], _lat[4],
          _display_ms.load(), _screen_ms.load(), now_analog().latency_ms);
}

// A picture is coming: most lines find their hsync, or the signal is weak and the decoder holds its grid by the
// fold of the lines (holding; lock_recent is then the few lines that still find theirs).
namespace {
bool locked(const DecoderStats &s) { return !s.acquiring && (s.lock_recent > 0.5f || s.holding); }
}  // namespace

Radio::WatchNow Radio::now_analog() {
  WatchNow w;
  w.locked = locked(_vstats);
  w.fps = _fps;
  w.bars = w.locked ? snr_bars(_snr_db) : 0;
  w.load = std::max(_load, _dload);
  w.latency_ms = _lat[4] > 0 ? _lat[0] + _lat[1] + _lat[2] + _lat[3] + _lat[4] + _display_ms + _screen_ms : 0;
  return w;
}

void Radio::status_analog(std::ostream &o) {
  const bool watching = _mode == Mode::Watch;
  static const char *stds[] = {"auto", "ntsc", "pal"};
  o << ",\"decode_load\":" << _dload << ",\"std_force\":\"" << stds[std::clamp(_std_force.load(), 0, 2)] << "\"";
  if (watching && _ants == 2) o << ",\"ant_snr_db\":[" << _ant_snr[0] << "," << _ant_snr[1] << "]";
  if (watching && _snr_db >= 0) o << ",\"snr_db\":" << _snr_db;
  if (watching)
    o << ",\"level\":" << _level_rms << ",\"level_ant\":[" << _level_a << "," << _level_b << "],\"level_clipped\":"
      << _level_clip << ",\"gain_changes\":" << _gain_changes;
  if (watching && _lat[4] > 0) {
    o << ",\"latency\":{\"usb_q\":" << _lat[0] << ",\"demod\":" << _lat[1] << ",\"decode_q\":" << _lat[2]
      << ",\"decode\":" << _lat[3] << ",\"field\":" << _lat[4] << ",\"display\":" << _display_ms.load();
    if (_screen_ms > 0) o << ",\"screen\":" << _screen_ms.load();
    o << ",\"total\":" << now_analog().latency_ms << "}";
  }
  o << ",\"video\":{\"locked\":" << (locked(_vstats) ? "true" : "false")
    << ",\"holding\":" << (_vstats.holding ? "true" : "false") << ",\"filter_mhz\":" << _vstats.filter_mhz
    << ",\"lock\":" << _vstats.lock_recent << ",\"std\":\"" << _vstats.std_name << "\",\"fps\":" << _fps
    << ",\"acquisitions\":" << _vstats.acquisitions << ",\"losses\":" << _vstats.losses
    << ",\"rephases\":" << _vstats.rephases << ",\"colour\":" << (_vstats.colour ? "true" : "false") << "}";
}

}  // namespace kp
