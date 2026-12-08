// kp_replay: run kepyur's scanner DSP and video decoder over a recording (.cs16 + .json from wsdr_probe,
// or .sigmf-data + .sigmf-meta) and print lock numbers. The bench for lock robustness.
//
//   kp_replay REC.cs16 [--offset HZ] [--start S] [--seconds S] [--cnr DB] [--frames] [--woven] [--comb] [--comb-chroma] [--fine-sync]
//       [--fields] [-v] [--no-levels] [--no-flywheel] [--no-hold] [--no-coast] [--no-filter]
//       the last five: what the decoder does to keep a weak signal's picture, each off to see the others by
//       themselves (DecoderOpts)
//       --comb-chroma: the comb filter for colour only, the brightness as without it (PictureOpts::comb_chroma)
//       --comb-luma MHZ: with --comb, the brightness rolled off from MHZ at the most (DecoderOpts::comb_luma_mhz)
//       --fields: each field as a picture of its own, its lines once each (PictureOpts::field_pictures): --frames
//       then writes 720 x 242 (NTSC; PAL 720 x 288) rgb0 pictures. Which field each is goes to stderr: the size and
//       the first picture's field as it comes, and at the end the pictures that did not alternate
//   kp_replay REC.cs16 [--filter-on X] [--filter-off Y] [--filter-depths D] [--filter-min MHZ] [--filter-max MHZ]
//       [--filter-mhz N] [--filter-tuned]
//       the channel filter's thresholds and widths (ChannelFilterTuning), to try others; --filter-mhz: N MHz wide
//       whatever the sync's noise (0: out). --filter-tuned: the proposed thresholds (ChannelFilterTuning::tuned).
//   --click-repair: the clicks of a weak signal taken out of the discriminator's output (dsp/click_repair.h)
//   kp_replay REC.cs16 --b REC-b.cs16 [--only-b] [--select] [--skew N]
//       the second antenna's recording beside it (kepyur's own two-antenna recordings): both are combined
//       (dsp/combine.h) and decoded. --only-b: antenna B alone, to compare. --select: the cleaner antenna alone
//       instead of the two combined (Diversity: Best). --skew: samples B leads A, instead of the built-in value;
//       what the recording itself shows is printed first.
//   kp_replay REC.cs16 --frames | ffplay -f rawvideo -pixel_format rgb0 -video_size 720x484 -i -
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "combine.h"
#include "log.h"
#include "spectrum.h"
#include "video.h"

using namespace kp;

static double json_number(const std::string &txt, const char *key) {
  const auto p = txt.find(std::string("\"") + key + "\"");
  if (p == std::string::npos) return NAN;
  const auto c = txt.find(':', p + std::strlen(key) + 2);  // after the key (sigmf keys contain ':')
  return std::atof(txt.c_str() + c + 1);
}

int main(int argc, char **argv) {
  std::string file, file_b;
  double offset = NAN, start = 0, seconds = 0, cnr = 0, fs = 40e6, mix = 0;
  bool frames = false, woven = false, as20 = false, comb = false, comb_chroma = false, smooth = false, field_pictures = false, only_b = false, select = false;
  int skew = -1;
  DecoderOpts o;
  for (int i = 1; i < argc; i++) {
    const std::string k = argv[i];
    auto v = [&] { return i + 1 < argc ? argv[++i] : (std::fprintf(stderr, "missing value\n"), std::exit(2), ""); };
    if (k == "--offset") offset = std::atof(v());
    else if (k == "--start") start = std::atof(v());
    else if (k == "--seconds") seconds = std::atof(v());
    else if (k == "--cnr") cnr = std::atof(v());
    else if (k == "--fs") fs = std::atof(v());
    else if (k == "--mix") mix = std::atof(v());
    else if (k == "--as20") as20 = true;  // emulate the adapter at 20 MS/s: ~18.4 MHz filter, decimate by 2  // shift the recording by HZ (scanner edge tests)
    else if (k == "--frames") frames = true;
    else if (k == "--woven") woven = true;
    else if (k == "--comb") comb = true;
    else if (k == "--comb-chroma") comb_chroma = true;
    else if (k == "--comb-luma") o.comb_luma_mhz = static_cast<float>(std::atof(v()));
    else if (k == "--fields") field_pictures = true;
    else if (k == "--no-colour") o.colour = false;  // grey pictures: the brightness alone (DecoderOpts::colour)
    else if (k == "--smooth-lines") smooth = true;
    else if (k == "--no-levels") o.follow_levels = false;
    else if (k == "--no-flywheel") o.flywheel = false;
    else if (k == "--no-hold") o.hold = false;
    else if (k == "--fine-sync") o.fine_sync = true;
    else if (k == "--no-coast") o.coast = false;
    else if (k == "--no-filter") o.channel_filter = false;
    else if (k == "--filter-tuned") o.filter = ChannelFilterTuning::tuned();
    else if (k == "--filter-on") o.filter.on = static_cast<float>(std::atof(v()));
    else if (k == "--filter-off") o.filter.off = static_cast<float>(std::atof(v()));
    else if (k == "--filter-mhz") o.filter.force_mhz = static_cast<float>(std::atof(v()));
    else if (k == "--filter-depths") o.filter.depths = static_cast<float>(std::atof(v()));
    else if (k == "--filter-min") o.filter.min_mhz = static_cast<float>(std::atof(v()));
    else if (k == "--filter-max") o.filter.max_mhz = static_cast<float>(std::atof(v()));
    else if (k == "--click-repair") o.click_repair = true;
    else if (k == "--b") file_b = v();
    else if (k == "--only-b") only_b = true;
    else if (k == "--select") select = true;
    else if (k == "--skew") skew = std::atoi(v());
    else if (k == "-v") set_log_debug(true);
    else if (k[0] != '-') file = k;
    else {
      std::fprintf(stderr, "usage: kp_replay REC.cs16 [--offset HZ] [--start S] [--seconds S] [--cnr DB] [--frames] [--woven] [--comb] [--comb-chroma] [--comb-luma MHZ] [--fine-sync] [--fields] [-v]\n"
                           "       [--no-levels] [--no-flywheel] [--no-hold] [--no-coast] [--no-filter]\n");
      std::fprintf(stderr, "usage: kp_replay REC.cs16 [--offset HZ] [--start S] [--seconds S] [--cnr DB] [--frames] [--woven] [--comb] [-v]\n"
                           "       [--no-levels] [--no-flywheel] [--no-hold] [--no-coast] [--no-filter]\n"
                           "       [--filter-on X] [--filter-off Y] [--filter-depths D] [--filter-min MHZ] [--filter-max MHZ]\n"
                           "       [--filter-mhz N] [--filter-tuned]\n");
      std::fprintf(stderr, "usage: kp_replay REC.cs16 [--offset HZ] [--start S] [--seconds S] [--cnr DB] [--frames] [--woven] [--comb] [-v]\n"
                           "       [--no-levels] [--no-flywheel] [--no-hold] [--no-coast] [--no-filter] [--click-repair]\n");
      return 2;
    }
  }
  if (file.empty()) return 2;
  double centre = NAN;
  {
    const auto dot = file.rfind('.');
    const std::string base = file.substr(0, dot), ext = file.substr(dot);
    std::ifstream m(ext == ".sigmf-data" ? base + ".sigmf-meta" : base + ".json");
    if (m) {
      const std::string txt((std::istreambuf_iterator<char>(m)), {});
      double r = json_number(txt, ext == ".sigmf-data" ? "core:sample_rate" : "sample_rate");
      if (!std::isnan(r)) fs = r;
      if (ext == ".sigmf-data") centre = json_number(txt, "core:frequency");
      else if (!std::isnan(json_number(txt, "centre_hz"))) {
        centre = json_number(txt, "centre_hz");  // kepyur's own recordings
      } else {
        const double ch = json_number(txt, "channel") + (fs >= 40e6 ? 2 : 0);  // primary -> centre at BW40
        centre = (5000 + 5 * ch) * 1e6;
      }
    }
  }
  FILE *f = std::fopen(file.c_str(), "rb");
  if (!f) {
    std::perror(file.c_str());
    return 1;
  }
  FILE *fb = nullptr;  // antenna B: the same layout, sample for sample
  if (!file_b.empty() && !(fb = std::fopen(file_b.c_str(), "rb"))) {
    std::perror(file_b.c_str());
    return 1;
  }
  const auto seek = [&](long byte) {
    std::fseek(f, byte, SEEK_SET);
    if (fb) std::fseek(fb, byte, SEEK_SET);
  };
  seek(static_cast<long>(start * fs) * 4);
  const size_t total = seconds > 0 ? static_cast<size_t>(seconds * fs) : SIZE_MAX;

  std::vector<int16_t> raw(2 * 65536), raw_b(2 * 65536);
  std::vector<cf> x(65536), xb(65536);
  double mix_ph = 0;
  auto read_block = [&](size_t want) -> size_t {
    size_t n = std::fread(raw.data(), 4, std::min<size_t>(want, 65536), f);
    if (fb) n = std::min(n, std::fread(raw_b.data(), 4, n, fb));  // (a B that ends early ends the replay)
    for (size_t i = 0; i < n; i++) x[i] = cf(raw[2 * i] / 16.f, raw[2 * i + 1] / 16.f);
    if (fb)
      for (size_t i = 0; i < n; i++) xb[i] = cf(raw_b[2 * i] / 16.f, raw_b[2 * i + 1] / 16.f);
    if (mix != 0)
      for (size_t i = 0; i < n; i++) {
        const cf rot(static_cast<float>(std::cos(mix_ph)), static_cast<float>(std::sin(mix_ph)));
        x[i] *= rot;
        xb[i] *= rot;
        mix_ph = std::fmod(mix_ph + 2 * M_PI * mix / fs, 2 * M_PI);
      }
    return n;
  };

  // ---- scanner view of the first 25 ms: humps + sync check ----
  {
    const long pos = std::ftell(f);
    const size_t want = static_cast<size_t>(0.1 * fs);
    std::vector<cf> buf, buf_b;
    while (buf.size() < want) {
      const size_t n = read_block(want - buf.size());
      if (!n) break;
      buf.insert(buf.end(), x.begin(), x.begin() + n);
      if (fb) buf_b.insert(buf_b.end(), xb.begin(), xb.begin() + n);
    }
    if (fb && buf.size() > 4096) {
      // where the two antennas line up: A against B at each lag (B leads A by `lag` samples), DC out of both
      const size_t n = std::min<size_t>(buf.size(), 1 << 19);
      std::complex<double> ma{}, mb{};
      for (size_t i = 0; i < n; i++) ma += buf[i], mb += buf_b[i];
      ma /= double(n), mb /= double(n);
      const int lo = -4, hi = 16;
      std::vector<double> c(hi - lo + 1);
      int best = 0;
      for (int lag = lo; lag <= hi; lag++) {
        std::complex<double> acc{};
        for (size_t i = hi; i + hi < n; i++)
          acc += (std::complex<double>(buf[i]) - ma) * std::conj(std::complex<double>(buf_b[i - lag]) - mb);
        c[lag - lo] = std::abs(acc);
        if (c[lag - lo] > c[best - lo]) best = lag;
      }
      double frac = best;
      if (best > lo && best < hi) {  // the peak of the parabola through the three largest
        const double l = c[best - 1 - lo], m = c[best - lo], r = c[best + 1 - lo];
        frac += 0.5 * (l - r) / (l - 2 * m + r);
      }
      std::fprintf(stderr, "antennas: B leads A by %.1f samples = %.0f ns in this recording (built in: %.0f ns)\n", frac,
                   frac / fs * 1e9, Combiner::kLeadNs);
    }
    Psd psd(1024);
    psd.add(buf.data(), std::min(buf.size(), static_cast<size_t>(0.025 * fs)));
    const auto humps = find_humps(psd.db(), fs, 0.42 * fs);
    std::fprintf(stderr, "scan: %zu hump(s) in +-%.0f MHz around %.1f MHz\n", humps.size(), 0.42 * fs / 1e6, centre / 1e6);
    for (const auto &h : humps) {
      const auto vc = check_video(buf.data(), buf.size(), fs, h.offset_hz);
      const double mhz = (centre + h.offset_hz - mix) / 1e6;  // --mix moves the signal, not the centre
      const auto *ch = nearest_channel(mhz);
      std::fprintf(stderr, "  %+.2f MHz (%.1f MHz %s) width %.1f MHz snr %.1f dB -> %s %s lock %.2f dev %.1f MHz\n",
                   h.offset_hz / 1e6, mhz, ch ? ch->name : "--", h.width_hz / 1e6, h.snr_db,
                   vc.video ? "VIDEO" : "no video", vc.std_name, vc.lock, vc.dev_mhz);
      if (std::isnan(offset) && vc.video) offset = h.offset_hz;
    }
    seek(pos);
  }
  if (std::isnan(offset)) {
    std::fprintf(stderr, "no video found; pass --offset\n");
    offset = -1e6;
  }

  // ---- decode ----
  // --as20: a 63-tap low-pass at 9.2 MHz (the chip's BW20 filter is ~18.4 MHz at -3 dB), then every other
  // sample; in place
  std::vector<float> h20(63);
  std::vector<cf> hist20(62, cf{});
  for (int i = 0; i < 63; i++) {
    const double k = i - 31, w = 0.42 - 0.5 * std::cos(2 * M_PI * i / 62) + 0.08 * std::cos(4 * M_PI * i / 62);
    h20[i] = static_cast<float>((k == 0 ? 2 * 9.2e6 / 40e6 : std::sin(2 * M_PI * 9.2e6 / 40e6 * k) / (M_PI * k)) * w);
  }
  int ph20 = 0, ph20_b = 0;
  std::vector<cf> hist20_b(62, cf{});
  auto dec20 = [&](cf *xs, size_t n, std::vector<cf> &hist20, int &ph20) -> size_t {
    std::vector<cf> w(hist20);
    w.insert(w.end(), xs, xs + n);
    size_t o = 0;
    for (size_t i = 62; i < w.size(); i++) {
      if ((ph20++ & 1) == 0) {
        cf acc{};
        for (int t = 0; t < 63; t++) acc += w[i - t] * h20[t];
        xs[o++] = acc;
      }
    }
    hist20.assign(w.end() - 62, w.end());
    return o;
  };
  const double fs_dec = as20 ? fs / 2 : fs;
  o.fields = !woven;
  PictureOpts pic;
  pic.comb = comb;
  pic.comb_chroma = comb_chroma;
  pic.field_pictures = field_pictures && !woven;
  pic.smooth_lines = smooth;
  int fw = 0, fh = 0;
  // --fields: pictures so far, the field of the last one, and the pictures whose field was the one before's again
  uint64_t field_no = 0;
  int field_was = -1;
  std::vector<uint64_t> field_repeats;
  FrontEnd fe(fs_dec, offset, [&](const Frame &fr) {
    if (fr.field >= 0) {
      if (!field_no)
        std::fprintf(stderr, "fields: pictures are %d x %d rgb0 (%s), a field each, its lines once. Picture 0 is the %s "
                     "field and they alternate (exceptions are listed at the end). Top field: row k is line 2k of the "
                     "%d-line frame; bottom field: row k is line 2k+1 (half a field row lower).\n",
                     fr.width, fr.height, fr.std->name, fr.field == 1 ? "top" : "bottom", 2 * fr.height);
      else if (fr.field == field_was) field_repeats.push_back(field_no);
      field_was = fr.field;
      field_no++;
    }
    fw = fr.width;
    fh = fr.height;
    if (frames) std::fwrite(fr.data, 1, static_cast<size_t>(fr.width) * fr.height * 4, stdout);
  }, o, pic);
  std::mt19937 rng(1);
  std::normal_distribution<float> nd(0.f, 1.f);
  float noise_sd = 0;
  if (cnr > 0) {  // add white noise for this carrier-to-noise ratio in an 18 MHz video channel
    double p = 0;
    const size_t n = read_block(1 << 16);
    for (size_t i = 0; i < n; i++) p += std::norm(x[i]);
    p /= std::max<size_t>(1, n);
    // p is ~all signal (the recordings are ~30 dB above the floor); noise spreads over the whole fs
    const double noise_total = p / std::pow(10, cnr / 10) * (fs / 18e6);
    noise_sd = static_cast<float>(std::sqrt(noise_total / 2));
    seek(static_cast<long>(start * fs) * 4);
    std::fprintf(stderr, "adding noise: sd %.1f per component (input power %.1f)\n", noise_sd, p);
  }
  Combiner combiner(skew >= 0 ? skew : Combiner::skew_for(fs_dec), select);
  const bool both = fb && !only_b;
  std::vector<float> dbuf;
  double t_demod = 0, t_decode = 0, t_combine = 0;
  size_t done = 0, next_report = static_cast<size_t>(fs);
  // the sync's snr and the filter's width, block by block: the mean of the one, the time at each of the other
  double snr_sum = 0;
  size_t snr_n = 0, blocks = 0;
  std::vector<size_t> at_width(32, 0);
  uint64_t last_frames = 0;
  const auto t0 = std::chrono::steady_clock::now();
  while (done < total) {
    const size_t n = read_block(std::min<size_t>(65536, total - done));
    if (!n) break;
    if (noise_sd > 0)
      for (size_t i = 0; i < n; i++) x[i] += cf(noise_sd * nd(rng), noise_sd * nd(rng));
    if (noise_sd > 0 && fb)  // (its own noise: what two antennas are for)
      for (size_t i = 0; i < n; i++) xb[i] += cf(noise_sd * nd(rng), noise_sd * nd(rng));
    if (only_b) std::copy(xb.begin(), xb.begin() + n, x.begin());
    size_t nn = n;
    if (as20) {
      nn = dec20(x.data(), n, hist20, ph20);
      if (both) dec20(xb.data(), n, hist20_b, ph20_b);
    }
    const auto tc = std::chrono::steady_clock::now();
    if (both) combiner.process(x.data(), xb.data(), nn);
    const auto ta = std::chrono::steady_clock::now();
    t_combine += std::chrono::duration<double>(ta - tc).count();
    fe.demod(x.data(), nn, dbuf);
    const auto tb = std::chrono::steady_clock::now();
    fe.decode(dbuf);
    t_demod += std::chrono::duration<double>(tb - ta).count();
    t_decode += std::chrono::duration<double>(std::chrono::steady_clock::now() - tb).count();
    done += n;
    {
      const auto s = fe.stats();
      blocks++;
      at_width[static_cast<size_t>(std::clamp(std::lround(s.filter_mhz), 0L, 31L))]++;
      if (!s.acquiring && s.sync_snr > 0) snr_sum += s.sync_snr, snr_n++;
    }
    if (done >= next_report) {
      next_report += static_cast<size_t>(fs);
      const auto s = fe.stats();
      std::fprintf(stderr, "t=%5.1fs %s %s lock(recent) %.2f lines %llu/%llu fields %llu frames +%llu acq %llu lost %llu tip %.2f blank %.2f sync snr %.1f filter %.0f MHz%s colour %s (burst err %.2f)\n",
                   done / fs, s.acquiring ? "ACQ " : "LOCK", s.std_name, s.lock_recent, (unsigned long long)s.lines_locked,
                   (unsigned long long)s.lines, (unsigned long long)s.fields, (unsigned long long)(s.frames - last_frames),
                   (unsigned long long)s.acquisitions, (unsigned long long)s.losses, s.tip, s.blank, s.sync_snr, s.filter_mhz,
                   s.holding ? " held" : "", s.colour ? "on" : "off", s.burst_err);
      if (both) std::fprintf(stderr, "         antennas: a %.1f dB, b %.1f dB\n", combiner.snr_db(0), combiner.snr_db(1));
      last_frames = s.frames;
    }
  }
  const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const auto s = fe.stats();
  std::fprintf(stderr, "done: %.2f s of IQ in %.2f s (%.1fx realtime), offset %+.3f MHz, frames %llu (%dx%d), "
               "acquisitions %llu, losses %llu, re-phases %llu, level jumps %llu, fields coasted %llu put right %llu, holds %llu, "
               "filter changes %llu, lines locked %.1f%%\n",
               done / fs, dt, done / fs / dt, offset / 1e6, (unsigned long long)s.frames, fw, fh,
               (unsigned long long)s.acquisitions, (unsigned long long)s.losses, (unsigned long long)s.rephases,
               (unsigned long long)s.level_jumps, (unsigned long long)s.fields_coasted, (unsigned long long)s.starts_put_right,
               (unsigned long long)s.holds, (unsigned long long)s.filter_changes,
               s.lines ? 100.0 * s.lines_locked / s.lines : 0.0);
  if (field_no) {
    std::fprintf(stderr, "fields: %llu pictures, %zu with the same field as the one before:", (unsigned long long)field_no,
                 field_repeats.size());
    for (uint64_t at : field_repeats) std::fprintf(stderr, " %llu", (unsigned long long)at);
    std::fprintf(stderr, "\n");
  }
  std::fprintf(stderr, "filter: mean sync snr %.1f, time at", snr_n ? snr_sum / snr_n : 0.0);
  for (size_t w = 0; w < at_width.size(); w++)
    if (at_width[w]) std::fprintf(stderr, " %zu MHz %.0f%%", w, 100.0 * at_width[w] / std::max<size_t>(1, blocks));
  std::fprintf(stderr, "\n");
  if (o.click_repair)
    std::fprintf(stderr, "click repair: %llu clicks (%.0f a second), %llu dips evened out (%.0f a second)\n",
                 (unsigned long long)s.clicks, s.clicks / (done / fs), (unsigned long long)s.dips, s.dips / (done / fs));
  if (both && select) std::fprintf(stderr, "select: %lu switches (%.0f a second)\n", combiner.switches(), combiner.switches() / (done / fs));
  std::fprintf(stderr, "cpu per second of IQ: combine %.0f ms, demod %.0f ms, decode %.0f ms\n",
               t_combine / (done / fs) * 1e3, t_demod / (done / fs) * 1e3, t_decode / (done / fs) * 1e3);
  return 0;
}
