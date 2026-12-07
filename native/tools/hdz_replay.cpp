// hdz_replay: run the native HDZero decoder over files on a PC.
//
//   hdz_replay --coef-from-bits CELLS_FILE FRAME OUT_PREFIX   coefficients of one frame of a picture-stream dump
//   hdz_replay REC.cs16 --bench [--offset HZ] [--avg N] [--chunk PAIRS]
//       load the recording into memory, decode it three times, print the best speed and the time per stage
//   hdz_replay --picture MODE CELLS_FILE                     one Nano 90 picture (720p60, 540p90 or 540p60) to stdout
//   hdz_replay --from-bits CELLS_FILE [--frame N]             RGBX frames (960 x 720 x 4) of a dump to stdout
//   hdz_replay REC.cs16 [--offset HZ|auto] [--start S] [--seconds S] [--avg N] [--chunk PAIRS] [--frames | --bits OUT]
//       [--format legacy|720p60|540p90|540p60] [--msps 40|20]
//       decode a recording (40 MS/s by default), read and pushed in chunks of PAIRS (default 65536); prints the status and the
//       speed (wall time of push against recording time). --frames: RGBX frames to stdout (the text then goes to
//       stderr); --bits: the front end alone, every frame's picture stream (layout.max_cells bytes) to OUT
//   hdz_replay REC.cs16 --b REC-b.cs16 [--select] ...
//       the second antenna's recording beside it: both decoded together. --select: one at a time instead
//       (Diversity "Best": AntennaSelect in front of the one-antenna decoder, as the radio runs it, a decision
//       per chunk of 4096 pairs); how often it changed antenna goes to stderr
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "blocks.h"
#include "centre.h"
#include "frontend.h"
#include "hdz.h"
#include "select.h"

namespace {

[[noreturn]] void die(const char *msg, const char *arg = "") {
  std::fprintf(stderr, "hdz_replay: %s%s\n", msg, arg);
  std::exit(2);
}

// Frame `frame` of a picture-stream dump (STREAM bytes per frame), padded with 0 to the whole grid.
std::vector<uint8_t> read_cells(const char *path, long frame) {
  FILE *f = std::fopen(path, "rb");
  if (!f) die("cannot open ", path);
  std::vector<uint8_t> cells(size_t(hdz::ROWS) * hdz::UNITS * hdz::UNIT, 0);
  if (std::fseek(f, long(frame * hdz::STREAM), SEEK_SET) != 0 || std::fread(cells.data(), 1, hdz::STREAM, f) != hdz::STREAM)
    die("no such frame in ", path);
  std::fclose(f);
  return cells;
}

void write(const std::string &path, const std::vector<int32_t> &v) {
  FILE *f = std::fopen(path.c_str(), "wb");
  if (!f || std::fwrite(v.data(), sizeof(int32_t), v.size(), f) != v.size() || std::fclose(f) != 0) die("cannot write ", path.c_str());
}

int coef_from_bits(const char *cells_file, long frame, const std::string &prefix) {
  const auto cells = read_cells(cells_file, frame);
  std::vector<int32_t> lcoef(size_t(hdz::ROWS) * 2 * hdz::UNITS * 64), ccoef(lcoef.size());
  uint8_t luma[2][88], chroma[2][36];
  for (size_t u = 0; u < size_t(hdz::ROWS) * hdz::UNITS; u++) {  // units row by row; 2 luma blocks, Cb, Cr each
    hdz::unit_bits(&cells[u * hdz::UNIT], luma, chroma);
    for (int j = 0; j < 2; j++) {
      hdz::luma_coefficients(luma[j], &lcoef[(2 * u + j) * 64]);
      hdz::chroma_coefficients(chroma[j], &ccoef[(2 * u + j) * 64]);
    }
  }
  write(prefix + ".lcoef", lcoef);
  write(prefix + ".ccoef", ccoef);
  return 0;
}

int from_bits(const char *cells_file, long only) {
  FILE *f = std::fopen(cells_file, "rb");
  if (!f) die("cannot open ", cells_file);
  std::vector<uint8_t> cells(hdz::STREAM), rgbx(size_t(hdz::W) * hdz::H * 4);
  if (only >= 0 && std::fseek(f, long(only * hdz::STREAM), SEEK_SET) != 0) die("no such frame in ", cells_file);
  long n = 0;
  while (std::fread(cells.data(), 1, hdz::STREAM, f) == hdz::STREAM) {
    hdz::decode_frame(cells.data(), cells.size(), rgbx.data());
    if (std::fwrite(rgbx.data(), 1, rgbx.size(), stdout) != rgbx.size()) die("cannot write frames");
    n++;
    if (only >= 0) break;
  }
  std::fclose(f);
  if (n == 0) die("no such frame in ", cells_file);
  return 0;
}

int picture(const std::string &mode, const char *path) {
  const hdz::PictureLayout *layout;
  if (mode == "720p60") layout = &hdz::NANO_720P60;
  else if (mode == "540p90") layout = &hdz::NANO_540P90;
  else if (mode == "540p60") layout = &hdz::NANO_540P60;
  else die("expected 720p60, 540p90 or 540p60, got ", mode.c_str());

  FILE *f = std::fopen(path, "rb");
  if (!f) die("cannot open ", path);
  std::vector<uint8_t> cells(layout->max_cells + 1), rgbx(size_t(layout->width) * layout->height * 4);
  const size_t n = std::fread(cells.data(), 1, cells.size(), f);
  if (std::ferror(f)) die("cannot read ", path);
  std::fclose(f);
  if (!n || n > layout->max_cells) die("expected one nonempty picture in ", path);
  layout->decode(cells.data(), n, rgbx.data());
  if (std::fwrite(rgbx.data(), 1, rgbx.size(), stdout) != rgbx.size()) die("cannot write frame");
  return 0;
}

struct Args {
  const char *rec = nullptr, *bits = nullptr, *b = nullptr;  // b: the second antenna's recording
  double offset = -1.98e6, start = 0, seconds = 1e30, snr = 99;  // snr: dB of white noise to add (99: none)
  int avg = 8, input_msps = 40;
  bool auto_offset = false;
  hdz::Format format = hdz::Format::Legacy;
  double fs() const { return input_msps * 1e6; }
  size_t chunk = 65536;
  bool frames = false, bench = false, osd = false, select = false;
};

void print_status(const hdz::Status &s, double speed, FILE *to) {
  std::fprintf(to, "frames %llu locked %d carrier %.0f Hz clock %.1f ppm evm %.1f dB dropped %llu speed %.1f x real time\n",
               (unsigned long long)s.frames, int(s.locked), s.carrier_hz, s.clock_ppm, s.evm_db, (unsigned long long)s.dropped, speed);
}

// The data link: packets, the status packet's bytes, the OSD as text ('#': a symbol of the goggles' font).
void print_osd(const hdz::Osd &o, FILE *to) {
  std::fprintf(to, "link packets %llu bad %llu status", (unsigned long long)o.packets, (unsigned long long)o.bad);
  for (int i = 0; i < 15 && o.have_status; i++) std::fprintf(to, " %02x", o.status[i]);
  std::fprintf(to, "%s osd %d x %d\n", o.have_status ? "" : " none", o.cols, o.rows);
  for (int r = 0; r < o.rows; r++) {
    std::fputc('|', to);
    for (int c = 0; c < o.cols; c++) std::fputc(o.cell[r][c] == 0 ? ' ' : o.cell[r][c] > 32 && o.cell[r][c] < 127 ? o.cell[r][c] : '#', to);
    std::fputs("|\n", to);
  }
}

int replay(const Args &a) {
  FILE *in = std::fopen(a.rec, "rb");
  if (!in) die("cannot open ", a.rec);
  if (a.start > 0 && std::fseek(in,long(a.start * a.fs()) * 4, SEEK_SET) != 0) die("cannot seek in ", a.rec);
  FILE *in_b = a.b ? std::fopen(a.b, "rb") : nullptr;
  if (a.b && !in_b) die("cannot open ", a.b);
  if (in_b && a.start > 0 && std::fseek(in_b, long(a.start * a.fs()) * 4, SEEK_SET) != 0) die("cannot seek in ", a.b);
  FILE *bits = a.bits ? std::fopen(a.bits, "wb") : nullptr;
  if (a.bits && !bits) die("cannot write ", a.bits);
  if (a.select && !a.b) die("--select needs --b");
  const int ants = a.b && !a.select ? 2 : 1;
  double offset = a.offset;
  if (a.auto_offset) {  // the first 49 ms (at 20 MS/s) of what will be replayed, then back to where it began
    const auto &lay = hdz::picture(a.format);
    hdz::CentreEstimate ce(a.fs(), 889.0 * lay.msps * 1e6 / 1024);
    const long at = std::ftell(in);
    std::vector<int16_t> e(2 * hdz::CentreEstimate::N);
    while (!ce.done() && std::fread(e.data(), 4, hdz::CentreEstimate::N, in) == size_t(hdz::CentreEstimate::N)) ce.push(e.data(), hdz::CentreEstimate::N);
    std::fseek(in, at, SEEK_SET);
    const auto c = ce.carrier_hz();
    if (!c) die("--offset auto: no band of the format's width in ", a.rec);
    offset = *c + hdz::CentreEstimate::kBiasHz;
    std::fprintf(stderr, "offset auto: band centre %.0f Hz, starting at %.0f Hz\n", *c, offset);
  }
  hdz::AntennaSelect sel(a.input_msps);
  uint64_t on_b = 0, chunks = 0;
  hdz::FrontEnd fe(offset, a.avg, ants, a.format, a.input_msps);  // --bits: the front end alone
  hdz::Decoder dec({offset, a.avg, ants, a.format, a.input_msps});
  hdz::AntennaPrep prep(a.input_msps);
  std::vector<int16_t> buf(2 * a.chunk), buf_b(in_b ? 2 * a.chunk : 0);
  std::vector<uint8_t> padded(fe.layout().max_cells);
  const auto on_cells = [&](const uint8_t *cells, size_t n, int, int) {
    std::memcpy(padded.data(), cells, n);
    std::memset(padded.data() + n, 0, fe.layout().max_cells - n);
    if (std::fwrite(padded.data(), 1, padded.size(), bits) != padded.size()) die("cannot write ", a.bits);
  };
  // --frames keeps the nominal frame rate: while no frame comes (lock lost, VTX off) the last good one is repeated
  // for every frame period of input past the one after it, so a clip keeps real time (spec, Verification 3)
  const size_t frame_bytes = size_t(fe.layout().width) * fe.layout().height * 4;
  std::vector<uint8_t> last(a.frames ? frame_bytes : 0);
  bool have_last = false;
  uint64_t pairs = 0, last_at = 0, repeats = 0;
  const auto out_frame = [&](const uint8_t *rgbx) {
    if (std::fwrite(rgbx, 1, frame_bytes, stdout) != frame_bytes) die("cannot write frames");
  };
  const auto on_frame = [&](const uint8_t *rgbx) {
    if (!a.frames) return;
    out_frame(rgbx);
    std::memcpy(last.data(), rgbx, frame_bytes);
    have_last = true, last_at = pairs, repeats = 0;
  };
  const hdz::FrontEnd::FrameFn cells_fn = on_cells;
  const hdz::Decoder::FrameFn frame_fn = on_frame;
  uint64_t left = uint64_t(std::min(a.seconds * a.fs(), 1e18));
  double wall = 0;
  size_t got;
  // --snr: white noise on each antenna, the recording's power (antenna A's, DC out, by its first chunk) that many
  // dB over the noise inside the signal's 23 MHz. The recording's own noise is still in it.
  std::mt19937 rng(1);
  std::normal_distribution<float> gauss(0.f, 1.f);
  float noise_sd = -1;
  const auto add_noise = [&](int16_t *x, size_t n) {
    if (noise_sd < 0) {
      double p = 0, mi = 0, mq = 0;
      for (size_t i = 0; i < n; i++) mi += x[2 * i], mq += x[2 * i + 1], p += double(x[2 * i]) * x[2 * i] + double(x[2 * i + 1]) * x[2 * i + 1];
      p = p / n - (mi / n) * (mi / n) - (mq / n) * (mq / n);
      noise_sd = float(std::sqrt(p / std::pow(10, a.snr / 10) * a.fs() / (fe.layout().msps == 17 ? 14.5e6 : 23e6) / 2));
    }
    for (size_t i = 0; i < 2 * n; i++) x[i] = int16_t(std::lrint(std::clamp(x[i] + noise_sd * gauss(rng), -32768.f, 32767.f)));
  };
  while (left && (got = std::fread(buf.data(), 4, std::min<uint64_t>(left, a.chunk), in)) > 0) {
    if (a.snr < 99) add_noise(buf.data(), got);
    if (in_b) {
      const size_t got_b = std::fread(buf_b.data(), 4, got, in_b);
      if (a.snr < 99) add_noise(buf_b.data(), got_b);
      if (got_b < got) {
        std::fprintf(stderr, "hdz_replay: %s is shorter than %s: stopped after %.3f s\n", a.b, a.rec, double(pairs + got_b) / a.fs());
        left = got = got_b;  // this last piece, then stop
        if (!got) break;
      }
      if (a.select) {  // (the front end's state as the last chunk left it, as the radio's sample thread has it)
        const hdz::Status st = bits ? fe.status() : dec.status();
        sel.process(buf.data(), buf_b.data(), got, st.locked, st.ant_snr_db[0]);
        on_b += uint64_t(sel.active()), chunks++;
      } else {
        prep.process(buf_b.data(), got);
      }
    }
    const int16_t *b = in_b && !a.select ? buf_b.data() : nullptr;
    const auto t0 = std::chrono::steady_clock::now();
    if (bits) fe.push(buf.data(), got, cells_fn, b);
    else dec.push(buf.data(), got, frame_fn, b);
    wall += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    left -= got, pairs += got;
    // frame periods since the last real frame, less one for the frame that would have come next
    while (a.frames && have_last && (pairs - last_at) * fe.layout().fps >= (repeats + 2) * uint64_t(a.fs())) out_frame(last.data()), repeats++;
  }
  std::fclose(in);
  if (in_b) std::fclose(in_b);
  if (bits && std::fclose(bits) != 0) die("cannot write ", a.bits);
  if (a.frames && std::fflush(stdout) != 0) die("cannot write frames");
  print_status(bits ? fe.status() : dec.status(), wall > 0 ? double(pairs) / a.fs() / wall : 0, a.frames ? stderr : stdout);
  if (a.osd) print_osd(bits ? fe.osd() : dec.osd(), a.frames ? stderr : stdout);
  if (a.select)
    std::fprintf(stderr, "select: %llu switches, %.0f %% of the time on B\n", (unsigned long long)sel.switches(),
                 100.0 * double(on_b) / double(std::max<uint64_t>(chunks, 1)));
  return 0;
}

int bench(const Args &a) {
  FILE *in = std::fopen(a.rec, "rb");
  if (!in) die("cannot open ", a.rec);
  const auto load = [&](FILE *f, const char *name) {  // the part --start / --seconds name
    std::vector<int16_t> iq;
    if (a.start > 0 && std::fseek(f, long(a.start * a.fs()) * 4, SEEK_SET) != 0) die("cannot seek in ", name);
    const size_t most = size_t(std::min(a.seconds * a.fs(), 1e18));
    int16_t buf[8192];
    size_t got;
    while (iq.size() / 2 < most && (got = std::fread(buf, 4, std::min<size_t>(4096, most - iq.size() / 2), f)) > 0) iq.insert(iq.end(), buf, buf + 2 * got);
    std::fclose(f);
    return iq;
  };
  std::vector<int16_t> iq = load(in, a.rec), iq_b;
  if (a.b) {
    FILE *in_b = std::fopen(a.b, "rb");
    if (!in_b) die("cannot open ", a.b);
    iq_b = load(in_b, a.b);
    iq.resize(std::min(iq.size(), iq_b.size())), iq_b.resize(iq.size());
    hdz::AntennaPrep(a.input_msps).process(iq_b.data(), iq.size() / 2);
  }
  const size_t pairs = iq.size() / 2;
  double best = 1e30;
  hdz::Profile prof;
  hdz::Status st{};
  for (int run = 0; run < 3; run++) {
    hdz::Decoder dec({a.offset, a.avg, a.b ? 2 : 1, a.format, a.input_msps});
    uint64_t sink = 0;
    const hdz::Decoder::FrameFn on_frame = [&](const uint8_t *rgbx) { sink += rgbx[0]; };
    const auto t0 = std::chrono::steady_clock::now();
    for (size_t at = 0; at < pairs; at += a.chunk) dec.push(&iq[2 * at], std::min(a.chunk, pairs - at), on_frame, a.b ? &iq_b[2 * at] : nullptr);
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (wall < best) best = wall, prof = dec.profile(), st = dec.status();
  }
  print_status(st, double(pairs) / a.fs() / best, stdout);
  const double parts[] = {prof.resample, prof.sync_fft, prof.equalize, prof.blocks, prof.colour};
  const char *names[] = {"resample", "sync + FFT", "equalize + demap", "block decode", "colour"};
  double sum = 0;
  for (double p : parts) sum += p;
  for (int i = 0; i < 5; i++) std::printf("  %-17s %5.1f %%  %.3f s\n", names[i], 100 * parts[i] / best, parts[i]);
  std::printf("  %-17s %5.1f %%\n", "other", 100 * (best - sum) / best);
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc >= 2 && !std::strcmp(argv[1], "--picture")) {
    if (argc != 4) die("usage: hdz_replay --picture {720p60|540p90|540p60} CELLS_FILE");
    return picture(argv[2], argv[3]);
  }
  if (argc == 5 && !std::strcmp(argv[1], "--coef-from-bits")) return coef_from_bits(argv[2], std::atol(argv[3]), argv[4]);
  if ((argc == 3 || (argc == 5 && !std::strcmp(argv[3], "--frame"))) && !std::strcmp(argv[1], "--from-bits"))
    return from_bits(argv[2], argc == 5 ? std::atol(argv[4]) : -1);
  if (argc >= 2 && argv[1][0] != '-') {
    Args a;
    a.rec = argv[1];
    for (int i = 2; i < argc; i++) {
      const bool more = i + 1 < argc;
      if (more && !std::strcmp(argv[i], "--offset")) {
        if (!std::strcmp(argv[++i], "auto")) a.auto_offset = true;  // read from the band's edges (centre.h)
        else a.offset = std::atof(argv[i]);
      }
      else if (more && !std::strcmp(argv[i], "--format")) {
        if (!hdz::parse_format(argv[++i], a.format) || a.format == hdz::Format::Auto) die("invalid replay format ", argv[i]);
      }
      else if (more && !std::strcmp(argv[i], "--msps")) {
        const std::string v = argv[++i];
        if (v != "20" && v != "40") die("invalid input rate ", argv[i]);
        a.input_msps = v == "20" ? 20 : 40;
      }
      else if (more && !std::strcmp(argv[i], "--b")) a.b = argv[++i];
      else if (more && !std::strcmp(argv[i], "--start")) a.start = std::atof(argv[++i]);
      else if (more && !std::strcmp(argv[i], "--seconds")) a.seconds = std::atof(argv[++i]);
      else if (more && !std::strcmp(argv[i], "--avg")) a.avg = std::atoi(argv[++i]);
      else if (more && !std::strcmp(argv[i], "--snr")) a.snr = std::atof(argv[++i]);
      else if (more && !std::strcmp(argv[i], "--bits")) a.bits = argv[++i];
      else if (more && !std::strcmp(argv[i], "--chunk")) a.chunk = size_t(std::max(1L, std::atol(argv[++i])));
      else if (!std::strcmp(argv[i], "--frames")) a.frames = true;
      else if (!std::strcmp(argv[i], "--bench")) a.bench = true;
      else if (!std::strcmp(argv[i], "--osd")) a.osd = true;
      else if (!std::strcmp(argv[i], "--select")) a.select = true, a.chunk = 4096;
      else die("unknown argument ", argv[i]);
    }
    if (a.input_msps == 20 && a.format != hdz::Format::Narrow60) die("20 MS/s requires --format 540p60");
    if (a.bench && a.auto_offset) die("--offset auto is not for ", "--bench");
    return a.bench ? bench(a) : replay(a);
  }
  die("usage: hdz_replay --picture MODE CELLS_FILE | --coef-from-bits CELLS_FILE FRAME OUT_PREFIX | --from-bits CELLS_FILE [--frame N] | REC.cs16 [--format legacy|720p60|540p90|540p60] [--msps 40|20] [--b REC-b.cs16 [--select]] [--offset HZ|auto] [--start S] [--seconds S] [--snr DB] [--avg N] [--chunk PAIRS] [--osd] [--frames | --bits OUT]");
}
