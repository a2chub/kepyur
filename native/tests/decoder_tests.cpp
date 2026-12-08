// kp_decoder_tests: the decoder's sync tracking on a signal made here (ctest: "decoder"): the lock, strips, the
// picture window, levels that jump or slide, the vertical flywheel, and the comb filter's picture. A weak
// signal has a program of its own (weak_signal_tests.cpp); what the two share is in decoder_tests.h.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

#include "decoder_tests.h"
#include "deinterlace.h"
#include "field_rhythm.h"
#include "log.h"
#include "rings.h"
#include "sync_levels.h"
#include "video.h"

// ---------------------------------------------------------------------------------------- the checks

static void locks_on_a_clean_signal() {
  const DecoderStats &st = clean();
  CHECK(!st.acquiring && st.acquisitions == 1 && st.losses == 0);
  CHECK(st.rephases == 0);
  CHECK(st.lock_recent > 0.95f);
  CHECK(std::fabs(st.line_us - 63.5556) < 0.01);
  CHECK(std::fabs(st.tip - kTip) < 0.1f && std::fabs(st.blank - kBlank) < 0.1f);
}

// A dip that runs into the hsync from the front (the black edge of an OSD character at the end of a line, a
// click): the pulse begins 0.85 us early and is that much longer. The grid stays where it is: no line is lost,
// and nothing re-phases.
static void a_dip_ahead_of_the_hsync() {
  const DecoderStats st = decode(video(0.4, on_the_grid, [](Signal &s, int64_t line, double start) {
    if (line % 97 == 40) s.put(start - 0.85 * kUs, start, kTip - 1.f);
  }));
  CHECK(st.rephases == 0);
  CHECK(st.acquisitions == 1 && st.losses == 0);
  CHECK(st.lines_locked == clean().lines_locked);
}

// One that splits the hsync: 1.3 us of it, a gap, and the rest, which alone is long enough to be an hsync and
// begins 1.6 us late.
static void a_gap_in_the_hsync() {
  const DecoderStats st = decode(video(0.4, on_the_grid, [](Signal &s, int64_t line, double start) {
    if (line % 97 == 40) s.put(start + 1.3 * kUs, start + 1.6 * kUs, kBlank + 1.f);
  }));
  CHECK(st.rephases == 0);
  CHECK(st.lines_locked == clean().lines_locked);
}

// The transmitter's line timing steps: every line from one on comes later. Inside the window (5.1 us either
// side of where the hsync is due) the line PLL follows without losing a line; past it the grid re-phases, once.
static void a_step_in_the_line_timing() {
  for (const double us : {0.5, 1.5, 4.0, -0.5, -4.0}) {
    const DecoderStats st = decode(video(0.4, [us](int64_t line) { return line >= 3000 ? us * kUs : 0.0; }, nullptr));
    CHECK(st.rephases == 0);
    CHECK(st.lines_locked == clean().lines_locked);
    if (st.rephases || st.lines_locked != clean().lines_locked)
      std::fprintf(stderr, "  step %+.1f us: %llu re-phases, %llu lines locked (clean: %llu)\n", us,
                   (unsigned long long)st.rephases, (unsigned long long)st.lines_locked,
                   (unsigned long long)clean().lines_locked);
  }
  const DecoderStats st = decode(video(0.4, [](int64_t line) { return line >= 3000 ? 12.0 * kUs : 0.0; }, nullptr));
  CHECK(st.rephases == 1);
  CHECK(st.acquisitions == 1 && st.losses == 0);
}

// How far the decoder's line grid is from the signal's, as it stands after each block (samples, the standard
// deviation), from 0.15 s on: every line of the signal begins a whole number of line periods after sample 0.
static double grid_scatter(const Signal &s, const DecoderOpts &o) {
  FrontEnd fe(kFs, 0, [](const Frame &) {}, o);
  double sum = 0, sq = 0;
  int n = 0;
  feed(fe, s, [&](size_t at) {
    const double g = fe.stats().grid;
    if (at < 0.15 * kFs || g < 0) return;
    const double off = std::remainder(g, kT);
    sum += off, sq += off * off, n++;
  });
  if (n < 100) return 1e9;
  return std::sqrt(std::max(0.0, sq / n - (sum / n) * (sum / n)));
}

// Fine sync (DecoderOpts::fine_sync). The signal here has its edges on whole samples, and a line is not a whole
// number of them: each hsync is up to half a sample from its place. Without the switch the grid goes six tenths of
// the way after each; with it the grid keeps to the signal's own, a few hundredths of a sample from it. Dips, gaps
// and steps in the line timing are taken as without it.
static void fine_sync_steadies_the_grid() {
  const DecoderOpts fine{.fine_sync = true};
  const Signal s = video(0.5, on_the_grid, nullptr);
  const double coarse = grid_scatter(s, DecoderOpts{}), steady = grid_scatter(s, fine);
  CHECK(steady < 0.08 && steady < 0.5 * coarse);
  if (shown(steady < 0.08 && steady < 0.5 * coarse))
    std::fprintf(stderr, "  the grid's scatter: %.3f samples, with fine sync %.3f\n", coarse, steady);
  const DecoderStats plain = decode(s, fine);
  CHECK(plain.rephases == 0 && plain.acquisitions == 1 && plain.losses == 0);
  CHECK(std::fabs(plain.line_us - 63.5556) < 0.001);
  const uint64_t locked = decode(video(0.4, on_the_grid, nullptr), fine).lines_locked;
  CHECK(locked == clean().lines_locked);
  const DecoderStats dip = decode(video(0.4, on_the_grid, [](Signal &sig, int64_t line, double start) {
    if (line % 97 == 40) sig.put(start - 0.85 * kUs, start, kTip - 1.f);
  }), fine);
  CHECK(dip.rephases == 0 && dip.lines_locked == locked);
  const DecoderStats gap = decode(video(0.4, on_the_grid, [](Signal &sig, int64_t line, double start) {
    if (line % 97 == 40) sig.put(start + 1.3 * kUs, start + 1.6 * kUs, kBlank + 1.f);
  }), fine);
  CHECK(gap.rephases == 0 && gap.lines_locked == locked);
  for (const double us : {0.5, 1.5, 4.0, -0.5, -4.0}) {
    const Signal stepped = video(0.4, [us](int64_t line) { return line >= 3000 ? us * kUs : 0.0; }, nullptr);
    const DecoderStats st = decode(stepped, fine);
    CHECK(st.rephases == 0 && st.lines_locked == locked);
  }
  const DecoderStats far = decode(video(0.4, [](int64_t line) { return line >= 3000 ? 12.0 * kUs : 0.0; }, nullptr), fine);
  CHECK(far.rephases == 1 && far.acquisitions == 1 && far.losses == 0);
}

// ---------------------------------------------------------------------------------------- strips

// With strips on, the pictures are the same as without them, lines and times, and every field goes out in strips
// that add up to it: whatever smooth lines and the comb filter (which draws each line a line late, a PAL line two
// lines late) do.
static void strips_add_up_to_the_frames() {
  // (each signal ends in the middle of a field: in strips a field is done with its last line, whole when the next
  // one begins, so at a field's end the strips would be a picture ahead)
  for (const auto &[tv, seconds] : {std::pair{&kNtscTv, 0.3}, std::pair{&kPalTv, 0.31}}) {
    const Signal s = moving_stripes(seconds, *tv);
    // a field's lines, kStripRows to a strip (a strip may wait a line for smooth lines): 8 for NTSC's 242, 9 for
    // PAL's 288
    const int strips = (tv->std.window.lines + kStripRows - 1) / kStripRows;
    for (int combo = 0; combo < 4; combo++) {
      PictureOpts p;
      p.smooth_lines = combo & 1;
      p.comb = combo & 2;
      const std::vector<Picture> plain = frames_of(s, p);
      p.strips = true;
      int per_frame = 0;
      const std::vector<Picture> in_strips = frames_of(s, p, &per_frame);
      CHECK(plain.size() >= tv->fields(seconds - kLockS) && plain.size() == in_strips.size());
      bool same = plain.size() == in_strips.size(), same_times = same;
      for (size_t i = 0; same && i < plain.size(); i++) {
        same = plain[i].px == in_strips[i].px;
        const LineTimes &a = plain[i].times, &b = in_strips[i].times;
        same_times &= a.t_first == b.t_first && a.t_last == b.t_last;
      }
      CHECK(same);
      CHECK(same_times);
      const bool count_ok = per_frame >= strips - 1 && per_frame <= strips + 1;
      CHECK(count_ok);
      if (shown(same && count_ok))
        std::fprintf(stderr, "  %s, smooth %d comb %d: %zu / %zu frames, %d strips a frame\n", tv->std.name,
                     p.smooth_lines, p.comb, plain.size(), in_strips.size(), per_frame);
    }
  }
}

// Field pictures (PictureOpts::field_pictures): each field goes out as a picture of its own, its lines once each:
// the rows a frame has twice, taken at the same times and out no later, whatever the comb filter does and smooth
// lines would; in strips too, which add up to the same pictures. And each says which field it is, the two in turn.
static void field_pictures_are_the_fields() {
  for (const auto &[tv, seconds] : {std::pair{&kNtscTv, 0.3}, std::pair{&kPalTv, 0.31}}) {
    const Signal s = moving_stripes(seconds, *tv);
    const int W = 720, A = tv->std.window.lines;
    for (int combo = 0; combo < 6; combo++) {
      PictureOpts p;
      p.comb = combo == 1 || combo == 4;
      p.comb_chroma = combo == 2 || combo == 5;
      const std::vector<Picture> frames = frames_of(s, p);
      p.smooth_lines = combo >= 3;  // (no say)
      p.field_pictures = true;
      const std::vector<Picture> fields = frames_of(s, p);
      p.strips = true;
      int per_field = 0;
      const std::vector<Picture> in_strips = frames_of(s, p, &per_field);
      bool same = frames.size() >= 8 && fields.size() == frames.size() && in_strips.size() == fields.size();
      for (size_t i = 0; same && i < fields.size(); i++) {
        const Picture &f = fields[i], &whole = frames[i];
        same = f.px.size() == static_cast<size_t>(W) * A * 4 && whole.px.size() == 2 * f.px.size() &&
               f.times.t_first == whole.times.t_first && f.times.t_last == whole.times.t_last &&
               in_strips[i].px == f.px && in_strips[i].times.t_last == f.times.t_last;
        for (int r = 0; same && r < A; r++)
          same = !std::memcmp(f.px.data() + static_cast<size_t>(r) * W * 4, whole.px.data() + static_cast<size_t>(2 * r) * W * 4, W * 4);
      }
      CHECK(same);
      const int strips = (A + kStripRows - 1) / kStripRows;
      CHECK(per_field >= strips - 1 && per_field <= strips + 1);
      if (shown(same))
        std::fprintf(stderr, "  %s, comb %d comb for colour only %d: %zu field pictures of %d rows, %d strips a field\n",
                     tv->std.name, p.comb, p.comb_chroma, fields.size(), A, per_field);
    }
    // which field: the two in turn, and a frame says none
    std::vector<int> which;
    bool sized = true;
    FrontEnd fe(kFs, 0, [&](const Frame &f) {
      which.push_back(f.field);
      sized &= f.height == A && f.y0 == 0 && f.y1 == A;
    }, DecoderOpts{}, PictureOpts{.field_pictures = true});
    fe.decode(s.d, {});
    bool in_turn = which.size() >= 8 && sized;
    for (size_t i = 0; i < which.size(); i++) in_turn &= (which[i] == 0 || which[i] == 1) && (i == 0 || which[i] != which[i - 1]);
    CHECK(in_turn);
    int none = 0, frames = 0;
    FrontEnd plain(kFs, 0, [&](const Frame &f) { frames++, none += f.field == -1 && f.height == 2 * A; });
    plain.decode(s.d, {});
    CHECK(frames >= 8 && none == frames);
  }
}

// A frame's times: its first line was taken about a field (262.5 lines) before its last, and after the frame
// before's last. A decoder that is not told when its samples were taken says nothing.
static void frames_say_when_their_lines_were_taken() {
  const Signal s = moving_stripes(0.3);
  const std::vector<Picture> f = frames_of(s, PictureOpts{});
  CHECK(f.size() >= 8);
  for (size_t i = 2; i < f.size(); i++) {
    const double lines = (f[i].times.t_last - f[i].times.t_first) * kFs / kT;
    CHECK(lines > 235 && lines < 245);  // first row to last row: 241 lines apart
    if (i > 2) CHECK(f[i].times.t_first > f[i - 1].times.t_last);
  }
  int frames = 0, timed = 0;
  FrontEnd fe(kFs, 0, [&](const Frame &fr) {
    frames++;
    timed += fr.times.t_first != 0 || fr.times.t_last != 0;
  });
  fe.decode(s.d, {});
  CHECK(frames >= 8 && timed == 0);
}

// ---------------------------------------------------------------------------------------- the picture window

// A camera sends more than the standard's active picture. On a lit NTSC recording its picture ran 8.85-62.3 us after
// the hsync, on lines 19-258 or 20-259 (by field) after the line of the field's first broad pulse (video_std.h).
// All of that is in the frame, with blanking either side: each field's 240 lines, and each line its whole width.
static void the_window_keeps_the_whole_picture() {
  constexpr float kWhite = 4.f;  // 0.8 of black to white
  constexpr int kLit = 140, kDark = 40;
  const Signal s = video(0.3, on_the_grid, [](Signal &s, int64_t line, double start) {
    s.put(start + 9.4 * kUs, start + 62.0 * kUs, kBlank);
    // the line's number after the line of its field's first broad pulse (the field's half line 6)
    const int64_t field = 2 * line / kHalfLinesPerField, broad = (field * kHalfLinesPerField + 6) / 2;
    const int64_t top = field % 2 ? 20 : 19, n = line - broad;
    if (n >= top && n < top + 240) s.put(start + 8.85 * kUs, start + 62.3 * kUs, kWhite);
  });
  const std::vector<Picture> f = frames_of(s, PictureOpts{});
  CHECK(f.size() >= 12);
  // a field's row (each is two lines of the frame) at x: its red
  const auto px = [](const Picture &p, int row, int x) { return p.px[(static_cast<size_t>(2 * row) * 720 + x) * 4]; };
  int tops[2] = {}, left = 720, right = -1;
  bool ok = f.size() >= 12;
  for (size_t i = 4; i < f.size(); i++) {
    int first = -1, last = -1, lit = 0;
    for (int r = 0; r < kNtsc.window.lines; r++) {
      if (px(f[i], r, 360) <= kLit) continue;
      lit++;
      if (first < 0) first = r;
      last = r;
      // across: one lit run, with dark columns at both ends
      int x0 = 0, x1 = 719;
      while (x0 < 720 && px(f[i], r, x0) <= kLit) x0++;
      while (x1 > x0 && px(f[i], r, x1) <= kLit) x1--;
      for (int x = x0; x <= x1; x++) ok &= px(f[i], r, x) > kLit;
      ok &= px(f[i], r, 0) < kDark && px(f[i], r, 719) < kDark;
      left = std::min(left, x0);
      right = std::max(right, x1);
    }
    ok &= lit == 240 && last - first == 239 && px(f[i], 0, 360) < kDark;
    if (first == 1 || first == 2) tops[first - 1]++;
    else ok = false;
  }
  ok &= tops[0] > 0 && tops[1] > 0;  // both fields: the one with its picture a line lower reaches the last row
  CHECK(ok);
  if (shown(ok))
    std::fprintf(stderr, "  %zu frames: picture from row 1 in %d, from row 2 in %d; lit columns %d..%d\n", f.size(), tops[0],
                 tops[1], left, right);
}

// ---------------------------------------------------------------------------------------- level jumps

// The whole signal, sync and picture alike, moved by by(seconds) MHz. A transmitter whose video input is AC-coupled
// does that when the picture's brightness changes: seen from a camera pointed at a light flashing at 7 Hz, which
// moved the sync by 1.3 times its depth with every flash (a Pixel 8 Pro's log, 2026-11-25).
static Signal moved(Signal s, const std::function<double(double)> &by) {
  for (size_t i = 0; i < s.d.size(); i++) s.d[i] += static_cast<float>(by(static_cast<double>(i) / kFs));
  return s;
}

// by() for a light flashing at 7 Hz: the signal down by mhz while it is lit (the second half of each flash), and
// each move taking tau seconds (an RC coupling's exponential; 0: at once).
static std::function<double(double)> flashing(double mhz, double tau) {
  return [=](double t) {
    const double ph = t * 7 - std::floor(t * 7);  // 0..1 through a flash
    if (t * 7 < 0.5) return 0.0;                  // not lit before the first flash
    const bool lit = ph >= 0.5;
    const double since = (lit ? ph - 0.5 : ph) / 7, to = lit ? -mhz : 0, from = lit ? 0 : -mhz;
    return tau > 0 ? to + (from - to) * std::exp(-since / tau) : to;
  };
}

static constexpr int kJumpsASecond = 13;  // at 7 Hz, the first after half a flash

// The lock holds through them, whichever way the signal moves, by less or more than the sync depth, at once or
// over a few milliseconds: the line grid stays, no field is started that is none, and all but a few lines at each
// jump find their hsync. (A jump that lands on the lines of a vertical sync hides it: they have no hsync to read
// the new levels from, and are over before the lines after them have said. The flywheel begins that field.)
static void the_levels_jump_with_a_flashing_light() {
  const Signal plain = video(1.0, on_the_grid, nullptr);
  const DecoderStats steady = decode(plain);
  CHECK(steady.acquisitions == 1 && steady.losses == 0);
  for (const double depths : {0.6, 1.3, 2.0, -0.6, -1.3, -2.0})
    for (const double tau : {0.0, 0.5e-3, 2e-3, 5e-3}) {
      const DecoderStats st = decode(moved(plain, flashing(depths * (kBlank - kTip), tau)));
      const long long missed = static_cast<long long>(steady.lines_locked) - static_cast<long long>(st.lines_locked);
      const bool ok = st.acquisitions == 1 && st.losses == 0 && st.rephases == 0 && st.fields == steady.fields &&
                      missed <= kJumpsASecond * 8 &&
                      (tau > 0 || st.level_jumps == kJumpsASecond);  // (a slow move is partly followed without)
      CHECK(ok);
      if (shown(ok))
        std::fprintf(stderr, "  %+.1f depths over %.1f ms: %llu acquisitions, %llu losses, %llu re-phases, %llu fields "
                     "(steady: %llu), %lld lines without their hsync, %llu level jumps\n", depths, tau * 1e3,
                     (unsigned long long)st.acquisitions, (unsigned long long)st.losses,
                     (unsigned long long)st.rephases, (unsigned long long)st.fields,
                     (unsigned long long)steady.fields, missed, (unsigned long long)st.level_jumps);
    }
}

// And the picture keeps its brightness: its grey is drawn against the levels as they are after the jump, the lines
// that showed the jump against their own.
static void the_picture_keeps_its_grey_through_a_jump() {
  const Signal plain = video(1.0, on_the_grid, nullptr);
  const auto mid = [](const Picture &p, int row) { return p.px.data() + (static_cast<size_t>(row) * 720 + 360) * 4; };
  const std::vector<Picture> steady = frames_of(plain, PictureOpts{});
  CHECK(steady.size() >= 50);
  if (steady.size() < 50) return;
  const uint8_t grey[3] = {mid(steady[20], 240)[0], mid(steady[20], 240)[1], mid(steady[20], 240)[2]};
  const auto off_rows = [&](const std::vector<Picture> &f) {
    int off = 0;
    for (size_t i = 4; i < f.size(); i++)
      for (int row = 16; row < 464; row++)
        for (int c = 0; c < 3; c++)
          if (std::abs(mid(f[i], row)[c] - grey[c]) > 6) { off++; break; }
    return off;
  };
  CHECK(off_rows(steady) == 0);
  for (const double depths : {1.3, -1.3}) {
    const std::vector<Picture> f = frames_of(moved(plain, flashing(depths * (kBlank - kTip), 0)), PictureOpts{});
    const int off = off_rows(f);
    // the line the jump is in is off from there on; a field's line is two of the frame's, and smooth lines spread
    // it over one more either side
    const bool ok = f.size() == steady.size() && off <= kJumpsASecond * 4;
    CHECK(ok);
    if (shown(ok))
      std::fprintf(stderr, "  %+.1f depths: %zu frames (steady: %zu), %d rows off their grey\n", depths, f.size(),
                          steady.size(), off);
  }
}

// The same AC coupling under a bright sky over dark ground: the levels slide down through the upper part of every
// field and up again through the lower, by most of a sync depth (one camera: 0.85 depths, a hundredth of the
// depth a line). Followed line by line there is nothing to jump to: the lock holds, no jump is counted, and the
// picture keeps its grey all the way down. Without the following (follow_levels off) the kept levels are a
// quarter of the depth behind before anything is done about it, and rows are off their grey by the hundred.
static std::function<double(double)> sliding(double mhz) {
  return [=](double t) {
    const double ph = t * 59.94 - std::floor(t * 59.94);  // 0..1 through a field
    return -mhz * (ph < 0.45 ? ph / 0.45 : (1 - ph) / 0.55);
  };
}
static void the_levels_slide_down_every_field() {
  const Signal plain = video(1.0, on_the_grid, nullptr);
  const Watched base = watched(plain, PictureOpts{});
  const DecoderStats &steady = base.st;
  const std::vector<Picture> &still = base.pics;
  const auto mid = [](const Picture &p, int row) { return p.px.data() + (static_cast<size_t>(row) * 720 + 360) * 4; };
  CHECK(still.size() >= 50);
  if (still.size() < 50) return;
  const uint8_t grey[3] = {mid(still[20], 240)[0], mid(still[20], 240)[1], mid(still[20], 240)[2]};
  const auto off_rows = [&](const std::vector<Picture> &f) {
    int off = 0;
    for (size_t i = 4; i < f.size(); i++)
      for (int row = 16; row < 464; row++)
        for (int c = 0; c < 3; c++)
          if (std::abs(mid(f[i], row)[c] - grey[c]) > 8) { off++; break; }
    return off;
  };
  for (const double depths : {0.5, 0.85, 1.2}) {
    const Signal s = moved(plain, sliding(depths * (kBlank - kTip)));
    const Watched w = watched(s, PictureOpts{});
    const DecoderStats &st = w.st;
    const std::vector<Picture> &f = w.pics, bare = frames_of(s, PictureOpts{}, nullptr, kNoLevels);
    const int off = off_rows(f), off_bare = off_rows(bare);
    const long long missed = static_cast<long long>(steady.lines_locked) - static_cast<long long>(st.lines_locked);
    const bool ok = st.acquisitions == 1 && st.losses == 0 && st.rephases == 0 && st.fields == steady.fields &&
                    st.level_jumps <= 1 && missed <= 64 && f.size() == still.size() && off == 0 &&
                    (depths < 0.8 || off_bare > 2000 || bare.size() + 10 < still.size());
    CHECK(ok);
    if (shown(ok))
      std::fprintf(stderr, "  %.2f depths down and up a field: %llu losses, %llu re-phases, %llu fields (steady: %llu), "
                   "%lld lines without their hsync, %llu level jumps, %zu pictures (steady: %zu), %d rows off their "
                   "grey (without the following: %d, in %zu pictures)\n", depths, (unsigned long long)st.losses,
                   (unsigned long long)st.rephases, (unsigned long long)st.fields, (unsigned long long)steady.fields,
                   missed, (unsigned long long)st.level_jumps, f.size(), still.size(), off, off_bare, bare.size());
  }
}

// ---------------------------------------------------------------------------------------- the vertical flywheel

// The rhythm by itself (field_rhythm.h), on line numbers alone: where a field begins for the starts found, or for
// none found. NTSC: an odd field (kind 0) of 262 lines, then an even one (kind 1) of 263.
static void the_rhythm_on_line_numbers() {
  using Start = std::optional<FieldStart>;
  const int64_t lines = 262;
  const FieldStart none{-1, 0}, odd{0, 100}, even{1, 362}, next_odd{0, 625};
  {
    FieldRhythm r;
    CHECK(r.overdue(none, 5000) == std::nullopt);  // no rhythm before the first start
    // the standard's rhythm is taken as read from the first start found
    CHECK(r.found(none, odd, lines) == Start(odd));
    CHECK(r.overdue(odd, even.line + 1) == std::nullopt);  // a start may yet be found a line late
    CHECK(r.overdue(odd, even.line + 2) == Start(even));   // none two lines on: the field begins where it was due
    CHECK(r.found(odd, even, lines) == Start(even));
    // a start a line or two off, or on its line as the other kind, is put where it was due
    CHECK(r.found(even, FieldStart{0, 626}, lines) == Start(next_odd));
    CHECK(r.found(even, FieldStart{0, 627}, lines) == Start(next_odd));
    CHECK(r.found(even, FieldStart{1, 625}, lines) == Start(next_odd));
    CHECK(r.found(even, FieldStart{0, 624}, lines) == Start(next_odd));
    CHECK(r.found(even, next_odd, lines) == Start(next_odd));
    // far off: passed over. The third in a row is where the field begins, and the standard's rhythm is forgotten
    CHECK(r.found(even, FieldStart{0, 500}, lines) == std::nullopt);
    CHECK(r.found(even, FieldStart{0, 501}, lines) == std::nullopt);
    CHECK(r.found(even, FieldStart{0, 502}, lines) == Start(FieldStart{0, 502}));
    CHECK(r.overdue(FieldStart{0, 502}, 5000) == std::nullopt);
    // the source's own is learnt once it is seen twice running: here fields that are all alike, 262 lines each,
    // the first of them found three fields on
    CHECK(r.found(FieldStart{0, 502}, FieldStart{0, 1288}, lines) == Start(FieldStart{0, 1288}));
    CHECK(r.overdue(FieldStart{0, 1288}, 5000) == std::nullopt);
    CHECK(r.found(FieldStart{0, 1288}, FieldStart{0, 1550}, lines) == Start(FieldStart{0, 1550}));
    CHECK(r.overdue(FieldStart{0, 1550}, 1812 + 2) == Start(FieldStart{0, 1812}));
    // ... and the standard's again when it leads from one start found to the next
    r.forget();
    CHECK(r.found(FieldStart{0, 1550}, FieldStart{1, 1812}, lines) == Start(FieldStart{1, 1812}));
    CHECK(r.overdue(FieldStart{1, 1812}, 2075 + 2) == Start(FieldStart{0, 2075}));
  }
  {
    // a jump in the stream loses the count of lines: nothing is due, and the next start found is taken as it is
    FieldRhythm r;
    CHECK(r.found(none, odd, lines) == Start(odd));
    r.forget();
    CHECK(r.overdue(odd, 5000) == std::nullopt);
    CHECK(r.found(odd, FieldStart{1, 437}, lines) == Start(FieldStart{1, 437}));
    CHECK(r.overdue(FieldStart{1, 437}, 700 + 2) == Start(FieldStart{0, 700}));
  }
  {
    // ... and in a faint signal, whose next vertical sync may be many fields off, the fields go on as they were
    // until one shows: that one is taken as it is, and the rhythm runs on from it
    FieldRhythm r;
    CHECK(r.found(none, odd, lines) == Start(odd));
    r.doubt();
    CHECK(r.overdue(odd, even.line + 2) == Start(even));
    CHECK(r.seen(even, FieldStart{0, 600}, lines, FieldRhythm::Signal::held) == Start(FieldStart{0, 600}));
    CHECK(r.overdue(FieldStart{0, 600}, 862 + 2) == Start(FieldStart{1, 862}));
    CHECK(r.seen(FieldStart{0, 600}, FieldStart{1, 880}, lines, FieldRhythm::Signal::held) == std::nullopt);  // (no longer)
  }
  {
    // Vertical syncs seen off the rhythm (FieldRhythm::seen), 15 lines early here and ten fields apart: in a faint
    // signal, which shows few of them, the second is where the fields begin; in any other it takes three, and
    // each within eight fields of the one before.
    for (const FieldRhythm::Signal signal : {FieldRhythm::Signal::held, FieldRhythm::Signal::faint, FieldRhythm::Signal::steady}) {
      const bool faint = signal != FieldRhythm::Signal::steady;
      FieldRhythm r;
      CHECK(r.found(none, odd, lines) == Start(odd));
      CHECK(r.seen(even, FieldStart{0, 610}, lines, signal) == std::nullopt);
      const Start second = r.seen(FieldStart{1, 2987}, FieldStart{0, 3235}, lines, signal);
      CHECK(second == (faint ? Start(FieldStart{0, 3235}) : std::nullopt));
    }
  }
}

// The signal with the vertical sync of some fields damaged: of its 6 half lines of broad pulses, the first
// gone(field) are blanked. 6: the field has no vertical sync; 2 or 3: it shows a line late; 1: it shows as the
// other kind of field's.
static Signal without_vertical_sync(Signal s, const std::function<int(int64_t)> &gone,
                                    int per_field = kHalfLinesPerField) {
  const int64_t fields = static_cast<int64_t>(static_cast<double>(s.d.size()) / (kT / 2)) / per_field + 1;
  for (int64_t f = 0; f < fields; f++) {
    const double t = static_cast<double>(f * per_field + 6) * (kT / 2);
    s.put(t, t + gone(f) * (kT / 2), kBlank);
  }
  return s;
}

// Two fields of three without their vertical sync: every picture comes out, and the same as with it. Interlaced
// fields, the rhythm taken as read; and fields that are all alike, a rhythm the source has to show first (its first
// few fields are begun where the standard's would be, then its own is learnt: after that its pictures are the ones
// a decoder without the flywheel draws). Without the flywheel the fields with no vertical sync are not drawn.
static void fields_coast_through_a_missing_vertical_sync() {
  for (const int per_field : {525, 524}) {
    const Signal s = moving_stripes(1.0, kNtscTv.fields_of(per_field));
    const int from = per_field == 525 ? 8 : 20;  // once the rhythm is had
    const auto two_of_three = [](int64_t f0) { return [f0](int64_t f) { return f >= f0 && f % 3 != 0 ? 6 : 0; }; };
    const Signal hit = without_vertical_sync(s, two_of_three(from), per_field);
    const std::vector<Picture> whole = frames_of(s, PictureOpts{});
    const Watched coasted = watched(hit, PictureOpts{}, nullptr, DecoderOpts{}, kLateCoasted);
    // ... and gone from the very start: the rhythm is had from the fields that are found, a few fields apart
    const DecoderStats sparse = decode(without_vertical_sync(s, two_of_three(0), per_field));
    const bool sparse_ok = sparse.frames + 30 >= whole.size() && sparse.losses == 0;
    CHECK(sparse_ok);
    if (shown(sparse_ok))
      std::fprintf(stderr, "  %d half lines a field, two vertical syncs in three gone from the start: %llu pictures of "
                   "%zu (%llu coasted)\n", per_field, (unsigned long long)sparse.frames, whole.size(),
                   (unsigned long long)sparse.fields_coasted);
    const DecoderStats &st = coasted.st;
    const DecoderStats bare = decode(hit, kNoFlywheel);
    const bool learnt = same_pictures(whole, frames_of(s, PictureOpts{}, nullptr, kNoFlywheel), 40);
    const bool ok = whole.size() >= 50 && same_pictures(whole, coasted.pics) && learnt && st.fields_coasted >= 20 &&
                    st.acquisitions == 1 && st.losses == 0 && bare.frames + 20 <= whole.size() &&
                    bare.fields_coasted == 0;
    CHECK(ok);
    if (shown(ok))
      std::fprintf(stderr, "  %d half lines a field: %zu pictures (the last 40 as without the flywheel: %d), %zu with "
                   "two vertical syncs in three gone (%llu coasted), %llu without the flywheel\n", per_field,
                   whole.size(), learnt, coasted.pics.size(), (unsigned long long)st.fields_coasted,
                   (unsigned long long)bare.frames);
  }
}

// The vertical sync damaged at its start, so that it is found a line late, or as the other kind of field's: the
// field begins where it is due all the same, as the kind it is, and the pictures are the same. Without the
// flywheel they are not: the field is drawn a line off, or into the other field's lines.
static void a_field_start_found_off_is_put_right() {
  const Signal s = moving_stripes(1.0);
  const std::vector<Picture> whole = frames_of(s, PictureOpts{});
  for (const int gone : {1, 2, 3}) {
    const Signal hit = without_vertical_sync(s, [gone](int64_t f) { return f >= 8 && f % 3 != 0 ? gone : 0; });
    const Watched w = watched(hit, PictureOpts{}, nullptr, DecoderOpts{}, kLateCoasted);
    const DecoderStats &st = w.st;
    const bool same = same_pictures(whole, w.pics);
    const bool bare = same_pictures(whole, frames_of(hit, PictureOpts{}, nullptr, kNoFlywheel, kLateCoasted));
    const bool ok = same && !bare && st.starts_put_right + st.fields_coasted >= 15 && st.losses == 0;
    CHECK(ok);
    if (shown(ok))
      std::fprintf(stderr, "  %d half lines of the vertical sync gone: pictures the same %d (without the flywheel %d), "
                   "%llu starts put right, %llu fields coasted\n", gone, same, bare,
                   (unsigned long long)st.starts_put_right, (unsigned long long)st.fields_coasted);
  }
}

// The source's fields move: 125 lines of it are cut out (a whole number of samples, so the line grid is unbroken).
// The field starts found are then all elsewhere than the rhythm says. Three of them in a row and they are
// believed: the pictures after that are the source's.
static void a_new_rhythm_is_believed() {
  const Signal s = moving_stripes(1.0);
  const size_t at = static_cast<size_t>(std::llround(40 * 125 * kT)), cut = static_cast<size_t>(std::llround(125 * kT));
  Signal moved_on;
  moved_on.d.assign(s.d.begin(), s.d.begin() + at);
  moved_on.d.insert(moved_on.d.end(), s.d.begin() + at + cut, s.d.end());
  const std::vector<Picture> whole = frames_of(s, PictureOpts{});
  const Watched w = watched(moved_on, PictureOpts{}, nullptr, DecoderOpts{}, kLateCoasted);
  const std::vector<Picture> &after = w.pics;
  const DecoderStats &st = w.st;
  const bool same = same_pictures(whole, after, 30, 3), ok = same && after.size() + 6 >= whole.size() && st.losses == 0;
  CHECK(ok);
  if (shown(ok))
    std::fprintf(stderr, "  125 lines cut out: %zu pictures (whole: %zu), the last 30 the same %d, %llu coasted\n",
                 after.size(), whole.size(), same, (unsigned long long)st.fields_coasted);
}

// The two together and each by itself, on the light flashing at 7 Hz: following the levels keeps the lock, and the
// flywheel begins the field whose vertical sync a jump landed on. The flywheel alone does not help there: with
// the lock gone at every flash there is no rhythm left to go by.
static void levels_and_flywheel_together_and_apart() {
  const Signal plain = video(1.0, on_the_grid, nullptr);
  const DecoderStats steady = decode(plain);
  for (const double depths : {1.3, -1.3, -2.0}) {
    const Signal s = moved(plain, flashing(depths * (kBlank - kTip), 0.5e-3));
    const DecoderStats both = decode(s), levels = decode(s, kNoFlywheel),
                       fly = decode(s, kNoLevels), neither = decode(s, kNeither);
    const bool ok = both.losses == 0 && both.fields == steady.fields && levels.losses == 0 &&
                    levels.fields + 1 >= steady.fields && fly.losses >= 5 && neither.losses >= 5 &&
                    fly.frames + 20 < both.frames;
    CHECK(ok);
    if (shown(ok))
      std::fprintf(stderr, "  %+.1f depths: fields / losses with both %llu / %llu, levels alone %llu / %llu, flywheel "
                   "alone %llu / %llu, neither %llu / %llu (steady: %llu)\n", depths,
                   (unsigned long long)both.fields, (unsigned long long)both.losses,
                   (unsigned long long)levels.fields, (unsigned long long)levels.losses,
                   (unsigned long long)fly.fields, (unsigned long long)fly.losses,
                   (unsigned long long)neither.fields, (unsigned long long)neither.losses,
                   (unsigned long long)steady.fields);
  }
}

// Smooth lines: a pixel made up between two field rows stays between the pixels straight above and below it, colour
// by colour, whichever of its five directions the search took. In fine texture and in noise it takes chance ones,
// which would bring values in from across an edge. A clean diagonal edge is still drawn along the diagonal.
static void smooth_lines_stay_between_their_neighbours() {
  const int W = 64, A = 16;
  const size_t rowb = static_cast<size_t>(W) * 4;
  Deinterlacer deint;
  std::vector<uint8_t> field(rowb * A), frame(rowb * 2 * A);
  const auto line = [&](int y) { return frame.data() + y * rowb; };
  // The frame smooth lines makes of the field; true when the field's own rows are in it as they are
  const auto smooth = [&](bool upper) {
    deint.smooth(field.data(), upper, W, A, frame.data(), 0, 2 * A);
    bool kept = true;
    for (int y = upper ? 0 : 1; y < 2 * A; y += 2)
      kept &= std::equal(line(y), line(y) + rowb, field.data() + (y >> 1) * rowb);
    return kept;
  };
  // The bytes of the lines made up that are outside the frame lines above and below them (the field's rows; at the
  // frame's edge, the one there is)
  const auto outside = [&](bool upper) {
    int n = 0;
    for (int y = upper ? 1 : 0; y < 2 * A; y += 2) {
      const uint8_t *above = line(y > 0 ? y - 1 : y + 1), *below = line(y < 2 * A - 1 ? y + 1 : y - 1);
      for (size_t i = 0; i < rowb; i++)
        n += line(y)[i] < std::min(above[i], below[i]) || line(y)[i] > std::max(above[i], below[i]);
    }
    return n;
  };
  Noise nz{0x9e3779b97f4a7c15ull};
  for (auto &v : field) v = static_cast<uint8_t>(nz.uniform() * 256);  // texture as fine as it gets
  for (const bool upper : {true, false}) {
    CHECK(smooth(upper));
    CHECK(outside(upper) == 0);  // (the search takes chance directions here: without the clamp, ~1400 bytes are)
  }
  // A clean diagonal edge, dark to bright, 2 pixels further left at each field row. Each line made up between two
  // rows has it halfway between theirs, at full contrast: a diagonal, where doubled lines would make a staircase.
  for (int r = 0; r < A; r++)
    for (int x = 0; x < W; x++)
      for (int c = 0; c < 4; c++) field[r * rowb + x * 4 + c] = x + 2 * r < 48 ? 30 : 220;
  const auto edge = [&](int y) {  // a frame line's first bright pixel
    int x = 0;
    while (x < W && line(y)[x * 4] == 30) x++;
    return x;
  };
  for (const bool upper : {true, false}) {
    CHECK(smooth(upper));
    bool diagonal = true;
    for (int y = upper ? 1 : 2; y < 2 * A - 1; y += 2) {  // the lines made up with a row above and below
      const int e = (edge(y - 1) + edge(y + 1)) / 2;
      for (int x = 0; x < W; x++)
        for (int c = 0; c < 4; c++) diagonal &= line(y)[x * 4 + c] == (x < e ? 30 : 220);
    }
    CHECK(diagonal);
  }
}

// ---------------------------------------------------------------------------------------- the comb filter

// The clean signal in colour, every line alike: a burst on the back porch, and across the picture what paint(us)
// gives for the place us microseconds after the hsync's edge: brightness (MHz), and U and V on the subcarrier (MHz
// each way), against the burst. NTSC's subcarrier makes 227.5 cycles a line, PAL's 283.75, with V the other way
// round on every second line and the burst 45 degrees either side of the reference to say which. burst_share: the
// burst's size, of a whole one's.
struct Yuv {
  double y, u, v;
};
static Signal colour_video(const Tv &tv, double seconds, const std::function<Yuv(double)> &paint,
                           double burst_share = 1) {
  const double sub = 2 * M_PI * tv.sub_hz / kFs;  // the subcarrier, rad a sample
  const double burst = burst_share * 0.5 * (kBlank - kTip);  // (a whole one: half the sync depth each way)
  return video(seconds, on_the_grid, [&](Signal &s, int64_t line, double start) {
    const auto at = [&](double us) {
      return std::min(static_cast<int64_t>(s.d.size()), static_cast<int64_t>(std::llround(start + us * kUs)));
    };
    const double sw = tv.v_switch && line % 2 ? -1 : 1;  // V's sign on this line
    const double swing = tv.v_switch ? sw * M_PI / 4 : 0;
    for (int64_t i = at(tv.burst0); i < at(tv.burst1); i++)
      s.d[i] += static_cast<float>(burst * std::cos(sub * i - swing));
    for (int64_t i = at(tv.pic0); i < at(tv.pic1); i++) {
      const Yuv c = paint((static_cast<double>(i) - start) / kUs);
      s.d[i] = static_cast<float>(c.y - c.u * std::cos(sub * i) + sw * c.v * std::sin(sub * i));
    }
  }, tv);
}

// A stretch of a picture (of the standard std), from the place `from` to the place `to` microseconds after the
// hsync's edge, rows 100 to 380: its mean red, green and blue; how far its green ripples along the rows (rms about
// each row's mean); and how far its pixels are from grey (the mean of each one's red or blue against its green,
// whichever is further).
struct Stretch {
  double r = 0, g = 0, b = 0, ripple = 0, tint = 0;
};
static Stretch stretch(const Picture &p, double from, double to, const VideoStd &std) {
  constexpr int kWidth = 720, kRow0 = 100, kRow1 = 380;
  const auto px = [&](double us) {
    return static_cast<int>(std::lround((us - std.window.start_us) / std.window.width_us * kWidth));
  };
  const int x0 = px(from), x1 = px(to);
  const double across = x1 - x0, n = across * (kRow1 - kRow0);
  Stretch m;
  for (int y = kRow0; y < kRow1; y++) {
    const uint8_t *row = p.px.data() + static_cast<size_t>(y) * kWidth * 4;
    double g = 0, gg = 0;
    for (int x = x0; x < x1; x++) {
      const int r = row[4 * x], gr = row[4 * x + 1], bl = row[4 * x + 2];
      m.r += r;
      m.b += bl;
      g += gr;
      gg += gr * gr;
      m.tint += std::max(std::abs(r - gr), std::abs(bl - gr));
    }
    m.g += g;
    m.ripple += gg / across - (g / across) * (g / across);
  }
  return {m.r / n, m.g / n, m.b / n, std::sqrt(m.ripple / (kRow1 - kRow0)), m.tint / n};
}

constexpr PictureOpts kComb{.comb = true};

// Stripes as fine as the subcarrier, the same on every line, are brightness: colour is the other way round on the
// next line (PAL: on the next but one). The notch chain cannot tell (it takes them out of the brightness and draws
// them as colour); the comb filter, with the lines above and below to go by (PAL: two above and two below), keeps
// them as the grey stripes they are. (The decoder finds which standard it is by itself.)
static void stripes_at_the_subcarrier_stay_brightness() {
  for (const Tv *tv : kBothTv) {
    const Signal s = colour_video(*tv, 0.2, [&](double us) {
      return Yuv{1.5 + (us > 20 && us < 50 ? 0.8 * std::sin(2 * M_PI * tv->sub_hz * 1e-6 * us) : 0.0), 0, 0};
    });
    const Watched comb = watched(s, kComb), notch = watched(s, PictureOpts{});
    CHECK(std::string_view(comb.st.std_name) == tv->std.name && comb.st.acquisitions == 1 && comb.st.losses == 0);
    CHECK(comb.st.colour && notch.st.colour);
    CHECK(comb.pics.size() >= tv->fields(0.2 - kLockS) && comb.pics.size() == notch.pics.size());
    if (comb.pics.empty() || notch.pics.empty()) continue;
    const Stretch c = stretch(comb.pics.back(), 24, 46, tv->std), n = stretch(notch.pics.back(), 24, 46, tv->std);
    // (0.8 MHz each way is 41 of 255 levels: a ripple of 29 when all of it is drawn)
    const bool ok = c.ripple > 24 && c.tint < 3 && n.ripple < 6 && n.tint > 20;
    CHECK(ok);
    if (shown(ok))
      std::fprintf(stderr, "  %s, stripes at the subcarrier: with the comb filter ripple %.1f, from grey %.1f; with the "
                   "notch chain %.1f, %.1f\n", tv->std.name, c.ripple, c.tint, n.ripple, n.tint);
  }
}

// Five bars of flat colour, the last one white, on every line.
constexpr Yuv kBars[] = {{3.0, 0.5, 0}, {2.0, 0, 0.5}, {2.5, -0.4, -0.4}, {1.0, 0.3, -0.3}, {3.5, 0, 0}};
constexpr double kBarUs = 10, kBar0 = 10;  // each this wide, the first from here, microseconds after the hsync's edge
// ... so many seconds of them in a standard, with the burst and the colours at a share of their size (the same
// colours: colour is drawn against the burst)
static Signal bar_video(const Tv &tv, double seconds, double share = 1) {
  return colour_video(tv, seconds, [share](double us) {
    const int bar = static_cast<int>((us - kBar0) / kBarUs);
    if (us < kBar0 || bar >= 5) return Yuv{0.4, 0, 0};
    return Yuv{kBars[bar].y, share * kBars[bar].u, share * kBars[bar].v};
  }, share);
}
// ... 0.4 s of them, and what a decoder makes of that with the comb filter and with the notch chain (made once for
// each standard)
struct Bars {
  Signal s;
  Watched comb, notch;
};
static const Bars &bars(const Tv &tv) {
  static std::map<const Tv *, Bars> made;
  auto at = made.find(&tv);
  if (at == made.end()) {
    Signal s = bar_video(tv, 0.4);
    Watched comb = watched(s, kComb), notch = watched(s, PictureOpts{});
    at = made.emplace(&tv, Bars{std::move(s), std::move(comb), std::move(notch)}).first;
  }
  return at->second;
}
// ... a bar of a picture of them (its middle, clear of its edges): as drawn, the colour sent, and how far the one's
// red, green or blue is from the other's. (Brightness: blanking to white is 2.5 sync depths. Colour: U and V against
// the burst, which is 0.215 of black to white.)
struct BarDrawn {
  Stretch m;
  double r, g, b, off;
};
static BarDrawn bar_drawn(const Picture &p, const Tv &tv, int bar) {
  const double depth = kBlank - kTip, white = 2.5 * depth, burst = 0.5 * depth;
  const double from = kBar0 + kBarUs * bar + 3, to = from + 4;
  const Stretch m = stretch(p, from, to, tv.std);
  const Yuv &sent = kBars[bar];
  const double y = (sent.y - kBlank) / white, u = 0.215 * sent.u / burst, v = 0.215 * sent.v / burst;
  const double r = 255 * (y + 1.140 * v), g = 255 * (y - 0.395 * u - 0.581 * v), b = 255 * (y + 2.032 * u);
  return {m, r, g, b, std::max({std::fabs(m.r - r), std::fabs(m.g - g), std::fabs(m.b - b)})};
}

// Flat colours come out at the colours that were sent, flat, with the comb filter and without: the comb is another
// way to the same picture, not another picture.
static void flat_colours_come_out_as_sent() {
  for (const Tv *tv : kBothTv)
    for (const bool on : {true, false}) {
      const Watched &w = on ? bars(*tv).comb : bars(*tv).notch;
      CHECK(w.st.colour && w.st.losses == 0);
      if (w.pics.empty()) continue;
      for (int bar = 0; bar < 5; bar++) {
        const BarDrawn d = bar_drawn(w.pics.back(), *tv, bar);
        const bool ok = d.off < 2 && d.m.ripple < 2;
        CHECK(ok);
        if (shown(ok))
          std::fprintf(stderr, "  %s bar %d, comb filter %s: drawn %.0f %.0f %.0f (ripple %.1f), sent %.0f %.0f %.0f: "
                       "off by %.1f\n", tv->std.name, bar, on ? "on" : "off", d.m.r, d.m.g, d.m.b, d.m.ripple, d.r, d.g,
                       d.b, d.off);
      }
    }
}

// Behind the front end's channel filter a weak signal's burst comes out smaller, and its colours with it. The filter
// is 6 sync depths wide round the middle of the signal's swing, and of PAL's subcarrier on the burst it cuts most of
// the side below blanking: at 8 MHz (a sync 1.31 MHz deep, as shallow as a PAL transmitter's comes) a third of the
// burst is left. The colour killer still takes that for a burst (more than 0.08 of the sync depth; a whole one is a
// quarter), and the comb filter keeps the colour on as the notch chain does, at the colours sent. (The comb filter's
// way to the burst has the resampler onto the pixel grid in it, whose edge is not far above PAL's subcarrier: it
// keeps 0.92 of the burst, and of the picture's colour as much. The killer goes by the burst's size in the signal,
// which the separator gives back: LineSeparator::burst_of.)
static void a_third_of_the_burst_keeps_the_colour() {
  for (const Tv *tv : kBothTv) {
    const Signal s = bar_video(*tv, 0.3, 1.0 / 3);
    for (const bool on : {true, false}) {
      const Watched w = watched(s, on ? kComb : PictureOpts{});
      CHECK(w.st.acquisitions == 1 && w.st.losses == 0 && !w.pics.empty());
      if (w.pics.empty()) continue;
      double off = 0;
      for (int bar = 0; bar < 5; bar++) off = std::max(off, bar_drawn(w.pics.back(), *tv, bar).off);
      const bool ok = w.st.colour && off < 2;
      CHECK(ok);
      if (shown(ok))
        std::fprintf(stderr, "  %s, a third of the burst, comb filter %s: colour %s, the bars at most %.1f off the "
                     "colours sent\n", tv->std.name, on ? "on" : "off", w.st.colour ? "on" : "off", off);
    }
  }
}

// The comb filter for colour only (PictureOpts::comb_chroma): the brightness is the notch chain's, so a picture
// without colour is the same picture to the last bit as with the comb off (drawn a line later); and flat colours
// come out as sent, as the comb filter's do.
static void comb_for_colour_only_keeps_the_brightness() {
  constexpr PictureOpts kCombChroma{.comb_chroma = true};
  for (const Tv *tv : kBothTv) {
    const Signal grey = moving_stripes(tv == &kPalTv ? 0.31 : 0.3, *tv);
    const std::vector<Picture> plain = frames_of(grey, PictureOpts{}), both = frames_of(grey, kCombChroma);
    const bool same = plain.size() >= 8 && same_pictures(plain, both);
    CHECK(same);
    const Watched w = watched(bars(*tv).s, kCombChroma);
    CHECK(w.st.colour && w.st.losses == 0 && !w.pics.empty());
    double off = 0, ripple = 0;
    for (int bar = 0; bar < 5 && !w.pics.empty(); bar++) {
      const BarDrawn d = bar_drawn(w.pics.back(), *tv, bar);
      off = std::max(off, d.off);
      ripple = std::max(ripple, static_cast<double>(d.m.ripple));
    }
    const bool ok = off < 2 && ripple < 2;
    CHECK(ok);
    if (shown(same && ok))
      std::fprintf(stderr, "  %s, comb for colour only: %zu grey pictures %s, the bars at most %.1f off the colours sent "
                   "(ripple %.1f)\n", tv->std.name, both.size(), same ? "the same" : "NOT the same", off, ripple);
  }
}

// (fpvDROID's the_comb_comes_and_goes_while_decoding is not here: kepyur's decoder takes the comb filter as it is
// made, the Radio at the next watch, so that its filters can run a piece ahead of the pulse tracking.)

int main() {
  if (std::getenv("KP_TEST_DEBUG")) set_log_debug(true);
  locks_on_a_clean_signal();
  a_dip_ahead_of_the_hsync();
  a_gap_in_the_hsync();
  a_step_in_the_line_timing();
  fine_sync_steadies_the_grid();
  strips_add_up_to_the_frames();
  field_pictures_are_the_fields();
  frames_say_when_their_lines_were_taken();
  the_window_keeps_the_whole_picture();
  the_levels_jump_with_a_flashing_light();
  the_picture_keeps_its_grey_through_a_jump();
  the_levels_slide_down_every_field();
  the_rhythm_on_line_numbers();
  fields_coast_through_a_missing_vertical_sync();
  a_field_start_found_off_is_put_right();
  a_new_rhythm_is_believed();
  levels_and_flywheel_together_and_apart();
  smooth_lines_stay_between_their_neighbours();
  stripes_at_the_subcarrier_stay_brightness();
  flat_colours_come_out_as_sent();
  a_third_of_the_burst_keeps_the_colour();
  comb_for_colour_only_keeps_the_brightness();
  std::printf("%d checks, %d failed\n", g_checks, g_failed);
  return g_failed ? 1 : 0;
}
