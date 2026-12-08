// Radio rules (the list of pilots, what is watched after a scan, USB faults, signal bars, gain): plain asserts,
// exit code.
#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>

#include "cores.h"
#include "rules.h"

#include <sched.h>

using namespace kp;

static Pilot A(double hz, float snr, int64_t seen) {
  Pilot p;
  p.kind = Kind::Analog, p.hz = hz, p.snr_db = snr, p.seen_ms = seen;
  return p;
}
static Pilot H(const char *name, double hz, float evm, int64_t seen) {
  Pilot p;
  p.kind = Kind::Hdz, p.hz = hz, p.name = name, p.evm_db = evm, p.seen_ms = seen;
  return p;
}
static const int64_t kNow = 1000000, kT0 = kNow - 1000;  // a scan that began a second ago

static void test_scan_nothing_ever() {
  std::vector<Pilot> list;
  merge_pilots(list, {});
  assert(list.empty() && next_watch(list, 0, Kind::Analog, kT0).hz == 0);
}

static void test_scan_nothing_keeps_watched_channel() {
  std::vector<Pilot> list{H("R1", 5658e6, -20, kNow - 120000)};
  merge_pilots(list, {});
  const Next n = next_watch(list, 5658e6, Kind::Hdz, kT0);
  assert(n.hz == 5658e6 && n.kind == Kind::Hdz && list.size() == 1);
}

static void test_scan_best_first() {
  std::vector<Pilot> list;
  merge_pilots(list, {H("R1", 5658e6, -15, kNow), H("R4", 5769e6, -20, kNow)});
  assert(list.size() == 2 && list[0].name == "R4" && list[1].name == "R1");
  const Next n = next_watch(list, 0, Kind::Analog, kT0);
  assert(n.hz == 5769e6 && n.kind == Kind::Hdz);
  std::vector<Pilot> an;
  merge_pilots(an, {A(5800e6, 20, kNow), A(5740e6, 40, kNow)});
  assert(an[0].hz == 5740e6 && next_watch(an, 0, Kind::Analog, kT0).hz == 5740e6);
}

static void test_scan_merge_rule() {
  std::vector<Pilot> list{H("R1", 5658e6, -20, 1000)};
  merge_pilots(list, {H("R1", 5658e6, -16, 2000)});  // much worse: keep the old reading, update when seen
  assert(list.size() == 1 && list[0].evm_db == -20 && list[0].seen_ms == 2000);
  merge_pilots(list, {H("R1", 5658e6, -18, 3000)});  // within 3 dB: the newer reading wins
  assert(list.size() == 1 && list[0].evm_db == -18 && list[0].seen_ms == 3000);
  std::vector<Pilot> an{A(5800e6, 30, 1000)};
  merge_pilots(an, {A(5801e6, 20, 2000)});  // the same pilot (within 4 MHz), much weaker
  assert(an.size() == 1 && an[0].snr_db == 30 && an[0].hz == 5800e6 && an[0].seen_ms == 2000);
  merge_pilots(an, {A(5801e6, 28, 3000)});
  assert(an.size() == 1 && an[0].snr_db == 28 && an[0].hz == 5801e6);
  merge_pilots(an, {A(5820e6, 28, 3000)});  // another pilot
  assert(an.size() == 2);
}

static void test_scan_prefers_watched_over_best() {
  std::vector<Pilot> list;
  merge_pilots(list, {H("R1", 5658e6, -22, kNow), H("R4", 5769e6, -15, kNow)});
  assert(next_watch(list, 5769e6, Kind::Hdz, kT0).hz == 5769e6);
  // the watched frequency as the other system is not that pilot: the best of this scan
  assert(next_watch(list, 5769e6, Kind::Analog, kT0).hz == 5658e6);
}

static void test_scan_old_pilots_not_auto_watched() {
  // nothing watched before, only a pilot an earlier scan saw: go idle
  std::vector<Pilot> list{H("R3", 5732e6, -20, kNow - 120000)};
  merge_pilots(list, {});
  assert(next_watch(list, 0, Kind::Analog, kT0).hz == 0 && list.size() == 1);
  // also when it is 20 s old: a scan for one system that finds nothing does not go to the other's pilot
  std::vector<Pilot> an{A(5800e6, 30, kNow - 20000)};
  assert(next_watch(an, 0, Kind::Hdz, kT0).hz == 0);
}

static void test_scan_back_to_blind_watch() {
  // watching a frequency nothing was found at, a scan finds nothing: watch it again, as the same system
  const Next n = next_watch({}, 5700e6, Kind::Hdz, kT0);
  assert(n.hz == 5700e6 && n.kind == Kind::Hdz);
  // a scan finds something else: that
  std::vector<Pilot> list;
  merge_pilots(list, {A(5800e6, 30, kNow)});
  assert(next_watch(list, 5700e6, Kind::Hdz, kT0).hz == 5800e6);
}

static void test_scan_drops_gone_channel() {
  // watched R1 before a rescan of both systems; this scan saw only an analog pilot: R1 is off the air
  std::vector<Pilot> list{H("R1", 5658e6, -20, kNow - 120000)};
  merge_pilots(list, {A(5800e6, 30, kNow)});
  assert(drop_gone(list, 5658e6, Kind::Hdz, kBoth, kT0));
  assert(list.size() == 1 && list[0].kind == Kind::Analog);
  assert(next_watch(list, 0, Kind::Hdz, kT0).hz == 5800e6);  // then the best of this scan
  // nothing seen at all: nothing to resume, go idle
  std::vector<Pilot> none{H("R1", 5658e6, -20, kNow - 120000)};
  assert(drop_gone(none, 5658e6, Kind::Hdz, kBoth, kT0) && none.empty() && next_watch(none, 0, Kind::Hdz, kT0).hz == 0);
  // a channel tuned by hand (never listed) that this scan didn't see either
  std::vector<Pilot> blind;
  assert(drop_gone(blind, 5700e6, Kind::Analog, kAnalog, kT0));
}

static void test_scan_keeps_channel_still_there_or_not_scanned() {
  // seen again in this scan: kept
  std::vector<Pilot> list{H("R1", 5658e6, -20, kNow - 120000)};
  merge_pilots(list, {H("R1", 5658e6, -21, kNow)});
  assert(!drop_gone(list, 5658e6, Kind::Hdz, kBoth, kT0) && list.size() == 1);
  // its system wasn't scanned (an analog-only rescan while on HDZero): kept
  std::vector<Pilot> h{H("R1", 5658e6, -20, kNow - 120000)};
  assert(!drop_gone(h, 5658e6, Kind::Hdz, kAnalog, kT0) && h.size() == 1);
  // nothing was watched: nothing to drop
  assert(!drop_gone(h, 0, Kind::Analog, kBoth, kT0) && h.size() == 1);
}

static void test_scan_both_systems() {
  // most bars first, HDZero before analog among equals
  std::vector<Pilot> list;
  merge_pilots(list, {A(5800e6, 40, kNow), H("R1", 5658e6, -23, kNow), A(5740e6, 20, kNow), H("R8", 5917e6, -14, kNow)});
  assert(list.size() == 4);
  assert(list[0].kind == Kind::Hdz && list[0].name == "R1" && list[1].hz == 5800e6);  // 4 bars each
  assert(list[2].hz == 5740e6 && list[3].name == "R8");                                // 2 bars, 1 bar
  // one carrier is one pilot: an analog sighting on an HDZero carrier seen in the same scan goes
  std::vector<Pilot> same;
  merge_pilots(same, {H("R1", 5658e6, -20, kNow)});
  merge_pilots(same, {A(5660e6, 30, kNow + 300)});
  assert(same.size() == 1 && same[0].kind == Kind::Hdz);
  // ... but an analog pilot found there minutes after the HDZero one was last seen stays (the VTX was changed)
  merge_pilots(same, {A(5660e6, 30, kNow + 120000)});
  assert(same.size() == 2);
}

static void test_fault_window() {
  FaultWindow f;
  f.add(0);
  f.add(1000);
  assert(!f.unstable(1000));
  f.add(2000);
  assert(f.unstable(2000));
  assert(!f.unstable(7001));
  f.clear();
  assert(!f.unstable(2000));
}

static void test_snr_bars() {
  assert(snr_bars(10) == 1 && snr_bars(15) == 2 && snr_bars(25) == 3 && snr_bars(35) == 4 && snr_bars(60) == 4);
}

static void test_evm_bars() {
  assert(evm_bars(-13) == 1);
  assert(evm_bars(-16) == 2);
  assert(evm_bars(-19) == 3);
  assert(evm_bars(-22) == 4);
  assert(evm_bars(-40) == 4);
  assert(evm_bars(-5) == 1);
}

static void test_raceband() {
  assert(kRaceband.size() == 8);
  assert(std::string(kRaceband[0].first) == "R1" && kRaceband[0].second == 5658e6);
  assert(std::string(kRaceband[7].first) == "R8" && kRaceband[7].second == 5917e6);
}

// Android resets a thread's affinity when it moves the app between cpusets: keep_on_core puts it back.
// (Linux only: macOS has no thread affinity, and cores.cpp does nothing there.)
static void test_keep_on_core() {
#ifdef __linux__
  const int c = fastest_core();
  assert(c >= 0);
  assert(keep_on_core(c));    // was on all cores: pinned now
  assert(!keep_on_core(c));   // already there: nothing to do
  assert(sched_getcpu() == c);
  cpu_set_t all;
  CPU_ZERO(&all);
  for (int i = 0; i < CPU_SETSIZE; i++) CPU_SET(i, &all);
  assert(sched_setaffinity(0, sizeof all, &all) == 0);  // what Android did to the front-end thread
  assert(keep_on_core(c));
  cpu_set_t now;
  assert(sched_getaffinity(0, sizeof now, &now) == 0);
  assert(CPU_COUNT(&now) == 1 && CPU_ISSET(c, &now));
  assert(sched_setaffinity(0, sizeof all, &all) == 0);
#endif
}

static void test_gain_control() {
  GainControl g(12, 49.4);
  assert(g.update(150) == 12 && g.update(86) == 12 && g.update(259) == 12);  // in range: nothing
  assert(g.update(75) == 18);    // 6 dB low
  assert(g.update(1) == 18);     // the stretch after a change is skipped
  assert(g.update(150) == 18);
  assert(g.update(2) == 24);     // far too low: at most 6 dB up at a time
  g.update(150);
  assert(g.update(300) == 18);   // 6 dB high
  g.update(150);
  assert(g.update(1250) == 0);   // overloaded: 18 dB down, stopped by the bottom
  assert(g.update(150) == 0 && g.update(2000) == 0);  // no skip without a change
  GainControl hot(49.4, 49.4);   // the VTX comes on while the gain sits at the top
  assert(std::fabs(hot.update(1250) - 31.4) < 1e-9);
  hot.update(1250);
  assert(std::fabs(hot.update(900) - 15.4) < 1e-9);
  GainControl top(48, 49.4);
  assert(top.update(1) == 49.4 && top.update(1) == 49.4 && top.update(1) == 49.4);
  GainControl none(12, 0);       // a receiver without a gain range (the simulator)
  assert(none.update(1e4) == 0);
}

// The receiver as the analog follower sees it: a carrier of `signal` and thermal noise of `thermal` (rms at 0 dB
// of gain), both raised `slope` dB by a dB of gain (MEASURED 10-11 dB per 10 dB), over the ADC's own floor of 3,
// limited towards 1150 (the worst seen: 1107), clipped when the carrier's peaks (its rms: a constant envelope)
// pass the ADC's 1065.
struct Plant {
  double signal, thermal = 0.3, slope = 1.0;
  double raw(double gain_db) const {
    const double g = std::pow(10.0, gain_db * slope / 20);
    return std::sqrt((signal * signal + thermal * thermal) * g * g + 9);
  }
  double rms(double gain_db) const {
    const double x = raw(gain_db);
    return x / std::pow(1 + std::pow(x / 1150, 4), 0.25);
  }
  bool clipped(double gain_db) const { return raw(gain_db) > 1065; }
};

// `stretches` of 50 ms of `p` (its level read `jitter` off, one way then the other); returns the stretch after
// which the gain last moved (0: never).
static int follow(GainControl &g, const Plant &p, int stretches, double jitter = 0) {
  int last = 0;
  for (int i = 1; i <= stretches; i++) {
    const double before = g.gain();
    g.update(p.rms(before) * (1 + (i % 2 ? jitter : -jitter)), p.clipped(before));
    if (g.gain() != before) last = i;
  }
  return last;
}

static bool in_window(const GainControl &g, const Plant &p) {
  return p.rms(g.gain()) >= kAnalogGain.low && p.rms(g.gain()) <= kAnalogGain.high && !p.clipped(g.gain());
}

static void test_gain_follow_analog() {
  const double max = 49.4;
  const Plant near{250}, mid{100}, far{1.0}, none{0};
  {  // near: 995 raw at the starting 12 dB. Down once, after 0.1 s over the window
    GainControl g(12, max, kAnalogGain);
    assert(follow(g, near, 200, 0.02) == 2 && g.changes() == 1 && g.gain() < 12 && in_window(g, near));
  }
  {  // very near: clipped at 12 dB. Down 12 dB on the first stretch, and that is inside the window
    GainControl g(12, max, kAnalogGain);
    const Plant hot{300};
    assert(g.update(hot.rms(12), hot.clipped(12)) == 0);
    assert(follow(g, hot, 200, 0.02) == 0 && g.changes() == 1 && in_window(g, hot));
  }
  {  // too near for the bottom of the range: it stays there, and does not count changes it cannot make
    GainControl g(12, max, kAnalogGain);
    const Plant over{3000};
    follow(g, over, 200);
    assert(g.gain() == 0 && g.changes() == 1);
  }
  {  // already right: nothing
    GainControl g(12, max, kAnalogGain);
    assert(follow(g, mid, 200, 0.02) == 0 && g.changes() == 0);
  }
  {  // far: 5 at 12 dB, nearly all of it the ADC's floor. Up in three moves within 1.1 s, never over the window
    GainControl g(12, max, kAnalogGain);
    for (int i = 0; i < 200; i++) {
      const double before = g.gain();
      g.update(far.rms(before), far.clipped(before));
      assert(g.gain() >= before && far.rms(g.gain()) <= kAnalogGain.high);
    }
    assert(g.changes() == 3 && in_window(g, far));
    GainControl h(12, max, kAnalogGain);
    assert(follow(h, far, 200) <= 21);
  }
  {  // ... also where a dB of gain gives 1.1 dB of level: the larger steps do not pass the window
    GainControl g(12, max, kAnalogGain);
    const Plant steep{1.0, 0.3, 1.1};
    for (int i = 0; i < 200; i++) {
      const double before = g.gain();
      g.update(steep.rms(before), steep.clipped(before));
      assert(g.gain() >= before);
    }
    assert(in_window(g, steep));
  }
  {  // near -> far (44 dB weaker at once) -> near: settled within 1.8 s / 0.6 s, in the window, no move after
    GainControl g(12, max, kAnalogGain);
    follow(g, near, 100, 0.02);
    unsigned c = g.changes();
    assert(follow(g, far, 400, 0.02) <= 36 && in_window(g, far) && g.changes() - c <= 5);
    c = g.changes();
    assert(follow(g, near, 400, 0.02) <= 12 && in_window(g, near) && g.changes() - c <= 5);
  }
  {  // a level on the window's lower edge, read 3 % either side of it: no hunting (at most one move, to the middle)
    GainControl g(12, max, kAnalogGain);
    const Plant edge{kAnalogGain.low / std::pow(10.0, 12 / 20.0), 0};
    assert(std::fabs(edge.rms(12) - kAnalogGain.low) < 2);
    follow(g, edge, 2000, 0.03);
    assert(g.changes() == 0);  // (half its readings are inside: it stays)
    const Plant under{edge.signal * 0.96, 0};  // just under it: every reading outside or on the edge
    follow(g, under, 2000, 0.03);
    assert(g.changes() == 1 && in_window(g, under) && std::fabs(under.rms(g.gain()) - kAnalogGain.target) < 30);
    GainControl h(12, max, kAnalogGain);  // ... and on the upper edge
    const Plant top{kAnalogGain.high * 1.07 / std::pow(10.0, 12 / 20.0), 0};  // (reads ~800 once limited)
    assert(std::fabs(top.rms(12) - kAnalogGain.high) < 15);
    follow(h, top, 2000, 0.03);
    assert(h.changes() == 0);
    const Plant over{top.signal * 1.08, 0};
    follow(h, over, 2000, 0.03);
    assert(h.changes() == 1 && in_window(h, over));
  }
  {  // a fade of 0.25 s (20 dB down) and a level swinging 5 dB either way are not followed
    GainControl g(12, max, kAnalogGain);
    const Plant faded{10};
    follow(g, mid, 50);
    assert(follow(g, faded, 5) == 0);
    assert(follow(g, mid, 50) == 0);
    for (int i = 0; i < 400; i++) {
      const Plant swing{100 * std::pow(10.0, 5 * std::sin(i * 0.3) / 20)};
      g.update(swing.rms(g.gain()), swing.clipped(g.gain()));
    }
    assert(g.changes() == 0);
  }
  {  // no carrier: the gain goes up until the receiver's noise fills the window or the range ends, and stays;
     // a transmitter switched on beside it is then answered within 0.6 s
    GainControl g(12, max, kAnalogGain);
    const int last = follow(g, none, 400, 0.02);
    assert(last <= 40 && g.gain() > 40);
    assert(follow(g, near, 400, 0.02) <= 12 && in_window(g, near));
  }
  {  // a receiver without a gain range (the simulator without KP_SIM_GAIN)
    GainControl g(12, 0, kAnalogGain);
    assert(g.update(1, false) == 12);  // (held 0.3 s first)
    follow(g, far, 20);
    assert(g.gain() == 0);
  }
}

int main() {
  test_gain_control();
  test_gain_follow_analog();
  test_scan_nothing_ever();
  test_scan_nothing_keeps_watched_channel();
  test_scan_best_first();
  test_scan_merge_rule();
  test_scan_prefers_watched_over_best();
  test_scan_old_pilots_not_auto_watched();
  test_scan_back_to_blind_watch();
  test_scan_both_systems();
  test_scan_drops_gone_channel();
  test_scan_keeps_channel_still_there_or_not_scanned();
  test_snr_bars();
  test_fault_window();
  test_evm_bars();
  test_raceband();
  test_keep_on_core();
  std::puts("radio_unit: ok");
  return 0;
}
