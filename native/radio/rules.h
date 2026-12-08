// The radio's rules, kept apart from the hardware so they can be tested: how a scan's sightings merge into the
// list of pilots and what is watched next, when stream restarts count as an unstable USB link, signal bars from
// analog's SNR and HDZero's EVM, and the gain that follows the signal level (HDZero; analog when asked).
#pragma once
#include <array>
#include <cstdint>
#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace kp {

enum class Kind { Analog, Hdz };
enum : int { kAnalog = 1, kHdz = 2, kBoth = 3 };  // the systems a scan looks for, a bit each
inline const char *kind_name(Kind k) { return k == Kind::Hdz ? "hdzero" : "analog"; }

// A video signal a scan found, of either system.
struct Pilot {
  Kind kind = Kind::Analog;
  double hz = 0;         // carrier (analog: as measured; HDZero: the channel's)
  std::string name;      // nearest standard channel ("R4"), "" if none
  std::string std_name;  // analog: NTSC / PAL; HDZero: "HDZero"
  float snr_db = 0;      // analog: the hump over the noise floor
  float evm_db = 0;      // HDZero: the decoder's constellation error, more negative is better
  int64_t seen_ms = 0;   // steady-clock ms of the last scan that saw it
  int bars() const;      // 1..4, comparable between the systems
};

// Raceband carriers: the channels an HDZero scan visits.
inline constexpr std::array<std::pair<const char *, double>, 8> kRaceband{{
    {"R1", 5658e6}, {"R2", 5695e6}, {"R3", 5732e6}, {"R4", 5769e6},
    {"R5", 5806e6}, {"R6", 5843e6}, {"R7", 5880e6}, {"R8", 5917e6},
}};

// Merge sightings into `list`. The same pilot (same kind, within 4 MHz) is replaced by the newer sighting unless
// that is much worse (analog: over 3 dB less SNR; HDZero: over 3 dB more EVM), then only seen_ms is updated. One
// carrier is one pilot: an analog sighting within 8 MHz of an HDZero pilot seen in the same minute is dropped
// (analog's hump finder takes humps as wide as HDZero's). Sorted best first: most bars, HDZero before analog
// among equals, then each system's own measure.
void merge_pilots(std::vector<Pilot> &list, const std::vector<Pilot> &found);

// What to watch after a scan that began at scan_t0_ms; hz 0 = go idle. In order: the listed pilot of
// resume_kind within 4 MHz of resume_hz (what was watched before the scan, or asked for); the best pilot seen
// in this scan; resume_hz itself if > 0 (nothing there now, but it was asked for or being watched).
struct Next {
  double hz;
  Kind kind;
};
Next next_watch(const std::vector<Pilot> &list, double resume_hz, Kind resume_kind, int64_t scan_t0_ms);

// After a whole scan: the channel watched before it (resume_hz, resume_kind) is off the air when its system was
// scanned and nothing of that kind within 4 MHz was seen since scan_t0_ms. Then its row is dropped from `list` and
// true says not to resume it (next_watch with resume_hz 0: the best of this scan, else idle).
bool drop_gone(std::vector<Pilot> &list, double resume_hz, Kind resume_kind, int systems, int64_t scan_t0_ms);

// Stream restarts during a watch: unstable at 3 or more within the last 5 s.
class FaultWindow {
 public:
  void add(int64_t now_ms);
  bool unstable(int64_t now_ms) const;
  void clear() { t_.clear(); }

 private:
  std::deque<int64_t> t_;
};

// 1..4 bars. HDZero's EVM: -13 dB -> 1, -16 -> 2, -19 -> 3, -22 -> 4. Analog's SNR: 15 dB -> 2, 25 -> 3, 35 -> 4.
int evm_bars(float evm_db);
int snr_bars(float snr_db);

// The gain during a watch, from the level of the samples (rms in 12-bit ADC units). Too little gain leaves a
// weak signal under the ADC's own noise, too much overloads the receiver (dsp/hdz/README.md "Gain"). Outside
// low..high the gain moves towards target in whole dB, at most `up` up and `down` down per change, and the
// stretch after a change is skipped (it holds samples of both gains). up_hold / down_hold: how many stretches in
// a row must be under low / over high before the gain moves (1: at once). clip_down > 0: a stretch that says it
// is clipped moves the gain down by that much at once, whatever its level reads (a limited signal reads lower
// than it is).
struct GainLaw {
  double target, low, high;  // rms
  double up, down;           // dB per change
  int up_hold = 1, down_hold = 1;
  double clip_down = 0;
};
// HDZero. MEASURED: clean at rms 411, overloaded at 810; an overloaded receiver limits at rms ~1250, so the level
// it shows is never above the true one and a large step down cannot overshoot (down is what 1250 asks for).
inline constexpr GainLaw kHdzGain{150, 85, 260, 6, 18};
// Analog FM (kp_live --gain follow), stretches of 50 ms. An FM carrier has a constant envelope: its peaks are at
// its rms, so it may sit far nearer the ADC's limit than HDZero's OFDM. MEASURED (2026-12-08, one T3U Plus, IQ
// recordings replayed, level = the stronger antenna's rms with its DC out): the picture's temporal noise falls
// steeply up to rms ~100 (3 m: 7.2 at rms 37, 6.0 at 98; far: 16.3 at 12, 12.9 at 92), by 1-3 % more up to
// ~300 and not measurably above (3 m: 5.83 at 338, 5.76 at 991 with |I|, |Q| limited at ~1065). The chip's own
// AGC at 30 cm read rms ~1107 with a much noisier picture. So: keep 200..800, go to 400, which leaves 6 dB to
// either edge (no hunting at an edge: one move lands in the middle) and 8 dB from the target to the limit.
// Up only after 0.3 s under the window (a fade is not followed), down after 0.1 s over it, and at once by
// 12 dB when clipped (from the limit that lands at ~265: inside the window, so it cannot bounce).
inline constexpr GainLaw kAnalogGain{400, 200, 800, 12, 12, 6, 2, 12};
// rms at or over which a stretch of analog samples counts as clipped, and the |I| or |Q| a clipped sample has
// (the watch calls a stretch clipped when over kClipShare of its samples have one).
inline constexpr double kClipRms = 1000, kClipSample = 1024, kClipShare = 0.01;

class GainControl {
 public:
  static constexpr double kTarget = kHdzGain.target, kLow = kHdzGain.low, kHigh = kHdzGain.high;  // rms
  static constexpr double kUp = kHdzGain.up, kDown = kHdzGain.down;                               // dB per change
  explicit GainControl(double gain_db = 12, double max_db = 0, const GainLaw &law = kHdzGain)
      : law_(law), gain_(gain_db), max_(max_db) {}
  // one stretch of samples; returns the gain to use from now on
  double update(double rms, bool clipped = false);
  double gain() const { return gain_; }
  unsigned changes() const { return changes_; }

 private:
  GainLaw law_;
  double gain_, max_;
  bool skip_ = false;
  int low_n_ = 0, high_n_ = 0;  // stretches in a row under / over the window
  unsigned changes_ = 0;
};

}  // namespace kp
