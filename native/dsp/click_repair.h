// kepyur front end: FM click repair (DecoderOpts::click_repair), between the discriminator and the decoder.
//
// Near the FM threshold the noise is at moments larger than the carrier: the sum's envelope dips towards zero and
// its phase goes round the origin once more or once less than the carrier's did. The discriminator gives the
// derivative of that phase: a spike of 2 pi in area (fs MHz x samples), which after the video filters is a dot
// brighter than white or darker than black, a few pixels wide: the sparkles of a weak picture.
//
// Where: runs of samples taken while the envelope was far below its mean (|y|^2 under kDip of the mean power,
// and under kNoise times the noise power: a strong signal's own ripples are not dips), up to kMaxRun long.
// What: the run's samples are replaced by their own mean, so the phase before and after the run stays what it
// was and nothing is added below the run's own rate (a sample put in from its neighbours alone would move the
// phase by whatever the dip had done to it, and that is worse than the dip: MEASURED, see the commit). And when that
// mean is more than half a turn's worth away from the samples kBase before and after the run, one whole turn is
// taken out: the click.
//
// The output is the input kDelay samples late (1 us at 20 MS/s): what a run needs to be seen whole, with the
// samples after it. Single-threaded (demod()'s side); the counts can be read from any thread.
#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace kp {

class ClickRepair {
 public:
  static constexpr int kMaxRun = 12;  // samples: a longer dip is a fade, not a click, and is left alone
  static constexpr int kBase = 6;     // samples either side of a run that say where the video was (~a subcarrier period)
  static constexpr int kDelay = kMaxRun + kBase + 2;  // samples the output is late

  // fs: the discriminator's sample rate (Hz); its output is in MHz, so a turn of phase is fs / 1e6 in area.
  explicit ClickRepair(double fs);
  // d: n samples of discriminator output, d[j] from the stream's samples j - 1 and j; r, q: those n samples of the
  // stream (I and Q). d is replaced by the repaired output, kDelay samples late. Any chunking gives the same.
  void run(float *d, const float *r, const float *q, int n);
  uint64_t clicks() const { return _clicks.load(std::memory_order_relaxed); }  // whole turns taken out
  uint64_t dips() const { return _dips.load(std::memory_order_relaxed); }      // runs evened out (clicks included)

 private:
  // MEASURED (19 two-antenna recordings, 2026-12-08): 0.05 and 2 gave the weakest one under half of this gain; 0.5 added
  // noise to the strong ones.
  static constexpr float kDip = 0.2f, kNoise = 1.0f;
  static constexpr int kBlock = 256;      // samples the envelope's moments are taken over ...
  static constexpr float kAlpha = 0.25f;  // ... and smoothed with, block to block
  static constexpr int kHist = kBase + 2;  // samples kept behind the output's first

  void repair(int from, int to);

  float _turn;                 // one turn of phase, MHz x samples
  std::vector<float> _d;       // kHist samples that went out, kDelay that have not, then the chunk in hand
  std::vector<uint8_t> _bad;   // ... and for each: taken in a dip
  std::vector<float> _p;       // the chunk's |y|^2
  float _plast = 0;            // |y|^2 of the stream's sample before the chunk
  float _thr = 0;              // |y|^2 below which a sample is in a dip (0 until the first block)
  double _s2 = 0, _s4 = 0, _m2 = 0, _m4 = 0;  // this block's sums of |y|^2 and |y|^4; those smoothed, per sample
  int _fill = 0;
  bool _first = true;
  int _next = 0;               // where the next run may begin, from the output's first sample of the next chunk
  bool _long = false;          // a dip longer than kMaxRun is running
  std::atomic<uint64_t> _clicks{0}, _dips{0};
};

}  // namespace kp
