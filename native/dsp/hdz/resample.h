// Mixer and resampler: 40 or 20 MS/s int16 I, Q -> 27 or 17 MS/s complex with the HDZero carrier at 0 Hz.
#pragma once
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace hdz {

// cr[i] + i ci[i] = exp(i (a + b i)) for i < n (n >= 32): two sin / cos, the rest by multiplying, each value from
// the one 32 before it (8 chains of 4 side by side: plain loops that vectorise). Re-seed within a few thousand
// values: float rounding grows by 6e-8 a step.
void ramp(float *cr, float *ci, int n, double a, double b);

class Resampler {
 public:
  // offset_hz: where the carrier sits in the input; the output has it at 0 Hz.
  // Supported rates in MS/s: 40 -> 27 (Wide), 40 or 20 -> 17 (Narrow).
  explicit Resampler(double offset_hz, int output_msps = 27, int input_msps = 40);
  size_t capacity(size_t pairs) const { return pairs * up_ / down_ + 2; }
  // Take the input's offset out before the mixer: the mean of each whole BLOCK of inputs, as a running mean of the
  // last 64, comes off the blocks after it. The 8812BU's path B has ~21 LSB, 12 dB over one carrier: on a channel
  // tuned without a shift it fills the signal's empty centre. Path A of one adapter measured I 167, Q 368 LSB
  // under a signal of 1580 LSB rms at 20 MS/s: Narrow does not decode with that left in. Call before the first
  // process.
  void remove_dc() { dc_ = true; }
  // Shift by -offset_hz, scale by 1 / 32768, resample. `out` must hold capacity(pairs) values.
  // State carries across calls: any chunking gives the same output. Returns the number of values written.
  size_t process(const int16_t *iq, size_t pairs, std::complex<float> *out);

  static constexpr int UP = 27, DOWN = 40, TAPS = 24;  // taps per polyphase branch

 private:
  template <int Rate> size_t process_at(const int16_t *iq, size_t pairs, std::complex<float> *out);
  int up_, down_;
  static constexpr int BLOCK = 4096;         // inputs per oscillator table; it is rebuilt at multiples of it
  std::vector<float> h_;                     // UP x TAPS, branch-major, oldest input first
  std::vector<float> re_, im_;               // mixed input: TAPS - 1 of history, then up to BLOCK new
  int fill_ = TAPS - 1;                      // valid samples in re_ / im_
  int64_t t_ = int64_t(up_) * (TAPS - 1);     // next output: UP x (index of its newest input) + its phase
  std::vector<float> osc_r_, osc_i_;         // mixer: exp(2 pi i cycles_per_sample n) for the inputs of this BLOCK
  double cycles_per_sample_;
  uint64_t n_ = 0;                           // input samples so far
  bool dc_ = false;
  int32_t sum_i_ = 0, sum_q_ = 0;            // remove_dc: this BLOCK's inputs so far (4096 x 32768 fits)
  double mean_i_ = 0, mean_q_ = 0;           // what comes off now
  int dc_blocks_ = 0;
};

// Two-antenna input (the 8812BU's path A and path B): B delayed to line up with A.
class AntennaPrep {
 public:
  static constexpr int SKEW = 6;  // samples B leads A at 40 MS/s (wifi-sdr FINDINGS: 5.9)
  AntennaPrep(int input_msps = 40) : skew_(input_msps == 20 ? SKEW / 2 : SKEW) {}
  // In place, int16 I, Q pairs of antenna B. State carries across calls: any chunking gives the same output.
  void process(int16_t *b, size_t pairs);

 private:
  size_t skew_;
  int16_t held_[2 * SKEW] = {};  // B's last SKEW pairs, still to come out
};

}  // namespace hdz
