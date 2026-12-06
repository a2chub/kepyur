// Diversity "Best": of the adapter's two antennas, one at a time through the one-antenna decoder.
//
// A change of antenna is not free here: the equalizer's channel is the old antenna's for 32 symbols around it
// and the frame it falls in is damaged (README.md "Best antenna"). So the antenna in use is kept while the
// front end reads it clean, however strong the other is; while it is weak, or nothing is locked, the stronger
// one is taken, with no minimum time on either (a fade is as short as a frame).
#pragma once
#include <cstddef>
#include <cstdint>

#include "resample.h"

namespace hdz {

class AntennaSelect {
 public:
  AntennaSelect(int input_msps = 40) : prep_(input_msps) {}
  static constexpr int BLOCK = 4096, STAT = BLOCK / 8;  // pairs per decision (0.1 ms); pairs of each block measured
  // weak: the reading under which the antenna may be left; how much more power the other must have, dB; the
  // power's smoothing per block (0.8 ms)
  static constexpr float kWeakDb = 20, kStepDb = 1.5f, kSmooth = 1.f / 8;
  // a, b: the same `pairs` instants of each antenna as the adapter sent them (B not yet delayed), int16 I, Q.
  // Leaves in `a` the receiving antenna's samples, its own offset taken out; `b` is used as scratch.
  // locked, reading_db: the front end's state now (Status::locked, Status::ant_snr_db[0]).
  // State carries across calls: any chunking gives the same output (for the same locked and reading_db).
  void process(int16_t *a, int16_t *b, size_t pairs, bool locked, float reading_db);
  int active() const { return sel_; }  // 0 = A, 1 = B
  uint64_t switches() const { return switches_; }

 private:
  void block_done(bool locked, float reading_db);

  AntennaPrep prep_;  // B lined up with A, receiving or not: a symbol sits at the same samples on both
  int fill_ = 0;      // pairs of the current block done
  int sel_ = 0;
  uint64_t switches_ = 0;
  int blocks_ = 0;    // blocks summed, up to 64
  // per antenna. This block's first STAT pairs: sum of I, of Q, of I^2 + Q^2
  int64_t si_[2] = {}, sq_[2] = {}, sp_[2] = {};
  double mi_[2] = {}, mq_[2] = {};   // the offset: the mean of each block, a running mean of 64 (as Resampler::remove_dc)
  int di_[2] = {}, dq_[2] = {};      // the same, rounded, as it was when the current block began
  double pw_[2] = {};                // power with the offset out, smoothed
};

}  // namespace hdz
