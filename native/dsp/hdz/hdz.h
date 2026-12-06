// kepyur-hd native decoder: HDZero IQ -> RGBX frames.
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace hdz {

constexpr int W = 960, H = 720;
constexpr int ROWS = 90, UNITS = 60, UNIT = 62;              // picture rows of 8 lines, units per row, cells per unit
constexpr size_t STREAM = size_t(89 * UNITS + 50) * UNIT;    // cells of picture in a 426-symbol frame

}  // namespace hdz

#include "frontend.h"

namespace hdz {

// Samples in, RGBX frames out. Single-threaded; nothing is allocated in push. While unlocked nothing is
// delivered (the caller keeps showing its last frame).
struct DecoderOptions {  // outside Decoder: GCC rejects `= {}` of a nested struct with member initializers
  double offset_hz = -1.98e6;  // where the carrier sits in the input
  int avg_cycles = 8;          // scattered-pilot cycles the channel estimate averages
  int antennas = 1;            // 2: push takes the second antenna's samples too (FrontEnd)
  Format format = Format::Legacy;
  int input_msps = 40;
};

class Decoder {
 public:
  using Options = DecoderOptions;
  using FrameFn = std::function<void(const uint8_t *rgbx)>;  // layout width * height * 4 bytes, valid during the call
  explicit Decoder(Options o = {});
  Decoder(const Decoder &) = delete;  // the front end's callback points at this object: hold it by pointer
  Decoder &operator=(const Decoder &) = delete;
  void push(const int16_t *iq, size_t pairs, const FrameFn &on_frame, const int16_t *iq_b = nullptr);
  Status status() const { return fe_.status(); }
  const Osd &osd() const { return fe_.osd(); }  // the data link's state (same thread as push)
  Profile profile() const;  // seconds per stage so far

 private:
  FrontEnd fe_;
  std::vector<uint8_t> rgbx_;
  const FrameFn *on_frame_ = nullptr;
  FrontEnd::FrameFn on_cells_;
  Profile prof_;  // blocks and colour
};

}  // namespace hdz
