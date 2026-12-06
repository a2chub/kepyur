// HDZero format selection on the tuned channel. Bandwidth can be acquired before
// the link locks. Only the VTX parameter packet distinguishes the Wide layouts.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include "blocks.h"
#include "tables.h"

namespace hdz {

// hd-zero/hdzero-vtx, get_tx_data_5680. 0x99 is also the firmware fallback.
// 0x44 (crop), 0x66 and 0x77 do not have verified layouts here.
inline std::optional<Format> status_format(uint8_t code) {
  switch (code) {
    case 0x99: return Format::Legacy;
    case 0x55: return Format::Nano720;
    case 0xee: return Format::Wide90;
    case 0x33: return Format::Narrow60;
    default: return {};
  }
}

// Fold the normalized cyclic-prefix correlation at both candidate symbol
// periods. A tone or DC correlates at every phase, so subtract the median.
// Work on a few ms of contiguous raw IQ, only when searching for a link.
inline double prefix_score(const int16_t *iq, size_t pairs, int input, int output) {
  constexpr int bins = 64;
  std::array<double, bins> re{}, im{}, power{}, score{};
  const int delay = (N * input + output / 2) / output;
  const double step = 3.0 * bins * output / (T * input);
  double phase = 0;
  for (size_t i = 0; i + delay < pairs; i += 3) {
    const int b = int(phase);
    const double x = iq[2*i], y = iq[2*i+1], u = iq[2*(i+delay)], v = iq[2*(i+delay)+1];
    re[b] += x*u + y*v;
    im[b] += x*v - y*u;
    power[b] += x*x + y*y + u*u + v*v;
    phase += step;
    if (phase >= bins) phase -= bins;
  }
  for (int b = 0; b < bins; ++b)
    if (power[b] > 0) score[b] = 2 * std::hypot(re[b], im[b]) / power[b];
  std::sort(score.begin(), score.end());
  return score.back() - score[bins / 2];
}

// A band change requires two consecutive, unambiguous windows.
// Never choose a different Wide layout on bandwidth evidence alone.
class BandProbe {
 public:
  static constexpr size_t PAIRS = 16 * 8192;
  Format check(Format current, const int16_t *a, const int16_t *b = nullptr) {
    const int input = picture(current).input_msps();
    const auto score = [&](int msps) {
      const double x = prefix_score(a, PAIRS, input, msps);
      return b ? std::max(x, prefix_score(b, PAIRS, input, msps)) : x;
    };
    const double wide = score(27), narrow = score(17);
    const bool other = std::max(wide, narrow) >= 0.24 && std::abs(wide - narrow) >= 0.14 &&
                       (narrow > wide) != (current == Format::Narrow60);
    if (other && previous_) {
      previous_ = false;
      return narrow > wide ? Format::Narrow60 : Format::Legacy;
    }
    previous_ = other;
    return current;
  }
 private:
  bool previous_ = false;
};

}  // namespace hdz
