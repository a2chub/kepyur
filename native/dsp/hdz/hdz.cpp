#include "hdz.h"

#include "blocks.h"

namespace hdz {

Decoder::Decoder(Options o)
    : fe_(o.offset_hz, o.avg_cycles, o.antennas, o.format, o.input_msps),
      rgbx_(size_t(fe_.layout().width) * fe_.layout().height * 4),
      on_cells_([this](const uint8_t *cells, size_t n, int, int) {
        fe_.layout().decode(cells, n, rgbx_.data(), &prof_);
        (*on_frame_)(rgbx_.data());
      }) {}

void Decoder::push(const int16_t *iq, size_t pairs, const FrameFn &on_frame, const int16_t *iq_b) {
  on_frame_ = &on_frame;
  fe_.push(iq, pairs, on_cells_, iq_b);
}

Profile Decoder::profile() const {
  Profile p = fe_.profile();
  p.blocks = prof_.blocks, p.colour = prof_.colour;
  return p;
}

}  // namespace hdz
