// Block decoder: picture stream (one byte per cell) -> DCT coefficients -> frame. Port of spike/thumb.py.
#pragma once
#include <cstddef>
#include <cstdint>

namespace hdz {

// One unit of 62 cells -> the stream bits of its two luma blocks (22 cells) and its chroma halves (Cb = cells
// 44-52, Cr = 53-61): per block the sign bits cell by cell (I then Q), then the inner/outer bits the same way.
void unit_bits(const uint8_t *cells, uint8_t luma[2][88], uint8_t chroma[2][36]);

// 88 / 36 stream bits (0 or 1) -> 64 DCT coefficients in zigzag order, thumb.luma_coefficients /
// chroma_coefficients with half = 0: exact integers, 0 where not sent or not read.
void luma_coefficients(const uint8_t bits[88], int32_t out[64]);
void chroma_coefficients(const uint8_t bits[36], int32_t out[64]);

// One frame's picture stream (n_cells bytes, sending order) -> W x H x 4 bytes R, G, B, 255 (thumb.rgb, within +-1).
// Cells past n_cells, and the 10 unsent units of the last row, decode as zero bits.
// prof (optional): seconds spent in the blocks (parse + inverse DCT) and in the colour conversion are added to it.
struct Profile;
void decode_frame(const uint8_t *cells, size_t n_cells, uint8_t *rgbx, Profile *prof = nullptr);
// The same for picture rows row0 <= r < row1 only (8 lines each, ROWS in a frame). Rows do not depend on each
// other: threads may decode different rows of one frame at the same time.
void decode_rows(const uint8_t *cells, size_t n_cells, uint8_t *rgbx, int row0, int row1, Profile *prof = nullptr);

// The first four values also index the platform settings. Auto is a request, never an active layout.
enum class Format { Legacy, Nano720, Wide90, Narrow60, Auto };

// Supply up to max_cells bytes in
// sending order and width * height * 4 output bytes. Missing cells are zero-filled, excess cells ignored.
struct PictureLayout {
  int width, height;
  size_t max_cells;
  int row_cells, symbols, fps, msps;
  void (*decode_rows)(const uint8_t *, size_t, uint8_t *, int, int, Profile *);
  int rows() const { return (height + 7) / 8; }
  int input_msps() const { return msps == 17 ? 20 : 40; }
  void decode(const uint8_t *cells, size_t n, uint8_t *out, Profile *prof = nullptr) const {
    decode_rows(cells, n, out, 0, rows(), prof);
  }
};
const PictureLayout &picture(Format format);
const char *format_name(Format format);
bool parse_format(const char *name, Format &format);
extern const PictureLayout NANO_720P60, NANO_540P90, NANO_540P60;

}  // namespace hdz
