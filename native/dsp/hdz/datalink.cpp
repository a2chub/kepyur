#include "datalink.h"

#include <algorithm>
#include <cstring>

#include "tables.h"

namespace hdz {
namespace {

// state = the last 6 input bits, newest in bit 0. For a state reached with input b = s & 1 from p0 = s >> 1 or
// p1 = p0 | 32: the two outputs as +-1 (u: delays 0, 2, 3, 5, 6; v: delays 0, 1, 2, 3, 6).
struct Code {
  float eu[2][64], ev[2][64];
  uint8_t crc8[256];  // the firmware's crc8tab: polynomial 0xD5
  Code() {
    for (int s = 0; s < 64; s++)
      for (int hi = 0; hi < 2; hi++) {
        const int reg = (((s >> 1) | (hi ? 32 : 0)) << 1) | (s & 1);  // bit i = the input i cells ago
        const auto tap = [&](int mask) { return __builtin_parity(reg & mask) ? 1.0f : -1.0f; };
        eu[hi][s] = tap(0b1101101), ev[hi][s] = tap(0b1001111);
      }
    for (int i = 0; i < 256; i++) {
      int c = i;
      for (int k = 0; k < 8; k++) c = (c & 0x80) ? ((c << 1) ^ 0xD5) & 0xFF : (c << 1) & 0xFF;
      crc8[i] = uint8_t(c);
    }
  }
};
const Code CODE;

const uint8_t SYNC[6] = {1, 0, 0, 1, 1, 1};  // bits 2..7 of a block; inverted in place 0 of the 8-block cycle

}  // namespace

DataLink::DataLink() { reset(); }

void DataLink::reset() {
  osd_.format_count = 0;
  std::fill(std::begin(pm_), std::end(pm_), 0.0f);
  n_ = 0, synced_ = false, nb_ = 0, fill_ = 0, bad_sync_ = 0, nbuf_ = 0;
}

void DataLink::push(const std::complex<float> *c) {
  // the picture's grid has these cells at 45 degrees + a quarter turn each; u and v are the two axes
  for (int i = 0; i < 3; i++) cell(c[i].imag(), c[i].real());
}

void DataLink::cell(float su, float sv) {
  float nm[64];
  uint64_t dec = 0;
  for (int s = 0; s < 64; s++) {
    const float m0 = pm_[s >> 1] + su * CODE.eu[0][s] + sv * CODE.ev[0][s];
    const float m1 = pm_[(s >> 1) | 32] + su * CODE.eu[1][s] + sv * CODE.ev[1][s];
    nm[s] = std::max(m0, m1);
    dec |= uint64_t(m1 > m0) << s;
  }
  std::memcpy(pm_, nm, sizeof pm_);
  hist_[n_ % HIST] = dec;
  n_++;
  if (n_ < 128 + LAG || (n_ - LAG) % 128) return;
  // decide the 128 cells that are now LAG back, from the best state
  const int best = int(std::max_element(pm_, pm_ + 64) - pm_);
  const float top = pm_[best];
  for (float &m : pm_) m -= top;  // keep the metrics small
  uint8_t out[128 + LAG];
  int s = best;
  for (int i = 0; i < 128 + LAG; i++) {
    out[128 + LAG - 1 - i] = uint8_t(s & 1);
    s = (s >> 1) | ((hist_[(n_ - 1 - i) % HIST] >> s & 1) ? 32 : 0);
  }
  for (int i = 0; i < 128; i++) bit(out[i]);
}

void DataLink::bit(uint8_t b) {
  if (synced_) {
    blk_[fill_++] = b ^ uint8_t(pol_);
    if (fill_ == 128) block(), fill_ = 0;
    return;
  }
  // 8 blocks back to back whose sync words are all right, one of them (place 0) inverted; the bits may all be
  // inverted too (a codeword's inverse is a codeword): the 7 alike give the polarity
  ring_[nb_++ % 1024] = b;
  if (nb_ < 1024) return;
  int odd = -1, ones = 0;
  for (int j = 0; j < 8; j++) {
    const uint64_t at = nb_ - 1024 + 128 * j + 2;
    const uint8_t x = ring_[at % 1024] ^ SYNC[0];
    for (int i = 1; i < 6; i++)
      if ((ring_[(at + i) % 1024] ^ SYNC[i]) != x) return;
    ones += x;
    if (x) odd = j;
  }
  if (ones != 1 && ones != 7) return;
  pol_ = ones == 7;
  if (pol_)
    for (int j = 0; j < 8; j++)
      if (ring_[(nb_ - 1024 + 128 * j + 2) % 1024] == SYNC[0]) odd = j;  // the one that is not inverted
  synced_ = true, fill_ = 0, bad_sync_ = 0, nb_ = 0;
  place_ = (8 - odd) % 8;  // of the block that starts now
}

void DataLink::block() {
  const int place = place_;
  place_ = (place_ + 1) % 8;
  for (int i = 0; i < 6; i++)
    if (blk_[2 + i] != (SYNC[i] ^ uint8_t(place == 0))) {
      if (++bad_sync_ == 4) synced_ = false;
      return;
    }
  bad_sync_ = 0;
  if (!(blk_[0] && blk_[1])) return;  // idle
  const uint8_t *idle = DL_IDLE[place];
  uint8_t pay[120];
  for (int i = 0; i < 120; i++) pay[i] = blk_[8 + i] ^ ((idle[1 + i / 8] >> (7 - i % 8)) & 1);
  for (int d = 0; d < 15; d++) {
    int v = 0;
    for (int i = 0; i < 8; i++) v = (v << 1) | pay[DL_PERM[8 * d + i]];
    byte(uint8_t(v));
  }
}

void DataLink::byte(uint8_t v) {
  buf_[nbuf_++] = v;
  const auto drop = [&](int k) { nbuf_ -= k, std::memmove(buf_, buf_ + k, size_t(nbuf_)); };
  // 56 80 type len data[len] crc0 crc1; the firmware's longest packet is 74 bytes
  for (;;) {
    if (nbuf_ && buf_[0] != 0x56) { drop(1); continue; }
    if (nbuf_ >= 2 && buf_[1] != 0x80) { drop(1); continue; }
    if (nbuf_ < 4) return;
    const int len = buf_[3], all = len + 6;
    if (all > 74) { osd_.bad++, drop(2); continue; }
    if (nbuf_ < all) return;
    uint8_t c0 = 0, c1 = 0;
    for (int i = 0; i < all - 2; i++) c0 ^= buf_[i], c1 = CODE.crc8[c1 ^ buf_[i]];
    if (c0 != buf_[all - 2] || c1 != buf_[all - 1]) { osd_.bad++, drop(2); continue; }
    osd_.packets++;
    packet(buf_[2], buf_ + 4, len);
    drop(all);
  }
}

void DataLink::packet(uint8_t type, const uint8_t *d, int n) {
  if (type == 0xFF) {
    if (n == 15) {
      osd_.format_count = osd_.format_count && osd_.status[0] == d[0] ? 2 : 1;
      std::memcpy(osd_.status, d, 15);
      osd_.have_status = true;
    }
    return;
  }
  // an OSD row: a mask of the columns that hold a character, (30 x 16 only: 4 bytes marking where strings start,)
  // the characters, a bit per character for the second font page.
  // The screen is the goggles': 50 x 18 whatever the VTX's grid (hdzero-goggle src/core/msp_displayport.c,
  // parser_osd). Of a 30 x 16 row each string starts at column c * 427 >> 8 (30 -> 50) and runs on from there, blanks
  // included; "HD 30 x 16" sits 10 columns in and a row down. 53 x 20 is the VTX firmware's only: kept as it is.
  const int res = (type >> 5) & 3, row = type & 31;
  const bool hd = res == 1 || res == 3;
  const int in_cols = res == 1 ? 50 : res == 3 ? 53 : 30, in_rows = res == 1 ? 18 : res == 3 ? 20 : 16, text = hd ? 7 : 8;
  const int cols = res == 3 ? 53 : 50, rows = res == 3 ? 20 : 18;
  if (type >> 7 || row >= in_rows || n < text) return;
  int on = 0;
  for (int c = 0; c < in_cols; c++) on += d[c >> 3] >> (c & 7) & 1;
  if (text + on > n) return;
  const uint32_t loc = res == 0 ? uint32_t(d[4]) | uint32_t(d[5]) << 8 | uint32_t(d[6]) << 16 | uint32_t(d[7]) << 24 : 0;
  uint16_t line[Osd::COLS] = {};
  for (int c = 0, k = 0, w = 0; c < in_cols; c++) {
    uint16_t ch = 0;
    if (d[c >> 3] >> (c & 7) & 1) {
      const int at = text + on + (k >> 3);
      ch = uint16_t(d[text + k] + (at < n && (d[at] >> (k & 7) & 1) ? 256 : 0)), k++;
    }
    if (res == 0) {
      if (loc >> c & 1) w = c * 427 >> 8;
      line[w] = ch, w = w + 1 < 50 ? w + 1 : 0;
    } else {
      line[res == 2 ? c + 10 : c] = ch;
    }
  }
  const int to = res == 2 ? row + 1 : row;
  if (osd_.cols != cols || osd_.rows != rows) {
    std::memset(osd_.cell, 0, sizeof osd_.cell);
    osd_.cols = cols, osd_.rows = rows, osd_.serial++;
  }
  if (std::memcmp(osd_.cell[to], line, sizeof line)) std::memcpy(osd_.cell[to], line, sizeof line), osd_.serial++;
}

}  // namespace hdz
