// No hardware or external reference recordings required.
#include <cassert>
#include <random>
#include <vector>

#include "datalink.h"
#include "detect.h"
#include "resample.h"

using namespace hdz;

// Send a VTX packet through the real link decoder, including both checksums,
// block interleaving and the convolutional code. Eight idle blocks give it sync.
void parameter(DataLink &link, uint8_t code, bool corrupt = false) {
  uint8_t bytes[30] = {0x56, 0x80, 0xff, 15, code};
  for (int i = 0; i < 19; ++i) {
    bytes[19] ^= bytes[i];
    bytes[20] ^= bytes[i];
    for (int k = 0; k < 8; ++k) bytes[20] = (bytes[20] << 1) ^ ((bytes[20] & 128) ? 0xd5 : 0);
  }
  if (corrupt) bytes[20] ^= 1;
  // 24 blocks preserve both the 8-block cycle and triple alignment.
  unsigned reg = DL_IDLE[7][15] & 63;
  std::complex<float> c[3];
  for (int block = 0; block < 24; ++block) {
    uint8_t bits[128];
    for (int i = 0; i < 128; ++i) bits[i] = (DL_IDLE[block % 8][i / 8] >> (7 - i % 8)) & 1;
    if (block == 8 || block == 9) {
      bits[0] = bits[1] = 1;
      for (int i = 0; i < 120; ++i)
        bits[8 + DL_PERM[i]] ^= (bytes[(block - 8) * 15 + i / 8] >> (7 - i % 8)) & 1;
    }
    for (int i = 0; i < 128; ++i) {
      reg = (reg << 1) | bits[i];
      const int j = (128 * block + i) % 3;
      c[j] = {__builtin_parity(reg & 0x4f) ? 1.f : -1.f, __builtin_parity(reg & 0x6d) ? 1.f : -1.f};
      if (j == 2) link.push(c);
    }
  }
}

void statuses() {
  DataLink link;
  const auto &o = link.osd();
  const uint8_t codes[] = {0x99, 0x55, 0xee, 0x33};
  for (int i = 0; i < 4; ++i) {
    parameter(link, codes[i]);
    assert(o.format_count == 1);
    parameter(link, codes[i], true);
    assert(o.format_count == 1);
    parameter(link, codes[i]);
    assert(o.format_count == 2 && status_format(o.status[0]) == Format(i));
  }
  assert(o.packets == 8 && o.bad == 4);
  link.reset();
  assert(o.format_count == 0);
  for (int code : {0x44, 0x66, 0x77, 0xff}) assert(!status_format(code));
}

void bands(Format from, Format to) {
  BandProbe probe;
  const size_t n = BandProbe::PAIRS;
  const int input = picture(from).input_msps(), output = picture(to).msps;
  std::vector<int16_t> dc(2 * n, 1234), iq(2 * n);
  std::mt19937 rng(42);
  for (auto &x : iq) x = int16_t(rng());
  assert(probe.check(from, iq.data()) == from);
  assert(probe.check(from, iq.data()) == from);
  // A synthetic prefix at the other bandwidth with arbitrary symbol offset.
  const int lag = (N * input + output / 2) / output;
  for (size_t i = 0; i + lag < n; ++i)
    if (((i + 57) * output / input) % T < CP)
      std::copy_n(&iq[2 * i], 2, &iq[2 * (i + lag)]);
  assert(probe.check(from, iq.data()) == from);
  assert(probe.check(from, dc.data()) == from);
  assert(probe.check(from, dc.data(), iq.data()) == from);
  assert(probe.check(from, dc.data(), iq.data()) == to);
}

void strips(Format f) {
  const auto &p = picture(f);
  std::vector<uint8_t> cells(p.max_cells - 111, 5);
  std::vector<uint8_t> whole(p.width * p.height * 4), split(whole.size());
  p.decode(cells.data(), cells.size(), whole.data());
  for (int row = 0; row < p.rows(); ++row)
    p.decode_rows(cells.data(), std::min(cells.size(), size_t(row + 1) * p.row_cells),
                  split.data(), row, row + 1, nullptr);
  assert(split == whole);
}

void resample(int input) {
  Resampler a(1e6, 17, input), b(1e6, 17, input);
  constexpr size_t n = 18743;
  std::vector<int16_t> samples(2 * n, 785);
  std::vector<std::complex<float>> whole(a.capacity(n)), split(whole.size());
  size_t count = a.process(samples.data(), n, whole.data()), got = 0;
  for (size_t i = 0; i < n; ++i) got += b.process(&samples[2 * i], 1, split.data() + got);
  assert(count == got && got == (n * 17 + input - 1) / input);
  for (size_t i = 0; i < got; ++i) assert(std::abs(split[i] - whole[i]) <= 1e-6f);
}

int main() {
  statuses();
  bands(Format::Wide90, Format::Narrow60);
  bands(Format::Narrow60, Format::Legacy);
  for (int i = 0; i < 4; ++i) strips(Format(i));
  resample(20);
  resample(40);
}
