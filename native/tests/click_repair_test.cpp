// ClickRepair self-check (ctest -L kp): a synthetic FM carrier with video-like modulation through a plain
// discriminator. Clean: the output is the input, kDelay samples late, bit for bit. With noise near the FM
// threshold: fewer clicks (whole turns of phase) and less error below 3 MHz than without the repair. And any
// chunking gives the same output.
#include <cassert>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>

#include "click_repair.h"

using kp::ClickRepair;
using cf = std::complex<float>;

namespace {
constexpr int kN = 1 << 20;
constexpr double kFs = 20e6;
constexpr float kAmp = 100;

struct Signal {
  std::vector<float> r, q, d;  // the stream, and its discriminator output (MHz)
};

// noise_sd: per component (0: clean)
Signal make(float noise_sd) {
  std::mt19937 rng(1), nrng(2);
  std::normal_distribution<float> nd(0, 1);
  Signal s;
  s.r.resize(kN), s.q.resize(kN), s.d.resize(kN);
  double ph = 0, f = 0;
  cf prev(1, 0);
  for (int i = 0; i < kN; i++) {
    f += 0.1 * (nd(rng) * 4e6 - f);  // low-passed deviation, about +-2 MHz
    ph += 2 * M_PI * f / kFs;
    const cf y = cf(kAmp * std::cos(ph), kAmp * std::sin(ph)) + noise_sd * cf(nd(nrng), nd(nrng));
    s.r[i] = y.real(), s.q[i] = y.imag();
    s.d[i] = static_cast<float>(std::arg(y * std::conj(prev)) * kFs / (2 * M_PI) / 1e6);
    prev = y;
  }
  return s;
}

std::vector<float> repaired(const Signal &s, int chunk, ClickRepair &cr) {
  std::vector<float> out = s.d;
  for (int i = 0; i < kN; i += chunk) {
    const int n = std::min(chunk, kN - i);
    cr.run(out.data() + i, s.r.data() + i, s.q.data() + i, n);
  }
  return out;
}

// The error of d (late by `delay`) against the clean output: its power through a 7-sample mean (about 3 MHz
// at 20 MS/s), and how often that mean says a whole turn (20 MHz x samples) came or went within it.
struct Err {
  double low = 0;
  int clicks = 0;
};
Err error(const std::vector<float> &d, const std::vector<float> &clean, int delay) {
  Err e;
  double sum = 0;
  bool in = false;
  const int from = 8192;  // past the repair's first blocks
  for (int i = from; i < kN; i++) {
    sum += d[i] - clean[i - delay];
    if (i >= from + 7) sum -= d[i - 7] - clean[i - 7 - delay];
    e.low += sum / 7 * sum / 7;
    const bool turn = std::fabs(sum) > 13;
    e.clicks += turn && !in;
    in = turn;
  }
  e.low /= kN - from;
  return e;
}
}  // namespace

int main() {
  const Signal clean = make(0);
  {
    ClickRepair cr(kFs);
    const std::vector<float> out = repaired(clean, 4096, cr);
    for (int i = ClickRepair::kDelay; i < kN; i++) assert(out[i] == clean.d[i - ClickRepair::kDelay]);
    assert(cr.clicks() == 0 && cr.dips() == 0);
  }
  // carrier over noise 5 dB across the whole rate
  const Signal noisy = make(kAmp / std::sqrt(2 * std::pow(10.f, 0.5f)));
  ClickRepair cr(kFs);
  const std::vector<float> out = repaired(noisy, 4096, cr);
  const Err before = error(noisy.d, clean.d, 0), after = error(out, clean.d, ClickRepair::kDelay);
  std::printf("clicks %d -> %d (taken out: %llu, dips %llu), error below 3 MHz %.4f -> %.4f MHz^2\n", before.clicks, after.clicks,
              (unsigned long long)cr.clicks(), (unsigned long long)cr.dips(), before.low, after.low);
  assert(before.clicks > 100);
  assert(after.clicks < before.clicks / 2);
  assert(after.low < 0.95 * before.low);
  for (int chunk : {1, 7, 1000, 65536}) {
    ClickRepair c2(kFs);
    const std::vector<float> o2 = repaired(noisy, chunk, c2);
    for (int i = 0; i < kN; i++) assert(o2[i] == out[i]);
  }
  std::printf("click repair: ok\n");
  return 0;
}
