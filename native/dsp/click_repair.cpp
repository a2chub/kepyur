#include "click_repair.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace kp {

ClickRepair::ClickRepair(double fs) : _turn(static_cast<float>(fs / 1e6)) {
  _d.assign(kHist + kDelay, 0.f);
  _bad.assign(kHist + kDelay, 0);
}

void ClickRepair::run(float *d, const float *r, const float *q, int n) {
  if (n <= 0) return;
  const int keep = kHist + kDelay;
  _d.resize(keep + n);
  _bad.resize(keep + n);
  _p.resize(n);
  std::memcpy(_d.data() + keep, d, n * sizeof(float));
  float *p = _p.data();
  for (int j = 0; j < n; j++) p[j] = r[j] * r[j] + q[j] * q[j];
  // the dips, block by block of the envelope's moments (each block by the threshold the blocks before it gave)
  uint8_t *bad = _bad.data() + keep;
  for (int j = 0; j < n;) {
    const int m = std::min(n - j, kBlock - _fill);
    const float thr = _thr;
    bad[j] = std::min(p[j], j ? p[j - 1] : _plast) < thr;
    for (int i = j + 1; i < j + m; i++) bad[i] = std::min(p[i], p[i - 1]) < thr;
    // (four sums side by side: one alone waits for its own last add)
    float a2[4] = {}, a4[4] = {};
    int i = j;
    for (; i + 4 <= j + m; i += 4)
      for (int t = 0; t < 4; t++) a2[t] += p[i + t], a4[t] += p[i + t] * p[i + t];
    for (; i < j + m; i++) a2[0] += p[i], a4[0] += p[i] * p[i];
    const double s2 = static_cast<double>(a2[0]) + a2[1] + a2[2] + a2[3];
    const double s4 = static_cast<double>(a4[0]) + a4[1] + a4[2] + a4[3];
    _s2 += s2, _s4 += s4;
    j += m;
    if ((_fill += m) == kBlock) {
      const double a = _first ? 1.0 : kAlpha;
      _m2 += a * (_s2 / kBlock - _m2);
      _m4 += a * (_s4 / kBlock - _m4);
      _first = false;
      _s2 = _s4 = 0;
      _fill = 0;
      // a constant envelope with Gaussian noise: carrier^2 = 2 M2^2 - M4 (as dsp/combine.h has it)
      const double carrier = std::sqrt(std::max(0.0, 2 * _m2 * _m2 - _m4));
      _thr = static_cast<float>(std::min(kNoise * (_m2 - carrier), static_cast<double>(kDip) * _m2));
    }
  }
  _plast = p[n - 1];
  repair(kHist, kHist + n);
  std::memcpy(d, _d.data() + kHist, n * sizeof(float));
  std::memmove(_d.data(), _d.data() + n, keep * sizeof(float));
  std::memmove(_bad.data(), _bad.data() + n, keep);
}

// The runs that begin in [from, to) of _d: all of each is there, with kBase samples after it.
void ClickRepair::repair(int from, int to) {
  float *d = _d.data();
  const uint8_t *bad = _bad.data();
  int i = from + _next;
  while (i < to) {
    if (_long) {  // the rest of a long dip: left as it is
      while (i < to && bad[i]) i++;
      if (i == to) break;
      _long = false;
    }
    const void *hit = std::memchr(bad + i, 1, to - i);
    if (!hit) {
      i = to;
      break;
    }
    const int s = static_cast<int>(static_cast<const uint8_t *>(hit) - bad);
    int e = s;
    while (e - s < kMaxRun && bad[e + 1]) e++;
    if (e - s >= kMaxRun) {
      _long = true;
      i = e + 1;
      continue;
    }
    const int len = e - s + 1;
    float sum = 0, base = 0;
    for (int k = s; k <= e; k++) sum += d[k];
    for (int k = 1; k <= kBase; k++) base += d[s - k] + d[e + k];
    const float off = sum - len * base / (2 * kBase);
    if (off > _turn / 2) sum -= _turn, _clicks.fetch_add(1, std::memory_order_relaxed);
    else if (off < -_turn / 2) sum += _turn, _clicks.fetch_add(1, std::memory_order_relaxed);
    _dips.fetch_add(1, std::memory_order_relaxed);
    const float v = sum / len;
    for (int k = s; k <= e; k++) d[k] = v;
    i = e + 1;
  }
  _next = i - to;
}

}  // namespace kp
