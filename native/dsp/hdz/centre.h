// Where the transmitter's carrier sits in the samples, read from the band's two edges.
//
// The front end only finds a carrier that is within about -75 .. +120 kHz of where it starts looking (measured on
// recordings, 2026-12-07); further off it locks one or more carriers aside (16.6 kHz apart on Narrow) and reads
// noise (EVM around -8 dB, no link packets). A VTX is off its channel by its crystal and moves with its
// temperature (60 kHz seen between a cooled and an uncooled Race V3), so the place to start is measured: the
// band is a flat block 889 carriers wide, far above the noise, and its middle is the carrier.
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace hdz {

class CentreEstimate {
 public:
  static constexpr int N = 4096;      // bins: 4.9 kHz at 20 MS/s, 9.8 kHz at 40
  static constexpr int BLOCKS = 240;  // 49 ms at 20 MS/s
  // The start is put this far under the reading: the front end's reach is lopsided (more above than below).
  static constexpr double kBiasHz = -20e3;

  // fs: the samples' rate, Hz. band_hz: the band's width (889 carriers of output rate / 1024). blocks: how many
  // to average (fewer for a display's spectrum, db(), than for a reading).
  CentreEstimate(double fs, double band_hz, int blocks = BLOCKS) : fs_(fs), band_(band_hz), need_(blocks), psd_(N, 0.0), win_(N), buf_(N) {
    for (int i = 0; i < N; i++) win_[i] = 0.5f - 0.5f * std::cos(2 * float(M_PI) * i / N);
  }
  bool done() const { return blocks_ >= need_; }
  // int16 I, Q pairs as the adapter sent them. Whole blocks of N are used, the rest of a call is skipped.
  void push(const int16_t *iq, size_t pairs) {
    for (size_t at = 0; at + N <= pairs && !done(); at += N) {
      double mi = 0, mq = 0;
      for (int i = 0; i < N; i++) mi += iq[2 * (at + i)], mq += iq[2 * (at + i) + 1];
      mi /= N, mq /= N;  // the adapter's own offset
      for (int i = 0; i < N; i++)
        buf_[i] = std::complex<float>(float(iq[2 * (at + i)] - mi), float(iq[2 * (at + i) + 1] - mq)) * win_[i];
      fft(buf_);
      for (int i = 0; i < N; i++) psd_[(i + N / 2) % N] += std::norm(buf_[i]);  // bin N/2 = 0 Hz
      blocks_++;
    }
  }
  // The carrier, Hz from the samples' centre; nothing when what is there is not one band of the expected width.
  std::optional<double> carrier_hz() const {
    if (!done()) return std::nullopt;
    const double bin = fs_ / N;
    std::vector<double> p(psd_);
    const int guard = int(60e3 / bin) + 1;  // what is left of the adapter's offset
    for (int i = N / 2 - guard; i <= N / 2 + guard; i++) p[i] = psd_[N / 2 - guard - 1];
    const int half = 20;  // a running mean of 41 bins
    std::vector<double> db(N);
    double sum = 0;
    for (int i = 0; i < N; i++) {
      sum += p[i];
      if (i >= 2 * half + 1) sum -= p[i - 2 * half - 1];
      if (i >= half) db[i - half] = 10 * std::log10(sum / std::min(i + 1, 2 * half + 1) + 1e-9);
    }
    for (int i = N - half; i < N; i++) db[i] = db[N - half - 1];
    std::vector<double> sorted(db);
    std::sort(sorted.begin(), sorted.end());
    const double top = sorted[size_t(N * 0.70)], floor = sorted[size_t(N * 0.05)];
    if (top - floor < 10) return std::nullopt;  // no band over the noise
    const double th = (top + floor) / 2;
    int lo = 0, hi = N - 1;
    while (lo < N && db[lo] <= th) lo++;
    while (hi >= 0 && db[hi] <= th) hi--;
    if (lo >= hi) return std::nullopt;
    const double width = (hi - lo) * bin;
    if (std::fabs(width - band_) > 0.12 * band_) return std::nullopt;  // another signal, or two
    return ((lo + hi) / 2.0 - N / 2) * bin;
  }
  // The spectrum so far for a display: `bins` values across the whole rate, lowest frequency first, dB (int16 units).
  std::vector<float> db(int bins) const {
    std::vector<float> o(bins);
    const int per = N / bins;
    for (int i = 0; i < bins; i++) {
      double s = 0;
      for (int j = 0; j < per; j++) s += psd_[i * per + j];
      o[i] = float(10 * std::log10(s / per / std::max(blocks_, 1) / N + 1e-9));
    }
    return o;
  }
  void reset() {
    std::fill(psd_.begin(), psd_.end(), 0.0);
    blocks_ = 0;
  }

 private:
  static void fft(std::vector<std::complex<float>> &a) {  // radix 2, in place: a few hundred calls per estimate
    const int n = int(a.size());
    for (int i = 1, j = 0; i < n; i++) {
      int bit = n >> 1;
      for (; j & bit; bit >>= 1) j ^= bit;
      j ^= bit;
      if (i < j) std::swap(a[i], a[j]);
    }
    for (int len = 2; len <= n; len <<= 1) {
      const float ang = -2 * float(M_PI) / len;
      const std::complex<float> wl(std::cos(ang), std::sin(ang));
      for (int i = 0; i < n; i += len) {
        std::complex<float> w(1);
        for (int j = 0; j < len / 2; j++) {
          const auto u = a[i + j], v = a[i + j + len / 2] * w;
          a[i + j] = u + v, a[i + j + len / 2] = u - v;
          w *= wl;
        }
      }
    }
  }
  double fs_, band_;
  int need_;
  std::vector<double> psd_;
  std::vector<float> win_;
  std::vector<std::complex<float>> buf_;
  int blocks_ = 0;
};

}  // namespace hdz
