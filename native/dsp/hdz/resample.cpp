#include "resample.h"

#include <algorithm>
#include <cmath>
#include <complex>

#include "vec.h"

namespace hdz {

static_assert(Resampler::TAPS % 8 == 0);

namespace {

double bessel_i0(double x) {
  double s = 1, t = 1;
  for (int k = 1; k < 40; k++) t *= (x / (2 * k)) * (x / (2 * k)), s += t;
  return s;
}

// (xr, xi)[i] = iq[i] (I, Q pairs) * (cr, ci)[i]: a plain loop, it vectorises
void mix(const int16_t *__restrict iq, const float *__restrict cr, const float *__restrict ci, float *__restrict xr, float *__restrict xi, int n) {
  for (int i = 0; i < n; i++) {
    const float a = iq[2 * i], b = iq[2 * i + 1];
    xr[i] = a * cr[i] - b * ci[i], xi[i] = a * ci[i] + b * cr[i];
  }
}

// the same with (di, dq) taken off the input first
void mix_dc(const int16_t *__restrict iq, const float *__restrict cr, const float *__restrict ci, float *__restrict xr, float *__restrict xi, int n, float di, float dq) {
  for (int i = 0; i < n; i++) {
    const float a = float(iq[2 * i]) - di, b = float(iq[2 * i + 1]) - dq;
    xr[i] = a * cr[i] - b * ci[i], xi[i] = a * ci[i] + b * cr[i];
  }
}

}  // namespace

void ramp(float *__restrict cr, float *__restrict ci, int n, double a, double b) {
  const std::complex<double> w = std::polar(1.0, b), w2 = w * w, w4 = w2 * w2, w8 = w4 * w4, w16 = w8 * w8;
  std::complex<double> r = std::polar(1.0, a);
  for (int l = 0; l < 8; l++, r *= w) cr[l] = float(r.real()), ci[l] = float(r.imag());
  const auto extend = [&](int from, int to, int d, std::complex<double> s) {  // each value: the one d before, times s
    const float sr = float(s.real()), si = float(s.imag());
    for (int i = from; i < to; i++) cr[i] = cr[i - d] * sr - ci[i - d] * si, ci[i] = cr[i - d] * si + ci[i - d] * sr;
  };
  extend(8, 16, 8, w8), extend(16, 32, 16, w16), extend(32, n, 32, w16 * w16);
}

// Kaiser-windowed sinc at UP x 40 MS/s, cutoff 12.9 MHz: at least 46 dB down from 15.25 MHz, which is where
// what would alias onto the occupied band starts (27 - 11.75 MHz, the outermost carrier and the carrier's own
// offset). The passband is flat to 10 MHz and droops to -0.8 dB at 11.5 MHz and -1.3 dB at the outermost carrier:
// the equalizer takes that out with the channel (signal and noise droop alike), and it buys 24 taps for 40.
// (32 taps at 13.15 MHz, beta 5.1 gave 55 dB and -0.5 dB: a third more work in the two fullest threads of a Quest
// with two antennas, for 9 dB on what is noise unless another transmitter sits 15 to 20 MHz away.)
Resampler::Resampler(double offset_hz, int output_msps, int input_msps)
    : up_(output_msps == 17 ? 17 : 27), down_(input_msps == 20 ? 20 : 40),
      h_(size_t(up_) * TAPS), re_(TAPS - 1 + BLOCK), im_(TAPS - 1 + BLOCK), osc_r_(BLOCK), osc_i_(BLOCK), cycles_per_sample_(-offset_hz / (1e6 * down_)) {
  const int len = up_ * TAPS;
  const double fs = (1e6 * down_) * up_, fc = (up_ == 17 ? 8.12e6 : 12.9e6) / fs, beta = 4.0, mid = (len - 1) / 2.0;
  std::vector<double> p(len);
  double sum = 0;
  for (int j = 0; j < len; j++) {
    const double t = j - mid, r = t / mid;
    p[j] = (t == 0 ? 2 * fc : std::sin(2 * M_PI * fc * t) / (M_PI * t)) * bessel_i0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / bessel_i0(beta);
    sum += p[j];
  }
  // branch ph, tap k = prototype[ph + up_ * k]; stored so tap k multiplies the input k samples before the newest,
  // reversed to line up with the delay line's oldest-first order; gain up_ / 32768 (zero stuffing, int16 scale)
  for (int ph = 0; ph < up_; ph++)
    for (int k = 0; k < TAPS; k++) h_[size_t(ph) * TAPS + (TAPS - 1 - k)] = float(p[ph + up_ * k] * up_ / sum / 32768);
}

size_t Resampler::process(const int16_t *iq, size_t pairs, std::complex<float> *out) {
  // Constant divisors in the per-output loop.
  return up_ == 17 ? process_at<17>(iq, pairs, out) : process_at<27>(iq, pairs, out);
}

template <int Rate>
size_t Resampler::process_at(const int16_t *iq, size_t pairs, std::complex<float> *out) {
  size_t n_out = 0;
  while (pairs) {
    // mix up to the next multiple of BLOCK (absolute), so any chunking of the input gives the same numbers
    const size_t at = n_ % BLOCK, m = std::min({pairs, size_t(BLOCK - at), size_t(TAPS - 1 + BLOCK - fill_)});
    if (at == 0)  // the oscillator for the next BLOCK inputs, from the exact phase: it does not drift
      ramp(osc_r_.data(), osc_i_.data(), BLOCK, 2 * M_PI * std::fmod(cycles_per_sample_ * double(n_), 1.0), 2 * M_PI * cycles_per_sample_);
    if (dc_) {
      if (at == 0 && n_) {  // a whole BLOCK has been summed
        const int k = std::min(++dc_blocks_, 64);
        mean_i_ += (double(sum_i_) / BLOCK - mean_i_) / k, mean_q_ += (double(sum_q_) / BLOCK - mean_q_) / k;
        sum_i_ = sum_q_ = 0, dc_blocks_ = k;
      }
      int32_t a = 0, b = 0;  // I + Q and I - Q over the flat I, Q, I, Q (as a loop over pairs it does not vectorise)
      for (int k = 0; k < 2 * int(m); k++) a += iq[k], b += k & 1 ? -iq[k] : iq[k];
      sum_i_ += (a + b) / 2, sum_q_ += (a - b) / 2;
      mix_dc(iq, &osc_r_[at], &osc_i_[at], &re_[fill_], &im_[fill_], int(m), float(mean_i_), float(mean_q_));
    } else {
      mix(iq, &osc_r_[at], &osc_i_[at], &re_[fill_], &im_[fill_], int(m));
    }
    fill_ += int(m), n_ += m, iq += 2 * m, pairs -= m;
    // every output whose newest input has arrived: TAPS inputs ending there, through its polyphase branch
    for (; t_ / Rate < fill_; t_ += down_) {
      const int b = int(t_ / Rate), ph = int(t_ % Rate);
      const float *h = &h_[size_t(ph) * TAPS], *xr = &re_[b - (TAPS - 1)], *xi = &im_[b - (TAPS - 1)];
      // four taps at a time (vec.h: as a plain loop of 32, Clang leaves it scalar), into two sums each so the
      // additions do not wait on one another
      f4 re = {}, im = {}, re2 = {}, im2 = {};
      for (int k = 0; k < TAPS; k += 8) {
        const f4 hk = load4(h + k), hk2 = load4(h + k + 4);
        re += hk * load4(xr + k), im += hk * load4(xi + k);
        re2 += hk2 * load4(xr + k + 4), im2 += hk2 * load4(xi + k + 4);
      }
      out[n_out++] = {sum4(re + re2), sum4(im + im2)};
    }
    if (fill_ == TAPS - 1 + BLOCK) {  // keep the last TAPS - 1 as history
      std::copy(re_.end() - (TAPS - 1), re_.end(), re_.begin());
      std::copy(im_.end() - (TAPS - 1), im_.end(), im_.begin());
      t_ -= int64_t(Rate) * (fill_ - (TAPS - 1));
      fill_ = TAPS - 1;
    }
  }
  return n_out;
}

void AntennaPrep::process(int16_t *b, size_t pairs) {
  // a delay line of skew_ pairs: what was held comes out first, the chunk's last pairs are held
  int16_t tail[2 * SKEW];
  if (pairs >= skew_) {
    std::copy(b + 2 * (pairs - skew_), b + 2 * pairs, tail);
    std::copy_backward(b, b + 2 * (pairs - skew_), b + 2 * pairs);
    std::copy(held_, held_ + 2 * skew_, b);
    std::copy(tail, tail + 2 * skew_, held_);
  } else {
    std::copy(b, b + 2 * pairs, tail);
    std::copy(held_, held_ + 2 * pairs, b);
    std::copy(held_ + 2 * pairs, held_ + 2 * skew_, held_);
    std::copy(tail, tail + 2 * pairs, held_ + 2 * (skew_ - pairs));
  }
}

}  // namespace hdz
