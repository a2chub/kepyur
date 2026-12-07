#include "frontend.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>

#include "fft.h"
#include "hdz.h"
#include "tables.h"

namespace hdz {

namespace {

using cf = std::complex<float>;
constexpr int ACQ_SYMS = 200;             // symbols cp_start averages (ofdm.symbols)
constexpr int SEARCH_SYMS = 64;           // symbols whose power lines the band up with the mask
constexpr int HOLD = 512;                 // symbols (20 ms) without pilot coherence before the lock is given up
constexpr int LONG_EVERY = 7;             // frames are FRAME symbols apart and every 7th FRAME + 1 (60.00 Hz)
constexpr int CYCLE = LONG_EVERY * FRAME + 1;      // symbols in 7 frames
constexpr unsigned ANY_CYCLE = (1u << LONG_EVERY) - 1;  // FrontEnd::cycle_ with nothing known
constexpr int FLY_MAX = 30;               // frames (0.5 s) started on schedule without their header being seen
constexpr int GAIN_EVERY = 4;             // symbols equalized by one working-out of the channel's gains (a pilot cycle)
// A symbol is a picture symbol (16QAM: a quarter of its cells on the inner points) or not (the header's and the
// markers' between the picture's, QPSK-like: none there). Noise moves cells of both kinds over the line between
// inner and outer: MEASURED on r1-g12 with noise added, 16 down to 8 dB (inner share, median): the picture
// symbols' 0.258 clean, 0.288 at 12 dB, 0.327 at 8 dB, the others' 0.003, 0.054, 0.141, so they rise twice as
// fast. The line between the two is put halfway, by the picture symbols' share a: (a + 2 (a - INNER_CLEAN)) / 2.
// a is the median of the last INNER_WIN symbols' shares, whatever they were taken for (the header's 17 are never
// half of them), worked out every INNER_EVERY symbols. (A mean of the symbols taken for picture, left high by a
// fade, took every symbol after it for a header's and never came down; a mean of all of them is pulled down by
// the header itself.) Fixed at 0.1 the line took the header for picture from 14 dB down, so no frame began though
// the lock held to 6 dB, and from 10 dB a marker for a picture symbol, which shifts the rest of the frame.
constexpr float INNER_CLEAN = 0.258f, INNER_MIN = 0.1f, INNER_MAX = 0.3f;
// ... and a symbol of noise alone has 0.43 of its cells there (samples that were zeros: all of them), a picture
// symbol at 5 dB, where the lock goes, 0.37 (MEASURED: one in a hundred over 0.416). Rows whose symbols are mostly
// that are not given out: the picture before stays in their place.
constexpr float INNER_NOISE = 0.42f;
constexpr int INNER_EVERY = 8;
constexpr float BAD_SYM = 0.016f;         // constellation error (-18 dB) of a symbol that is noise: -16 dB, a good one -23
constexpr double KP = 0.1, KI = 0.0025, KF = 0.02;  // timing (proportional, integral) and carrier loop gains

constexpr int carrier(int j) { return j - 513; }  // ofdm.K
constexpr int bin(int k) { return k + 513; }
constexpr int B0 = bin(-444);  // the band's first bin
static_assert(bin(444) + 1 - B0 == EqIn::NB);

// Carrier sets of ofdm.py, as bin lists / masks in ofdm.K order.
struct Layout {
  int pil[24];
  int comb[112];   // ofdm.COMB: K = 4 mod 8, |K| <= 444, ascending
  uint8_t data[N], scale[N], all_data[N], band[N];
  float scale_f[N], all_data_f[N];  // the same as 0 / 1 multipliers (the per-symbol loops vectorise)
  int occupied[N], n_occupied = 0, hole[16], n_hole = 0, n_scale = 0, n_all_data = 0;
  uint8_t gx[4][N];    // per pilot phase: the XOR pattern as stream bits (thumb.stream_bits)
  uint16_t cell[4][N]; // per pilot phase: the carriers with a data cell, from the highest down
  int n_cell[4] = {};
  Layout() {
    for (int i = 0; i < 24; i++) pil[i] = bin(PILOTS[i]);
    int n = 0;
    for (int j = 0; j < N; j++) {
      const int k = carrier(j);
      const bool is_pil = std::find(PILOTS.begin(), PILOTS.end(), k) != PILOTS.end();
      band[j] = std::abs(k) <= 444;
      if (band[j] && ((k % 8) + 8) % 8 == 4) comb[n++] = j;
      data[j] = band[j] && std::abs(k) >= 12 && !is_pil;          // ofdm.DATA
      scale[j] = data[j] && ((k % 8) + 8) % 8 != 4;                // equalize's scale set
      all_data[j] = DATA_CELL[0][j] & DATA_CELL[1][j] & DATA_CELL[2][j] & DATA_CELL[3][j];
      if (band[j] && !(k >= -8 && k <= 3)) occupied[n_occupied++] = k;
      n_scale += scale[j], n_all_data += all_data[j];
      scale_f[j] = scale[j], all_data_f[j] = all_data[j];
      if (k >= -8 && k <= 3 && k != 0) hole[n_hole++] = k;
    }
    for (int ph = 0; ph < 4; ph++)
      for (int j = N - 1; j >= 0; j--) {
        const int fi = XOR_PATTERN[ph][j] >> 2, fq = XOR_PATTERN[ph][j] & 3;  // 16QAM point: level index of I and of Q
        gx[ph][j] = uint8_t((fi >= 2) | (fq >= 2) << 1 | (fi == 0 || fi == 3) << 2 | (fq == 0 || fq == 3) << 3);
        if (DATA_CELL[ph][j] && band[j]) cell[ph][n_cell[ph]++] = uint16_t(j);
      }
  }
};
const Layout LAY;

double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

double wrap(double a) { return a - 2 * M_PI * std::floor((a + M_PI) / (2 * M_PI)); }

// atan2 within 1e-6 rad, an angle wrapped to +-pi, and sin / cos (for angles within +-pi) within 1e-7: polynomials
// without branches, so loops over them vectorise
inline float atan2_fast(float y, float x) {
  const float ax = std::abs(x), ay = std::abs(y), t = std::min(ax, ay) / (std::max(ax, ay) + 1e-30f), u = t * t;
  float r = t * (0.999999328f + u * (-0.333263745f + u * (0.198798722f + u * (-0.134804056f + u * (0.0837415565f + u * (-0.0368986292f + u * 0.00782548295f))))));
  r = ay > ax ? float(M_PI / 2) - r : r;
  r = x < 0 ? float(M_PI) - r : r;
  return std::copysign(r, y);
}
inline float wrap_fast(float a) { return a - float(2 * M_PI) * float(int(a * float(1 / (2 * M_PI)) + (a < 0 ? -0.5f : 0.5f))); }
inline void sincos_fast(float a, float &sn, float &cs) {  // through the half angle, where short polynomials do
  const float h = a / 2, u = h * h;
  const float sh = h * (0.999999996f + u * (-0.16666658f + u * (0.00833305062f + u * (-0.000198090464f + u * 2.60516628e-06f))));
  const float ch = 0.999999953f + u * (-0.499999051f + u * (0.0416635789f + u * (-0.00138536669f + u * 2.31531742e-05f)));
  sn = 2 * sh * ch, cs = 1 - 2 * sh * sh;
}

// (yr, yi)[i] = x[i] (re, im pairs) * (cr, ci)[i]
void turn(const float *__restrict x, const float *__restrict cr, const float *__restrict ci, float *__restrict yr, float *__restrict yi, int n) {
  for (int i = 0; i < n; i++) yr[i] = x[2 * i] * cr[i] - x[2 * i + 1] * ci[i], yi[i] = x[2 * i] * ci[i] + x[2 * i + 1] * cr[i];
}

// y[i] (re, im pairs) = (xr, xi)[i] * (cr, ci)[i]
void turn_to(const float *__restrict xr, const float *__restrict xi, const float *__restrict cr, const float *__restrict ci, float *__restrict y, int n) {
  for (int i = 0; i < n; i++) y[2 * i] = xr[i] * cr[i] - xi[i] * ci[i], y[2 * i + 1] = xr[i] * ci[i] + xi[i] * cr[i];
}

// (fr, fi)[i] += x[i] * conj(y[i]) over re, im pairs; returns the sum of |x[i]|^2
float corr_add(const float *__restrict x, const float *__restrict y, float *__restrict fr, float *__restrict fi, int n) {
  float pw = 0;
  for (int i = 0; i < n; i++) {
    const float xr = x[2 * i], xi = x[2 * i + 1], yr = y[2 * i], yi = y[2 * i + 1];
    fr[i] += xr * yr + xi * yi, fi[i] += xi * yr - xr * yi, pw += xr * xr + xi * xi;
  }
  return pw;
}

// One antenna's channel as the equalizer's gain, from its scattered-pilot sums over the channel window. Per comb
// carrier: amp (113, the last repeated) and the rotation (ur, ui); per carrier of the band (8 per comb gap, 896):
// g = exp(-i rot) / amplitude, and with a2 the amplitude squared.
void channel_gain(const float *h2r, const float *h2i, const float *cnt, float *amp, float *ur, float *ui, float *g_re, float *g_im, float *a2) {
  // channel per comb carrier from the scattered pilots (z^2: their sign is unknown), interpolated over carriers:
  // amplitude sqrt |h2| and rotation exp(i a / 2), a = arg h2 unwrapped over the carriers (np.unwrap), without
  // atan2: the rotation is a square root of h2 / |h2|, and unwrapping keeps neighbouring angles within pi, so
  // neighbouring rotations within pi / 2 of each other: of the two roots, the one nearer the last
  // (everything per comb carrier is a plain float loop over all 112, so it vectorises)
  for (int n = 0; n < 112; n++) {
    const float hr = cnt[n] > 0 ? h2r[n] / cnt[n] : 1.0f, hi = cnt[n] > 0 ? h2i[n] / cnt[n] : 0.0f;
    const float m = std::sqrt(hr * hr + hi * hi), c = m > 0 ? hr / m : 1.0f;
    amp[n] = std::sqrt(m);
    ur[n] = std::sqrt(std::max(0.0f, (1 + c) / 2)), ui[n] = std::copysign(std::sqrt(std::max(0.0f, (1 - c) / 2)), hi);  // the half angle
  }
  amp[112] = amp[111];
  {
    float pr = ur[0], pi = ui[0], sign = 1;  // a root on the far side of the last one (as that was found) flips this and the rest
    for (int n = 1; n < 112; n++) {
      const float d = ur[n] * pr + ui[n] * pi;
      pr = ur[n], pi = ui[n];
      sign = d < 0 ? -sign : sign;
      ur[n] *= sign, ui[n] *= sign;
    }
  }
  // linear in between comb carriers (np.interp), amplitude and angle: carrier i of a gap of 8 is multiplied by
  // exp(-i rot) x step^i / amplitude
  // step = exp(-i (rot[n + 1] - rot[n]) / 8): the 8th root of the turn to the next comb carrier (within pi / 2, so
  // three half angles)
  float sr[112], si[112];
  for (int n = 0; n < 111; n++) sr[n] = ur[n + 1] * ur[n] + ui[n + 1] * ui[n], si[n] = ui[n + 1] * ur[n] - ur[n + 1] * ui[n];
  sr[111] = 1, si[111] = 0;
  for (int k = 0; k < 3; k++)
    for (int n = 0; n < 112; n++) {
      const float c = sr[n];
      sr[n] = std::sqrt(std::max(0.0f, (1 + c) / 2)), si[n] = std::copysign(std::sqrt(std::max(0.0f, (1 - c) / 2)), si[n]);
    }
  // the gains of carriers 0-3 and 4-7 of every gap (the second four are the first times step^4), four at a time
  // over the gaps, then laid out along the band
  float lo_r[448], lo_i[448], hi_r[448], hi_i[448];
  for (int n = 0; n < 112; n++) {
    const float da = (amp[n + 1] - amp[n]) / 8, s1r = sr[n], s1i = -si[n];
    const float s2r = s1r * s1r - s1i * s1i, s2i = 2 * s1r * s1i, s4r = s2r * s2r - s2i * s2i, s4i = 2 * s2r * s2i;
    float pr = ur[n], pi = -ui[n];
    for (int i = 0; i < 4; i++) {
      const float qr = pr * s4r - pi * s4i, qi = pr * s4i + pi * s4r;
      const float inv = 1.0f / (amp[n] + da * float(i) + 1e-30f), inv4 = 1.0f / (amp[n] + da * float(i + 4) + 1e-30f);
      lo_r[4 * n + i] = pr * inv, lo_i[4 * n + i] = pi * inv, hi_r[4 * n + i] = qr * inv4, hi_i[4 * n + i] = qi * inv4;
      const float t = pr * s1r - pi * s1i;
      pi = pr * s1i + pi * s1r, pr = t;
    }
  }
  for (int n = 0; n < 112; n++) {
    std::memcpy(&g_re[8 * n], &lo_r[4 * n], 4 * sizeof(float)), std::memcpy(&g_re[8 * n + 4], &hi_r[4 * n], 4 * sizeof(float));
    std::memcpy(&g_im[8 * n], &lo_i[4 * n], 4 * sizeof(float)), std::memcpy(&g_im[8 * n + 4], &hi_i[4 * n], 4 * sizeof(float));
  }
  if (a2)
    for (int n = 0; n < 112; n++) {
      const float da = (amp[n + 1] - amp[n]) / 8;
      for (int i = 0; i < 8; i++) a2[8 * n + i] = (amp[n] + da * float(i)) * (amp[n] + da * float(i));
    }
}

}  // namespace

FrontEnd::FrontEnd(double offset_hz, int avg_cycles, int antennas, Format format, int input_msps)
    : layout_(picture(format)),
      fs_(layout_.msps * 1e6),
      spacing_(fs_ / N),
      offset_hz_(offset_hz),
      avg_(4 * std::max(1, avg_cycles)),
      ants_(antennas == 2 ? 2 : 1),
      look_(avg_ / 2 - 1),
      rs_(offset_hz, layout_.msps, input_msps),
      rs_b_(offset_hz, layout_.msps, input_msps),
      rs_out_(rs_.capacity(4096)),
      rs_out_b_(ants_ == 2 ? rs_out_.size() : 0),
      // (the second antenna's buffers are empty with one antenna, and the first's are allocated in the order they
      // always were: the 4 kB buffers' places against each other show in the speed of the loops over them)
      ring_{std::vector<cf>(RING), std::vector<cf>(ants_ == 2 ? RING : 0)},
      pref_{std::vector<cf>(24), std::vector<cf>(ants_ == 2 ? 24 : 0)},
      own_(look_ + 1),
      sq_{std::vector<cf>(size_t(avg_) * 28), std::vector<cf>(ants_ == 2 ? size_t(avg_) * 28 : 0)},
      win_ph_(avg_),
      h2_sum_{std::vector<std::complex<double>>(112), std::vector<std::complex<double>>(ants_ == 2 ? 112 : 0)},
      h2_cnt_(112),
      fft_buf_(N),
      eq_(N),
      fr_(N),
      fi_(N),
      tr_{std::vector<float>(N), std::vector<float>(ants_ == 2 ? N : 0)},
      ti_{std::vector<float>(N), std::vector<float>(ants_ == 2 ? N : 0)},
      cr_(N),
      ci_(N),
      pow_bins_(N),
      seen_(look_ + 1, Seen{nullptr, 0}),
      cells_(layout_.max_cells) {
  // (push only: push_resampled's caller has its own resamplers)
  rs_.remove_dc();
  if (ants_ == 2) rs_b_.remove_dc();
}

void FrontEnd::push(const int16_t *iq, size_t pairs, const FrameFn &on_frame, const int16_t *iq_b) {
  assert((iq_b != nullptr) == (ants_ == 2));
  while (pairs) {
    const size_t n = std::min<size_t>(pairs, 4096);
    const double t0 = now();
    const size_t got = rs_.process(iq, n, rs_out_.data());
    if (iq_b) rs_b_.process(iq_b, n, rs_out_b_.data()), iq_b += 2 * n;  // the same count: the same state and input length
    prof_.resample += now() - t0;
    iq += 2 * n, pairs -= n;
    push_resampled(rs_out_.data(), got, on_frame, iq_b ? rs_out_b_.data() : nullptr);
  }
}

void FrontEnd::push_resampled(const cf *y, size_t n, const FrameFn &on_frame, const cf *y_b) {
  assert((y_b != nullptr) == (ants_ == 2));
  while (n) {  // in pieces push's size, so the ring never laps what run() still needs
    const size_t m = std::min<size_t>(n, 4096 * Resampler::UP / Resampler::DOWN + 2);
    // (two straight copies: sample by sample with the index masked this was a fifth of the two-antenna front end)
    const size_t at = ny_ & (RING - 1), first = std::min<size_t>(m, RING - at);
    std::memcpy(static_cast<void *>(&ring_[0][at]), y, first * sizeof(cf));
    std::memcpy(static_cast<void *>(ring_[0].data()), y + first, (m - first) * sizeof(cf));
    if (y_b) {
      std::memcpy(static_cast<void *>(&ring_[1][at]), y_b, first * sizeof(cf));
      std::memcpy(static_cast<void *>(ring_[1].data()), y_b + first, (m - first) * sizeof(cf));
      y_b += m;
    }
    ny_ += m, y += m, n -= m;
    run(on_frame);
  }
}

void FrontEnd::push_sync(const cf *y, size_t n, std::vector<EqIn> &out, const cf *y_b) {
  static const FrameFn none = [](const uint8_t *, size_t, int, int) {};
  eq_out_ = &out;
  push_resampled(y, n, none, y_b);
  eq_out_ = nullptr;
}

void FrontEnd::run(const FrameFn &on_frame) {
  for (;;) {
    if (!locked_ && !acquire()) return;
    if (locked_) {
      track(on_frame);
      if (locked_) return;  // waiting for samples
    }
  }
}

// ofdm.cp_start: where in a symbol period the cyclic prefix starts, from `syms` symbols of samples at `a` on
// (every sample against the one N later, summed per place in the period; the prefix is the 32 places that agree).
// False when there is no such place. best_w's angle is the carrier's offset within a carrier spacing.
bool FrontEnd::cp_start(uint64_t a, int syms, int &best_i, std::complex<double> &best_w) const {
  // sample by sample in double this was one block's work 20 times over for a re-lock (a fade asks for many in a
  // row and the Quest's front end then fell behind): float sums over the ring's straight runs, symbol by symbol
  float fr[T] = {}, fi[T] = {};
  double power = 0;  // of the same symbols
  // (two antennas: one sum. Each antenna's products turn by the carrier offset alone, whatever its channel.)
  for (int x = 0; x < ants_; x++)
    for (int s = 0; s < syms; s++)
      for (int n = 0; n < T;) {
        const uint64_t i = (a + uint64_t(s) * T + n) & (RING - 1), j = (i + N) & (RING - 1);
        const int len = int(std::min<uint64_t>(T - n, RING - std::max(i, j)));
        power += corr_add(reinterpret_cast<const float *>(&ring_[x][i]), reinterpret_cast<const float *>(&ring_[x][j]), fr + n, fi + n, len);
        n += len;
      }
  power /= double(syms) * T;
  std::complex<double> f[T];
  for (int n = 0; n < T; n++) f[n] = {fr[n], fi[n]};
  std::complex<double> w = 0;
  best_w = 0, best_i = 0;
  for (int m = 0; m < CP; m++) w += f[m];
  for (int i = 0; i < T; i++) {
    if (std::abs(w) > std::abs(best_w)) best_w = w, best_i = i;
    w += f[(i + CP) % T] - f[i];
  }
  return std::abs(best_w) >= 0.5 * (CP * syms * power + 1e-30);
}

// cp_start over 200 symbols, then ofdm.symbols' whole-carrier search. True when locked.
bool FrontEnd::acquire() {
  const uint64_t need = uint64_t(ACQ_SYMS) * T + N + CP;
  if (ny_ > RING / 2 && acq_from_ < ny_ - RING / 2) acq_from_ = ny_ - RING / 2;  // stale: start from recent samples
  if (ny_ < acq_from_ + need) return false;
  const uint64_t a = acq_from_;
  std::complex<double> best_w;
  int best_i;
  if (!cp_start(a, ACQ_SYMS, best_i, best_w)) {  // no cyclic prefix: not an HDZero signal (at this offset)
    acq_from_ += uint64_t(ACQ_SYMS / 2) * T;
    return false;
  }
  const double fine = -std::arg(best_w) / (2 * M_PI) * fs_ / N;
  // power per FFT bin over SEARCH_SYMS symbols, then the whole-carrier shift that lines the occupied band and the
  // empty centre carriers up with the mask
  std::vector<double> &p = pow_bins_;
  std::fill(p.begin(), p.end(), 0.0);
  const double cfo_before = cfo_;
  cfo_ = fine, nco_at_ = double(a), nco_phase_ = 0;  // fft_symbol takes `fine` out as it does the carrier when tracking
  for (int s = 0; s < SEARCH_SYMS; s++) {
    fft_symbol(double(a + best_i + uint64_t(s) * T));
    for (int x = 0; x < ants_; x++)
      for (int n = 0; n < N; n++) p[n] += tr_[x][n] * tr_[x][n] + ti_[x][n] * ti_[x][n];
  }
  cfo_ = cfo_before;  // (a failed search leaves the status as it was)
  int best_d = 0;
  double best_score = -1e300, occ = 0, hole = 0;
  for (int d = -6; d <= 6; d++) {
    double o = 0, h = 0;
    for (int i = 0; i < LAY.n_occupied; i++) o += p[(LAY.occupied[i] + 1 + d) & (N - 1)];
    for (int i = 0; i < LAY.n_hole; i++) h += p[(LAY.hole[i] + 1 + d) & (N - 1)];
    o /= LAY.n_occupied, h /= LAY.n_hole;
    if (o - h > best_score) best_score = o - h, best_d = d, occ = o, hole = h;
  }
  if (!(hole < 0.25 * occ)) {  // no empty centre where the mask puts it: wrong offset, or not HDZero
    acq_from_ += uint64_t(ACQ_SYMS / 2) * T;
    return false;
  }
  locked_ = true;
  cfo_ = fine + best_d * spacing_;
  sym_t_ = double(a + best_i);
  drift_ = 0;
  nco_at_ = double(a), nco_phase_ = 0;
  have_ref_ = false;
  std::fill(ph_votes_, ph_votes_ + 4, 0.0f);
  bad_ = 0;
  sym_in_ = last_frame_sym_ = 0;
  seen_frames_ = frames_;
  for (int x = 0; x < ants_; x++) std::fill(h2_sum_[x].begin(), h2_sum_[x].end(), 0.0);
  std::fill(h2_cnt_.begin(), h2_cnt_.end(), 0);
  noise_[0] = noise_[1] = -1;  // none yet
  eq_event(EqIn::Lock);
  return true;
}

void FrontEnd::eq_event(EqIn::Kind k) {
  if (eq_out_) eq_out_->emplace_back().kind = k;
  else eq_apply(k);
}

void FrontEnd::eq_apply(EqIn::Kind k) {
  if (k == EqIn::Unlock && in_frame_) dropped_++;
  in_frame_ = false, special_run_ = 0;
  have_start_ = have_odd_ = false, cycle_ = ANY_CYCLE, fly_ = 0;
  inner_mid_ = INNER_CLEAN, std::fill(std::begin(inner_), std::end(inner_), INNER_CLEAN);
  for (Seen &s : seen_) s.in = nullptr;
  gain_ok_ = false;
  dl_.reset();
  if (k == EqIn::Lock) signal_[0] = signal_[1] = 0;
}

void FrontEnd::unlock() {
  eq_event(EqIn::Unlock);
  locked_ = false;
  acq_from_ = uint64_t(std::max(0.0, sym_t_));
}

// The symbol whose cyclic prefix starts at `start`, carrier removed, to (tr_, ti_) of each antenna: natural FFT
// order, before the window's phase ramp, whose slope per carrier is returned.
double FrontEnd::fft_symbol(double start) {
  const double w = start + CP - BACK;
  const uint64_t i = uint64_t(std::floor(w));
  const double frac = w - double(i);
  nco_phase_ = wrap(nco_phase_ + 2 * M_PI * cfo_ * (double(i) - nco_at_) / fs_);
  nco_at_ = double(i);
  const uint64_t at0 = i & (RING - 1);
  ramp(cr_.data(), ci_.data(), N, -nco_phase_, -2 * M_PI * cfo_ / fs_);
  for (int a = 0; a < ants_; a++) {
    const std::vector<cf> &ring = ring_[a];
    const cf *x = &ring[at0];
    if (at0 + N > RING) {  // the ring wraps inside the symbol
      std::copy(&ring[at0], ring.data() + RING, fft_buf_.data());
      std::copy(ring.data(), ring.data() + (at0 + N - RING), fft_buf_.data() + (RING - at0));
      x = fft_buf_.data();
    }
    turn(reinterpret_cast<const float *>(x), cr_.data(), ci_.data(), fr_.data(), fi_.data(), N);
    fft1024(fr_.data(), fi_.data(), tr_[a].data(), ti_[a].data());
  }
  return 2 * M_PI * (frac - BACK) / N;  // the window is `frac - BACK` samples off the prefix's end
}

void FrontEnd::track(const FrameFn &on_frame) {
  while (locked_) {
    const double w = sym_t_ + CP - BACK;
    if (double(ny_) < w + N + 1) return;
    const double t0 = now();
    cf *const sq[2] = {&sq_[0][size_t(sym_in_ % avg_) * 28], ants_ == 2 ? &sq_[1][size_t(sym_in_ % avg_) * 28] : nullptr};
    if (sym_in_ >= uint64_t(avg_)) {  // the symbol leaving the window takes its pilots with it
      const int ph = win_ph_[sym_in_ % avg_];
      for (int x = 0; x < ants_; x++)
        for (int n = ph; n < 112; n += 4) h2_sum_[x][n] -= std::complex<double>(sq[x][n / 4]);
      for (int n = ph; n < 112; n += 4) h2_cnt_[n]--;
    }
    // bin j (carrier j - 513) is the FFT's (j + 512) mod N times exp(i wph (j - 512)), the window's ramp
    const double wph = fft_symbol(sym_t_);

    // common phase and timing slope from the continual pilots, against their running reference: the angle of
    // each pilot over its reference with the window's ramp added, a first slope from the steps between
    // neighbours, then a line through what is left (float and no libm: the loops vectorise)
    // (two antennas: each pilot over its own antenna's reference, the two added. Phase and timing are the same for
    // both, so the fit holds while one of them is in a fade.)
    float mg[24], phi[24];
    if (!have_ref_) {
      for (int x = 0; x < ants_; x++)
        for (int i = 0; i < 24; i++) {
          const int j = LAY.pil[i], f = (j + N / 2) & (N - 1);
          pref_[x][i] = cf(tr_[x][f], ti_[x][f]) * std::polar(1.0f, float(wph * (j - N / 2)));
        }
      have_ref_ = true;
    }
    for (int i = 0; i < 24; i++) {
      const int j = LAY.pil[i], f = (j + N / 2) & (N - 1);
      const float pr = pref_[0][i].real(), pi = pref_[0][i].imag();
      float zr = tr_[0][f] * pr + ti_[0][f] * pi, zi = ti_[0][f] * pr - tr_[0][f] * pi, pp = pr * pr + pi * pi;
      if (ants_ == 2) {
        const float qr = pref_[1][i].real(), qi = pref_[1][i].imag();
        zr += tr_[1][f] * qr + ti_[1][f] * qi, zi += ti_[1][f] * qr - tr_[1][f] * qi, pp += qr * qr + qi * qi;
      }
      mg[i] = std::sqrt(zr * zr + zi * zi) / (pp + 1e-30f);
      phi[i] = atan2_fast(zi, zr) + float(wph) * float(j - N / 2);
    }
    float num = 0;
    for (int i = 0; i < 23; i++) num += wrap_fast(phi[i + 1] - phi[i]);
    const float g0 = num / float(PILOTS[23] - PILOTS[0]);
    float sre = 0, sim = 0, mag = 0;
    for (int i = 0; i < 24; i++) {
      float sn, cs;
      phi[i] = wrap_fast(phi[i] - g0 * float(PILOTS[i]));
      sincos_fast(phi[i], sn, cs);
      sre += mg[i] * cs, sim += mg[i] * sn, mag += mg[i];
    }
    const float c0 = atan2_fast(sim, sre), coherence = std::sqrt(sre * sre + sim * sim) / (mag + 1e-30f);
    float sk = 0, sa = 0, skk = 0, ska = 0;
    for (int i = 0; i < 24; i++) {
      const float k = PILOTS[i], an = wrap_fast(phi[i] - c0);
      sk += k, sa += an, skk += k * k, ska += k * an;
    }
    const float g1 = (24 * ska - sk * sa) / (24 * skk - sk * sk), c1 = (sa - g1 * sk) / 24;
    const double c = double(c0) + c1, g = double(g0) + g1;
    // The pilots lose coherence with their running reference in two ways. In flight the channel changes faster than
    // the reference follows, or fades (3 to 4 times a second on a Quest; unlocking there cost the frame, 200 symbols
    // of re-lock and the next frame): the symbols still sit where the window is, so the loops hold and the symbols
    // go on to the equalizer. Or samples went missing and the window is off the symbols: lock again at once. The
    // cyclic prefix tells which, whatever the channel: after 8 such symbols, and every 64 while it cannot (no
    // signal), where it puts the symbols' start. HOLD symbols without an answer is a lost signal.
    const bool good = coherence >= 0.5f, was_good = bad_ == 0;
    bad_ = good ? 0 : bad_ + 1;
    if (bad_ >= 8 && bad_ % 64 == 8) {
      std::complex<double> cw;
      int at;
      if (cp_start(uint64_t(sym_t_) - 8 * T, 8, at, cw)) {
        if (std::min(at, T - at) > 8) {  // the symbols start somewhere else
          unlock();
          return;
        }
        have_ref_ = false;  // in place: the next symbol's pilots are the reference (bad_ stays: no carrier step from it)
      }
    }
    if (bad_ >= HOLD) {
      unlock();
      return;
    }
    // the band, with the ramp and exp(-i (c + g K)) in one turn: exp(i (A + B j)). Straight into the equalizer's
    // EqIn. Index each band relative to its first FFT bin.
    EqIn &in = eq_out_ ? eq_out_->emplace_back() : own_[sym_in_ % own_.size()];
    in.kind = EqIn::Symbol, in.sym = sym_in_, in.ants = uint8_t(ants_);
    cf *const e = in.band;
    cf *const ex[2] = {e, ants_ == 2 ? in.band_b : nullptr};
    {
      const int b0 = bin(-444), nb = bin(444) + 1 - b0, lo = N / 2 - b0;  // lo bins below the FFT's middle
      const double B = wph - g, A = -wph * (N / 2) - c - g * carrier(0);
      ramp(cr_.data(), ci_.data(), nb, A + B * b0, B);
      for (int x = 0; x < ants_; x++) {
        float *o = reinterpret_cast<float *>(ex[x]);
        turn_to(&tr_[x][N - lo], &ti_[x][N - lo], cr_.data(), ci_.data(), o, lo);
        turn_to(tr_[x].data(), ti_[x].data(), &cr_[lo], &ci_[lo], o + 2 * lo, nb - lo);
      }
    }
    if (good)
      for (int x = 0; x < ants_; x++)
        for (int i = 0; i < 24; i++) pref_[x][i] += (ex[x][LAY.pil[i] - B0] - pref_[x][i]) * (1.0f / 64);
    // what each antenna's noise is, from the carriers that carry nothing: for the status, and with two antennas the
    // equalizer's weights
    for (int x = 0; x < ants_; x++) {
      float pw = 0;
      for (int i = 0; i < LAY.n_hole; i++) pw += std::norm(ex[x][bin(LAY.hole[i]) - B0]);
      pw /= float(LAY.n_hole);
      noise_[x] = noise_[x] < 0 ? pw : noise_[x] + (pw - noise_[x]) * (1.0f / 64);
    }

    // the transmitter's centre sits one carrier above ours (ofdm.K), so the pilots turn by 2 pi x (window advance)
    // / N per symbol even with the carrier exact: only what is left over is a carrier error
    if (sym_in_ > 0 && good && was_good) cfo_ += KF * wrap(c - last_c_ - 2 * M_PI * (w - last_w_) / N) / (2 * M_PI) * fs_ / T;
    if (good) last_c_ = c, last_w_ = w;

    // window timing loop: slope g = 2 pi delta / N, the window is delta samples late
    const double delta = good ? g * N / (2 * M_PI) : 0;
    drift_ -= KI * delta;  // late = the symbols come sooner than we predict
    sym_t_ += T + drift_ - KP * delta;
    // ofdm.pilot_phase (the quarter of the comb whose median power is largest), as a vote only: the scattered
    // pilots step one quarter down the comb every symbol, so the phase follows that cycle and the votes pick its
    // offset (a single symbol's median can be wrong where ofdm.py's is taken as it comes)
    // (asked of every symbol for the first 64 after a lock, then of one in 8: the offset only moves when the
    // symbols' place does, and that unlocks)
    const bool ask = sym_in_ < 64 || sym_in_ % 8 == 0;
    int meas = 0;
    float best = -1;
    for (int b = 0; ask && b < 4; b++) {
      float pw[28], med = 0;  // the two middle values' sum, found by rank (counting vectorises, a sort does not)
      for (int n = 0; n < 28; n++) pw[n] = std::norm(e[LAY.comb[b + 4 * n] - B0]);
      if (ants_ == 2)
        for (int n = 0; n < 28; n++) pw[n] += std::norm(ex[1][LAY.comb[b + 4 * n] - B0]);
      for (int i = 0; i < 28; i++) {
        int rank = 0;
        for (int j = 0; j < 28; j++) rank += pw[j] < pw[i];  // (equal powers: the median may be off; it is only a vote)
        med += (rank == 13 || rank == 14) ? pw[i] : 0.0f;
      }
      if (med > best) best = med, meas = b;
    }
    const int off = int((meas + sym_in_) % 4);  // phase = (offset - symbol) mod 4
    if (good && ask)
      for (int o = 0; o < 4; o++) ph_votes_[o] = ph_votes_[o] * 0.98f + (o == off);
    const int best_off = int(std::max_element(ph_votes_, ph_votes_ + 4) - ph_votes_);
    const int ph = int(((best_off - int(sym_in_ % 4)) % 4 + 4) % 4);
    win_ph_[sym_in_ % avg_] = uint8_t(ph);
    for (int x = 0; x < ants_; x++)
      for (int n = ph; n < 112; n += 4) h2_sum_[x][n] += std::complex<double>(sq[x][n / 4] = ex[x][LAY.comb[n] - B0] * ex[x][LAY.comb[n] - B0]);
    for (int n = ph; n < 112; n += 4) h2_cnt_[n]++;
    sym_in_++;
    // the window holds symbols sym_in_ - avg_ .. sym_in_ - 1: the equalizer takes the one at its centre, with these
    uint64_t out = 0;  // symbols given to the equalizer since lock
    if (sym_in_ > uint64_t(look_)) {
      out = sym_in_ - look_;
      in.ph = win_ph_[(out - 1) % avg_];
      for (int n = 0; n < 112; n++) in.h2r[n] = float(h2_sum_[0][n].real()), in.h2i[n] = float(h2_sum_[0][n].imag()), in.cnt[n] = float(h2_cnt_[n]);
      if (ants_ == 2) {
        for (int n = 0; n < 112; n++) in.h2r_b[n] = float(h2_sum_[1][n].real()), in.h2i_b[n] = float(h2_sum_[1][n].imag());
        in.noise[0] = noise_[0], in.noise[1] = noise_[1];
      }
    }
    prof_.sync_fft += now() - t0;
    if (!eq_out_) equalize_in(in, on_frame);
    // locked but no picture for 0.5 s: a lock taken across gaps in the samples can settle with the window off the
    // symbols while the continual pilots (the same every symbol) still look coherent; start over
    // (by the frame count, which the equalizer may bump from another thread, a queue's length late)
    if (const uint64_t f = frames_; f != seen_frames_) seen_frames_ = f, last_frame_sym_ = out ? out - 1 : 0;
    if (out > last_frame_sym_ + NO_FRAME) {
      unlock();
      return;
    }
  }
}

void FrontEnd::equalize(std::vector<EqIn> &&batch, const FrameFn &on_frame, std::vector<std::vector<EqIn>> &done) {
  held_.push_back(std::move(batch));
  for (const EqIn &in : held_.back()) equalize_in(in, on_frame);
  // the next symbol's partner is among the last look_ entries: the batches before those are done with
  size_t n = 0, keep = held_.size();
  while (keep > 0 && n < size_t(look_)) n += held_[--keep].size();
  for (; keep > 0; keep--) done.push_back(std::move(held_.front())), held_.pop_front();
}

// One EqIn: its band is noted for later, and the symbol look_ before it equalized with the sums it brings.
void FrontEnd::equalize_in(const EqIn &in, const FrameFn &on_frame) {
  if (in.kind != EqIn::Symbol) return eq_apply(in.kind);
  seen_[in.sym % seen_.size()] = {&in, in.sym};
  if (in.sym < uint64_t(look_)) return;
  const uint64_t s = in.sym - look_;
  const Seen &then = seen_[s % seen_.size()];
  if (!then.in || then.sym != s) return;  // its band was lost on the way (equalize_gap)
  const SecondIn sec{then.in->band_b, in.h2r_b, in.h2i_b, in.noise};
  const double t0 = now();
  const int rows = equalize_symbol(s, then.in->band, in.ph, in.h2r, in.h2i, in.cnt, in.ants == 2 ? &sec : nullptr);
  prof_.equalize += now() - t0;
  if (rows) on_frame(cells_.data(), n_cells_, row_out_, rows);
  if (rows) row_out_ = rows;
}

int FrontEnd::equalize_symbol(uint64_t s, const cf *band, int ph, const float *h2r, const float *h2i, const float *cnt, const SecondIn *sec) {
  // the channel's gains once per pilot cycle (GAIN_EVERY): the window's sums gain and lose one pilot in 8 per comb
  // carrier over a cycle, and working the gains out was over half the equalizer's time
  const bool fresh = !gain_ok_ || s % GAIN_EVERY == 0;
  gain_ok_ = true;
  float *const amp = gain_[0].amp, *const ur = gain_[0].ur, *const ui = gain_[0].ui, *const g_re = gain_[0].g_re, *const g_im = gain_[0].g_im;
  const int b0 = B0, nb = EqIn::NB;  // the band: 889 carriers, 8 per gap and the last alone
  const int mid = bin(0), end = b0 + nb;  // the halves: [b0, mid) and [mid, end) (the centre carries nothing)
  const int dl_n = (-12 + 444) / 8;  // the comb carrier next to the data link's cells (below)
  cf dl[3];                          // those cells, equalized but for the scale
  const float *z = reinterpret_cast<const float *>(eq_.data());
  float pw = 0;
  if (!sec) {
    if (fresh) channel_gain(h2r, h2i, cnt, amp, ur, ui, g_re, g_im, nullptr);
    const float *x = reinterpret_cast<const float *>(band), *sf = &LAY.scale_f[b0];
    float *o = reinterpret_cast<float *>(&eq_[b0]);
    for (int j = 0; j < nb; j++) {
      const float a = x[2 * j], b = x[2 * j + 1], re = a * g_re[j] - b * g_im[j], im = a * g_im[j] + b * g_re[j];
      o[2 * j] = re, o[2 * j + 1] = im;
      pw += sf[j] * (re * re + im * im);
    }
    const cf h = cf(ur[dl_n], -ui[dl_n]) / (amp[dl_n] + 1e-30f);
    for (int i = 0; i < 3; i++) dl[i] = band[bin(-9 - i) - b0] * h;
  } else {
    // Two antennas: each equalized by its own channel, then the two averaged carrier by carrier, each weighted by
    // its signal over its noise there (|h|^2 / noise: maximal-ratio combining). Either channel comes from squared
    // pilots, so its sign is its own: the second antenna's sign against the first, per band half, is the one that
    // makes the two equalized halves agree (the data is the same in both).
    float *const amp2 = gain_[1].amp, *const ur2 = gain_[1].ur, *const ui2 = gain_[1].ui, *const g2_re = gain_[1].g_re, *const g2_im = gain_[1].g_im;
    float *const a2[2] = {gain_[0].a2, gain_[1].a2};
    if (fresh) {
      channel_gain(h2r, h2i, cnt, amp, ur, ui, g_re, g_im, a2[0]);
      channel_gain(sec->h2r, sec->h2i, cnt, amp2, ur2, ui2, g2_re, g2_im, a2[1]);
    }
    // an antenna without noise (a dead input: all zeros) has no signal either and its weight is 0 x a large number
    const float n0 = sec->noise[0], n1 = sec->noise[1], big = 1e9f / (std::max(n0, n1) + 1e-30f);
    const float w0 = n0 > 0 ? std::min(1 / n0, big) : big, w1 = n1 > 0 ? std::min(1 / n1, big) : big;
    float z0r[896], z0i[896], z1r[896], z1i[896], q0[896], q1[896];
    const float *x0 = reinterpret_cast<const float *>(band), *x1 = reinterpret_cast<const float *>(sec->band), *sf = &LAY.scale_f[b0];
    float agree[2] = {0, 0};
    for (int half = 0; half < 2; half++) {
      float c = 0;
      for (int j = half ? mid - b0 : 0; j < (half ? nb : mid - b0); j++) {
        const float ar = x0[2 * j], ai = x0[2 * j + 1], br = x1[2 * j], bi = x1[2 * j + 1];
        z0r[j] = ar * g_re[j] - ai * g_im[j], z0i[j] = ar * g_im[j] + ai * g_re[j];
        z1r[j] = br * g2_re[j] - bi * g2_im[j], z1i[j] = br * g2_im[j] + bi * g2_re[j];
        q0[j] = a2[0][j] * w0, q1[j] = a2[1][j] * w1;
        c += (z0r[j] * z1r[j] + z0i[j] * z1i[j]) * q0[j] * q1[j];
      }
      agree[half] = c < 0 ? -1.0f : 1.0f;
    }
    float *o = reinterpret_cast<float *>(&eq_[b0]);
    for (int half = 0; half < 2; half++) {
      const float sg = agree[half];
      for (int j = half ? mid - b0 : 0; j < (half ? nb : mid - b0); j++) {
        const float k0 = q0[j], k1 = q1[j] * sg, inv = 1 / (q0[j] + q1[j] + 1e-30f);
        const float re = (k0 * z0r[j] + k1 * z1r[j]) * inv, im = (k0 * z0i[j] + k1 * z1i[j]) * inv;
        o[2 * j] = re, o[2 * j + 1] = im;
        pw += sf[j] * (re * re + im * im);
      }
    }
    const float k0 = amp[dl_n] * amp[dl_n] * w0, k1 = amp2[dl_n] * amp2[dl_n] * w1 * agree[0], inv = 1 / (std::abs(k0) + std::abs(k1) + 1e-30f);
    const cf h0 = cf(ur[dl_n], -ui[dl_n]) * (k0 * inv / (amp[dl_n] + 1e-30f)), h1 = cf(ur2[dl_n], -ui2[dl_n]) * (k1 * inv / (amp2[dl_n] + 1e-30f));
    for (int i = 0; i < 3; i++) dl[i] = band[bin(-9 - i) - b0] * h0 + sec->band[bin(-9 - i) - b0] * h1;
  }
  if (fresh)  // each antenna's signal for the status: its channel's mean power over the comb carriers
    for (int x = 0; x < (sec ? 2 : 1); x++) {
      float p = 0;
      for (int n = 0; n < 112; n++) p += gain_[x].amp[n] * gain_[x].amp[n];
      p /= 112;
      const float m = signal_[x];
      signal_[x] = m <= 0 ? p : m + (p - m) * (1.0f / 64);
    }
  pw /= LAY.n_scale;
  pow_avg_ = s == 0 ? pw : pow_avg_ + (pw - pow_avg_) / 64;
  // the scale, and the 180 degrees by the continual pilots' signs, below and above the centre: its sign per half
  float sc[2];
  for (int half = 0; half < 2; half++) {
    int vote = 0;
    for (int i = half * 12; i < half * 12 + 12; i++) vote += PILOT_SIGNS[i] * (eq_[LAY.pil[i]].real() > 0 ? 1 : -1);
    sc[half] = float((vote < 0 ? -1 : 1) / std::sqrt(pow_avg_));
  }
  {
    // the data link's cells, carriers -9, -10, -11: by the channel of the comb carrier next to them, -12 (the one
    // after it, -4, is in the empty centre, so the gains interpolated towards it above are no use here)
    const cf c[3] = {dl[0] * sc[0], dl[1] * sc[0], dl[2] * sc[0]};
    dl_.push(c);
  }
  // per symbol: inner-point share over the cells every phase carries (picture_symbols; ofdm.frame_starts' own
  // measure, the low-amplitude share, says the same less clearly in noise), error to the nearest point (the
  // status's evm)
  // (no branches, the masks as 0 / 1 multipliers, so it vectorises; the error to the nearest level +-0.447 or
  // +-0.894 is |x| minus the level of |x|, the same square as the signed form)
  float innerf = 0, err = 0;
  for (int half = 0; half < 2; half++) {
    const float k = sc[half];
    for (int j = half ? mid : b0; j < (half ? end : mid); j++) {
      const float re = z[2 * j] * k, im = z[2 * j + 1] * k;
      innerf += LAY.all_data_f[j] * float((re > -0.67f) & (re <= 0.67f) & (im > -0.67f) & (im <= 0.67f));  // level 1 or 2
      const float ar = std::abs(re), ai = std::abs(im);
      const float er = ar - (ar > 0.67f ? 0.894f : 0.447f), ei = ai - (ai > 0.67f ? 0.894f : 0.447f);
      err += LAY.all_data_f[j] * (er * er + ei * ei);
    }
  }
  const int na = LAY.n_all_data;
  const float share = innerf / na;
  inner_[s % INNER_WIN] = share;
  if (s % INNER_EVERY == 0) {
    float m[INNER_WIN];
    std::copy(std::begin(inner_), std::end(inner_), m);
    std::nth_element(m, m + INNER_WIN / 2, m + INNER_WIN);
    inner_mid_ = m[INNER_WIN / 2];
  }
  const bool picture = share >= std::clamp(1.5f * inner_mid_ - INNER_CLEAN, INNER_MIN, INNER_MAX), special = !picture;
  if (picture) {  // ofdm.py's constellation error: symbols with inner-ring points
    const double e = double(err) / na, a = evm_acc_;
    evm_acc_ = a >= 0 ? a + (e - a) / 256 : e;
  }

  // frames: ofdm.frame_starts (a run of 13 QPSK-like symbols, the frame starts 3 before it), then the picture
  // symbols' cells, thumb.picture_symbols / stream_bits
  // A fade, or an input too strong, can take a header and leave the picture symbols after it. The frames come
  // FRAME symbols apart and every 7th FRAME + 1. cycle_ holds the places in that cycle of 7 the current frame can
  // still have (a bit each; the long gap follows place 6): every header seen strikes those that do not fit the
  // symbols since the last start. With one place left the next frame is started on schedule when its header does
  // not show, for FLY_MAX frames in a row at most.
  special_run_ = special ? special_run_ + 1 : 0;
  bool seen = special_run_ == 13 && s >= 15;
  const bool known = (cycle_ & (cycle_ - 1)) == 0;
  const uint64_t start = s - 15;
  const bool recent = have_start_ && start - frame_start_ < 64 * CYCLE;
  // A header where no frame can begin is noise's (a fade's end, samples that were zeros: MEASURED on phone-124122,
  // 125 such in 4 s, each a frame cut short and a frame of noise begun). It starts nothing, unless the header before
  // it was such a one too and this one is whole frames after that one: the frames have moved. Whole frames apart:
  // FRAME symbols each and a symbol more for about every 7th (now and then the 8th: the cycle of 7 is not exact, so
  // this does not go by cycle_).
  const bool predict = layout_.symbols == FRAME;
  const auto whole_frames = [&](uint64_t gap) {
    // The two 540-line modes have different cadences. Accept observed headers only.
    if (!predict) {
      const double period = fs_ / (T * layout_.fps);
      const double n = std::round(gap / period);
      return n >= 1 && std::abs(gap - n * period) < 2.5;
    }
    const int64_t n = int64_t((gap * LONG_EVERY + CYCLE / 2) / CYCLE), longs = int64_t(gap) - n * FRAME;
    return n >= 1 && longs >= 0 && longs <= n / LONG_EVERY + 1;
  };
  // (a frame started on schedule a symbol before its header shows was started a symbol early: the header has it)
  if (seen && recent && !whole_frames(start - frame_start_) && !(frame_sched_ && start - frame_start_ == 1)) {
    seen = have_odd_ && whole_frames(start - odd_start_);
    have_odd_ = true, odd_start_ = start;
  }
  const bool due = predict && !seen && known && fly_ < FLY_MAX && s == frame_start_ + FRAME + (cycle_ == 1 << (LONG_EVERY - 1)) + 15;
  if (seen || due) {
    const uint64_t gap = have_start_ ? start - frame_start_ : 0;
    const int n = int((gap * LONG_EVERY + CYCLE / 2) / CYCLE), longs = int(gap) - n * FRAME;  // frames, long gaps passed
    unsigned next = 0;
    for (int c = 0; c < LONG_EVERY; c++)
      if ((cycle_ >> c & 1) && (c + n) / LONG_EVERY == longs) next |= 1u << (c + n) % LONG_EVERY;
    cycle_ = predict && have_start_ && gap < 64 * CYCLE && next ? next : ANY_CYCLE;
    have_odd_ = false;
    fly_ = due ? fly_ + 1 : 0;
    frame_sched_ = due, frame_syms_ = frame_bad_ = frame_noise_ = strip_syms_ = strip_noise_ = 0;
    if (in_frame_) dropped_++;
    in_frame_ = true, have_start_ = true;
    frame_start_ = start;
    n_cells_ = 0;
    row_out_ = 0;
  }
  if (!in_frame_ || s < frame_start_ + 17) return 0;
  frame_syms_++, frame_bad_ += err > BAD_SYM * na;
  frame_noise_ += share > INNER_NOISE, strip_syms_++, strip_noise_ += share > INNER_NOISE;
  if (picture) {
    // decisions (ofdm.decide) as the four stream bits of thumb.stream_bits, XORed with the pattern, for every
    // carrier (no branches: vectorises); then this phase's data cells of them, from the highest carrier down
    uint8_t c[N];
    const uint8_t *gx = LAY.gx[ph];
    for (int half = 0; half < 2; half++) {
      const float k = sc[half];
      for (int j = half ? mid : b0; j < (half ? end : mid); j++) {
        const float re = z[2 * j] * k, im = z[2 * j + 1] * k;
        c[j] = uint8_t((re > 0) | (im > 0) << 1 | ((re <= -0.67f) | (re > 0.67f)) << 2 | ((im <= -0.67f) | (im > 0.67f)) << 3) ^ gx[j];
      }
    }
    const uint16_t *at = LAY.cell[ph];
    const size_t n = std::min<size_t>(LAY.n_cell[ph], cells_.size() - n_cells_);
    for (size_t i = 0; i < n; i++) cells_[n_cells_ + i] = c[at[i]];
    n_cells_ += n;
  }
  if (s != frame_start_ + layout_.symbols - 1) {
    // strips: the rows whose cells are all here, once there are enough of them. Not of a frame started without a
    // header: whether that one is a picture is known at its end only (below)
    const int rows = std::min(int(n_cells_ / layout_.row_cells), layout_.rows() - 1);
    if (!(strip_rows_ > 0 && !frame_sched_ && rows - row_out_ >= strip_rows_)) return 0;
    const bool noise = 2 * strip_noise_ > strip_syms_;  // a strip of noise: its rows are passed over
    strip_syms_ = strip_noise_ = 0;
    if (noise) row_out_ = rows;
    return noise ? 0 : rows;
  }
  in_frame_ = false;
  // started without a header and mostly noise (an input too strong gives whole frames of it), or noise alone with a
  // header (the signal went after it): the last picture stays instead
  if ((frame_sched_ && 2 * frame_bad_ > frame_syms_) || 2 * frame_noise_ > frame_syms_) {
    dropped_++;
    return 0;
  }
  frames_++;
  return layout_.rows();
}

Status FrontEnd::status() const {
  const double evm = evm_acc_;
  Status st{locked_, offset_hz_ + cfo_ + spacing_, drift_ / T * 1e6, evm >= 0 ? 10 * std::log10(evm) : 0.0, frames_, dropped_, {}, ants_};
  for (int x = 0; x < ants_; x++) {
    const float sg = signal_[x], n = noise_[x];
    st.ant_snr_db[x] = locked_ && sg > 0 && n > 0 ? 10 * std::log10(sg / n) : 0.0f;
  }
  return st;
}

}  // namespace hdz
