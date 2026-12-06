// Front end: 40 MS/s IQ samples -> the picture stream of each video frame. Streaming port of spike/ofdm.py and
// thumb.picture_symbols / stream_bits.
#pragma once
#include <atomic>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

#include "blocks.h"
#include "datalink.h"
#include "resample.h"

namespace hdz {

struct Status {
  bool locked;
  double carrier_hz;  // relative to the tuned centre
  double clock_ppm;   // the VTX's sample clock against ours
  double evm_db;      // constellation error, as ofdm.py prints it
  uint64_t frames, dropped;
  float ant_snr_db[2];  // per antenna: channel power over the noise on the empty carriers (0: none yet, or unlocked)
  int ants;             // 1 or 2: how many of ant_snr_db are set
};

// Seconds spent per stage (hdz_replay --bench).
struct Profile {
  double resample = 0, sync_fft = 0, equalize = 0, blocks = 0, colour = 0;
};

// What the equalizer takes per symbol (FrontEnd::push_sync -> FrontEnd::equalize): the band of symbol `sym`, as the
// sync side wrote it, and for the symbol half a channel window before it, which is the one equalized now (its band
// is in the EqIn made for it then): the scattered pilots' sums over the window around it, its pilot phase. Or a
// lock / unlock, in order with the symbols.
// With two antennas the second one's band and sums as well (the fields after `band`; unset with one).
struct EqIn {
  enum Kind : uint8_t { Symbol, Lock, Unlock };
  static constexpr int NB = 889, NC = 112;  // carriers -444 .. 444, comb carriers
  Kind kind;
  uint8_t ph;
  uint64_t sym;  // which symbol since the lock `band` is of
  float h2r[NC], h2i[NC], cnt[NC];
  std::complex<float> band[NB];
  uint8_t ants;    // 1 or 2 (Symbol only)
  float noise[2];  // per antenna: power on the empty centre carriers, a running mean
  float h2r_b[NC], h2i_b[NC];
  std::complex<float> band_b[NB];
  EqIn() {}  // nothing zeroed: 8.5 kB (17 kB with two antennas), 25 600 a second
};

class FrontEnd {
 public:
  // cells: the frame's picture stream from its start, n_cells of it; picture rows row0 <= r < row1 of it are new and
  // final. A whole frame at once (0, ROWS), or in strips (set_strips).
  using FrameFn = std::function<void(const uint8_t *cells, size_t n_cells, int row0, int row1)>;
  // offset_hz: where the carrier sits in the input; avg_cycles: scattered-pilot cycles (4 symbols each) the
  // channel estimate averages, centred on the symbol it equalizes. antennas: 1, or 2 for the adapter's two paths
  // combined carrier by carrier (every push then takes the second antenna's samples too, as AntennaPrep leaves
  // them: same count, lined up with the first's).
  explicit FrontEnd(double offset_hz = -1.98e6, int avg_cycles = 8, int antennas = 1,
                    Format format = Format::Legacy, int input_msps = 40);
  const PictureLayout &layout() const { return layout_; }
  // on_frame gets one byte per cell (thumb.stream_bits, XOR pattern applied), only for frames whose preamble and
  // whole picture were received while locked.
  void push(const int16_t *iq, size_t pairs, const FrameFn &on_frame, const int16_t *iq_b = nullptr);
  // The same after the resampler: 27 or 17 MS/s samples with the carrier at 0 Hz, as Resampler::process writes them (so
  // the resampler can run on another thread). A front end fed only this way never uses its own resampler.
  void push_resampled(const std::complex<float> *y, size_t n, const FrameFn &on_frame, const std::complex<float> *y_b = nullptr);
  // push_resampled's two halves, for two threads: push_sync does everything up to the channel window and appends
  // each symbol to `out` instead of equalizing it; equalize takes the batches in the same order (on one other
  // thread) and gives the frames. It reads a symbol's band again half a window later, so it keeps the batch until
  // then; the batches it is done with are appended to `done`, for reuse. equalize_gap: batches were lost on the way.
  // A front end fed by push_sync is only ever fed that way; status() belongs to push_sync's thread.
  void push_sync(const std::complex<float> *y, size_t n, std::vector<EqIn> &out, const std::complex<float> *y_b = nullptr);
  int antennas() const { return ants_; }
  // Low latency: a frame's rows go to on_frame every `rows` of them (8 lines each), with the symbol that completes
  // them, and what is left with its last; 0 (the default): the whole frame then. The equalizer's side.
  void set_strips(int rows) { strip_rows_ = rows; }
  void equalize(std::vector<EqIn> &&batch, const FrameFn &on_frame, std::vector<std::vector<EqIn>> &done);
  void equalize_gap() { eq_apply(EqIn::Unlock); }
  Status status() const;
  // The data link's state. Belongs to the equalizer's side (push, push_resampled or equalize's thread).
  const Osd &osd() const { return dl_.osd(); }
  const Profile &profile() const { return prof_; }

 private:
  using cf = std::complex<float>;
  void run(const FrameFn &on_frame);
  bool acquire();
  bool cp_start(uint64_t a, int syms, int &best_i, std::complex<double> &best_w) const;
  void track(const FrameFn &on_frame);
  double fft_symbol(double start);
  void equalize_in(const EqIn &in, const FrameFn &on_frame);
  // The frame's picture rows that are final with this symbol: up to that one (ROWS: it completed the frame), or 0
  // for none new. sec: the second antenna's band and sums and both antennas' noise, or null
  struct SecondIn {
    const cf *band;
    const float *h2r, *h2i, *noise;
  };
  int equalize_symbol(uint64_t s, const cf *band, int ph, const float *h2r, const float *h2i, const float *cnt, const SecondIn *sec);
  void eq_event(EqIn::Kind k);  // sync side: a lock or an unlock, to the equalizer in order with the symbols
  void eq_apply(EqIn::Kind k);
  void unlock();

  static constexpr uint64_t RING = 1 << 19;  // 27 MS/s samples kept: 19 ms, more than the 200 symbols acquire reads
  static constexpr int BACK = 8;             // the FFT window starts this many samples inside the prefix
  static constexpr uint64_t NO_FRAME = 12800;  // symbols (0.5 s, 30 frames) locked without a picture: unlock

  const PictureLayout &layout_;
  const double fs_, spacing_;
  const double offset_hz_;
  const int avg_;                // symbols in the channel window (4 x avg_cycles)
  const int ants_;               // antennas: per-antenna state below is [antenna]
  const int look_;               // symbols between one's band and its equalizing: those after it in the window
  Resampler rs_, rs_b_;
  std::vector<cf> rs_out_, rs_out_b_, ring_[2];
  uint64_t ny_ = 0;              // 27 MS/s samples received
  uint64_t acq_from_ = 0;        // where the next acquisition attempt reads from

  // tracking
  bool locked_ = false;
  double sym_t_ = 0;             // cyclic-prefix start of the next symbol, in samples
  double drift_ = 0;             // symbol period - T, samples per symbol
  double cfo_ = 0;               // Hz, removed after the resampler
  double nco_phase_ = 0;         // radians at sample nco_at_
  double nco_at_ = 0;
  double last_c_ = 0, last_w_ = 0;
  bool have_ref_ = false;
  std::vector<cf> pref_[2];      // continual pilots' reference (24)
  int bad_ = 0;                  // symbols in a row with incoherent pilots
  uint64_t sym_in_ = 0;          // symbols taken in since lock

  // channel window: the sums of E^2 over the scattered pilots of the last avg_ symbols (E: a symbol after phase and
  // slope correction). Kept of each symbol: its 28 squares, to take them out of the sums again (sq_). E itself is
  // written once, into the EqIn the equalizer gets (a window of E here and a copy out of it when the symbol was
  // the window's centre was a seventh of the two-antenna front end)
  std::vector<EqIn> own_;        // without push_sync: the last look_ + 1 symbols' EqIn
  std::vector<cf> sq_[2];        // avg_ x 28
  std::vector<uint8_t> win_ph_;  // pilot phase per symbol
  float ph_votes_[4] = {};       // votes for the pilot cycle's offset
  std::vector<std::complex<double>> h2_sum_[2];
  std::vector<int> h2_cnt_;
  float noise_[2] = {};          // power on the empty centre carriers, a running mean
  std::vector<cf> fft_buf_, eq_;
  std::vector<float> fr_, fi_, tr_[2], ti_[2];  // one symbol, real and imaginary parts apart: before and after the FFT
  std::vector<float> cr_, ci_;            // a ramp of rotations
  std::vector<double> pow_bins_;
  double pow_avg_ = 0;           // mean data power after the channel, running

  uint64_t last_frame_sym_ = 0;  // symbol that completed the last frame the sync side saw counted (or 0 at lock)
  uint64_t seen_frames_ = 0;     // frames_ then
  std::vector<EqIn> *eq_out_ = nullptr;  // push_sync: where the symbols go

  // the equalizer's side from here on (under push_sync, equalize's thread), with eq_ and pow_avg_ above
  // frames
  int special_run_ = 0;
  static constexpr int INNER_WIN = 64;
  float inner_[INNER_WIN] = {}, inner_mid_ = 0;  // the last symbols' share of inner points, and their median (equalize_symbol)
  struct Seen {
    const EqIn *in;  // null: none (since a lock, an unlock or a gap)
    uint64_t sym;
  };
  std::vector<Seen> seen_;                  // the last look_ + 1 symbols' EqIn, by sym
  std::deque<std::vector<EqIn>> held_;      // equalize: the batches those are in
  bool gain_ok_ = false;                    // gain_ is of this run of symbols
  bool in_frame_ = false;
  uint64_t frame_start_ = 0;
  bool have_start_ = false;  // frame_start_ is of this lock
  unsigned cycle_ = 0x7f;    // the places in the cycle of 7 frames this frame can have, a bit each (equalize_symbol)
  int fly_ = 0;              // frames in a row started on schedule, their header not seen
  bool have_odd_ = false;    // a header was seen off the frames' rhythm, and passed over ...
  uint64_t odd_start_ = 0;   // ... where the frame would have started
  bool frame_sched_ = false;             // this frame was started on schedule
  int frame_syms_ = 0, frame_bad_ = 0;  // its picture symbols so far, and those that are noise
  int frame_noise_ = 0;                  // ... those that are noise alone (INNER_NOISE), of the frame
  int strip_syms_ = 0, strip_noise_ = 0;  // ... and of the rows not yet given out (set_strips)
  uint64_t last_start_ = 0;
  bool seen_start_ = false;
  struct Gain {  // one antenna's channel as channel_gain leaves it, kept between the symbols that share it
    float amp[113], ur[112], ui[112], g_re[896], g_im[896], a2[896];
  } gain_[2];
  std::vector<uint8_t> cells_;
  size_t n_cells_ = 0;
  int strip_rows_ = 0;  // set_strips
  int row_out_ = 0;     // rows of the frame in progress already given out
  DataLink dl_;

  // status
  Profile prof_;
  std::atomic<uint64_t> frames_{0}, dropped_{0};  // atomic: the equalizer writes, the sync side reads
  std::atomic<double> evm_acc_{-1};               // < 0: none yet
  std::atomic<float> signal_[2] = {};             // per antenna: the channel's mean power, running (<= 0: none yet)
};

}  // namespace hdz
