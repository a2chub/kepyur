// kepyur radio: one RTL8812BU (wifi-sdr Receiver) + a DSP thread, for two systems: analog FPV and HDZero. Modes:
//   scan   - analog: sweep the analog FPV bands, list humps that pass a sync check; HDZero: tune R1..R8 in turn,
//            list the channels where the decoder locks. Either or both, into one list of pilots.
//   watch  - tune to one frequency and decode its video as analog or as HDZero (frames to the FrameSink),
//            whether or not a scan found anything there
//   test   - stream at a given rate and only count banks (USB/controller soak, no DSP)
// The Receiver's sink only copies banks into a queue (wifi-sdr rule); everything else runs on the DSP thread and
// the threads after it. radio.cpp: what both systems share. watch_analog.cpp, watch_hdz.cpp: each system's watch
// pipeline and scan step. KP_HDZ 0 builds analog only (both systems are on by default, the web build too).
#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <ostream>
#include <string>
#include <thread>
#include <vector>

#include "combine.h"
#include "rules.h"
#include "spectrum.h"
#include "video.h"

#ifndef KP_HDZ
#define KP_HDZ 1
#endif
#if KP_HDZ
#include "centre.h"
#include "hdz.h"
#include "detect.h"
#include "resample.h"
#include "select.h"
#endif

namespace wsdr {
class Receiver;
}

namespace kp {

enum class Diversity { One, Combine, Best };

class Radio {
public:
  using Clock = std::chrono::steady_clock;
  // Frames of both systems: analog 720 x 484 / 576 with its standard, HDZero 960 x 720 or 720 x 540 with std = nullptr.
  explicit Radio(FrameSink frames);
  ~Radio();
  Radio(const Radio &) = delete;
  Radio &operator=(const Radio &) = delete;

  // fd >= 0: the adapter behind this usbfs fd (Android); fd < 0: the first 8812BU on the bus (desktop).
  // Blocking (~5 s chip bring-up). Throws std::exception with a user-presentable message.
  void open(int fd);
  void close();
  bool is_open() const;
  bool superspeed() const;

  // Scan the systems asked for (kAnalog, kHdz or kBoth; HDZero's R1..R8 first, then the analog sweep), then
  // watch (rules.h next_watch): the pilot at prefer_hz / prefer_kind if listed (prefer_hz 0: what is being
  // watched), else the best seen in this scan, else prefer_hz anyway, else idle. The list keeps what earlier
  // scans found, except that pilot when a whole scan of its system no longer sees it (rules.h drop_gone): then
  // it is dropped and not watched.
  void scan(int systems = kBoth, double prefer_hz = 0, Kind prefer_kind = Kind::Analog);
  // Tune to hz and decode it as `kind`. Needs no scan and nothing has to be there.
  void watch(double hz, Kind kind);
  void stream_test(int rate_sel, double seconds);
  void idle();
  // End a scan now: watch what it has found so far (as when it finishes), else idle. No-op outside a scan.
  void stop_scan();
  // Debug, analog: the rate watch uses (2 = 20 MS/s, the default; 1 = 40 MS/s); takes effect on the next
  // watch(). Also clears a 20 MS/s fallback. HDZero sets its rate from the format.
  void set_watch_rate(int rate_sel);
  // Where a watch takes its signal from in the samples. Automatic (the default): each system reads the band's
  // middle and starts there (HDZero: centre.h; analog: the FM hump nearest the channel's frequency, at the start
  // of a watch and again while no picture is locked). Not automatic: the channel's own frequency moved by
  // offset_hz, and nothing is read. Takes effect within a bank, in a running watch too.
  void set_centre(bool automatic, double offset_hz = 0) {
    _ctr_manual = offset_hz;
    _ctr_auto = automatic;
  }
  // Analog: the video standard. 0 (the default): found from the line period; 1: NTSC; 2: PAL. In a running
  // watch too (its decoder is made again).
  void set_video_std(int force) { _std_force = force; }
#if KP_HDZ
  void set_hdz_format(hdz::Format format);
#endif
  // Gain from the next tune on. >= kGainAuto (the default): each system's own way, analog the chip's AGC,
  // HDZero following the signal level from kGainStart (rules.h GainControl; the chip's AGC steps upset its
  // equaliser). 0 .. 49: fixed, dB, both systems. < 0: the chip's AGC for both (debug). kGainFollow: as
  // kGainAuto, but an analog watch too follows the signal level from kGainStart instead of leaving it to the
  // chip's AGC (rules.h kAnalogGain; a scan's analog steps stay with the chip's AGC).
  static constexpr double kGainAuto = 999, kGainFollow = 2 * kGainAuto, kGainStart = 12;
  void set_gain(double db);
  // Sweep lo..hi (Hz) in steps of 20 MHz again and again, decoding nothing: after each step one line on stderr,
  // {"survey":{"sweep","step","steps","centre_hz","fs","gain_db","seconds","peak","db":[1024]}}: the power
  // spectrum of `dwell_s` seconds of that step's 40 MS/s (bin 0 = centre - fs/2; flat to +-16.5 MHz), dB of the
  // raw sample units, and the largest |I| or |Q| in it (2047: clipped). For looking at how busy the band is before
  // transmitting. Levels of different steps compare only with a fixed gain (set_gain); any other mode ends it.
  void survey(double lo_hz, double hi_hz, double dwell_s);
  // Analog: the comb filter (PictureOpts::comb: one 3-line comb over whole lines, NTSC and PAL), taken at the next
  // watch(): fine detail kept, no rainbow fringes on it or on OSD text, for more decode CPU. Off by default.
  void set_comb(bool on);
  // Low latency: the picture goes to the FrameSink in strips as it is decoded (Frame::y0, y1: analog 32 field
  // lines at a time, PictureOpts::strips; HDZero kHdzStripRows picture rows), from the next field or frame on.
  // For a sink that puts a strip on the screen at once: through a queue that shows every picture in turn it only costs.
  void set_strips(bool on) { _strips = on; }
  // Analog: smooth lines (PictureOpts::smooth_lines): each field's lines in their own place, the lines between
  // interpolated along edges, instead of every line twice. Within the field (no added delay); in a running watch too.
  void set_smooth_lines(bool on) { _smooth = on; }
  // Analog: field pictures (PictureOpts::field_pictures): each field as a picture of its own with its lines once
  // each (720 x 242 NTSC, 720 x 288 PAL; Frame::field says which field), instead of a frame with every line twice.
  // From the next field on; in a running watch too.
  void set_fields(bool on) { _fields = on; }
  // Analog: the comb filter for colour only (PictureOpts::comb_chroma), from the next field on.
  void set_comb_chroma(bool on) { _comb_chroma = on; }
  // Analog: the decoder's switches that a decoder is made with (DecoderOpts::fine_sync, click_repair, and the
  // channel filter's proposed thresholds, ChannelFilterTuning::tuned). Taken by the next decoder that is made:
  // set them before the watch starts.
  void set_analog_decoder(bool fine_sync, bool click_repair, bool filter_tuned) {
    _fine_sync = fine_sync;
    _click_repair = click_repair;
    _filter_tuned = filter_tuned;
  }
  // HDZero: how many picture rows a strip has, from the next frame on. kHdzStripRows unless said: 80 lines, 1.9 ms
  // of picture, 9 strips a frame.
  static constexpr int kHdzStripRows = 10;
  void set_hdz_strip_rows(int rows) { _hdz_rows = rows; }
  // What a watch does with the adapter's two antennas, from the next watch on (the scan listens on A).
  // One (the default): antenna A. Combine: both combined (analog: added in phase, dsp/combine.h; HDZero: carrier
  // by carrier), through fades one antenna does not ride out, for more CPU. Best: one at a time, the better one
  // (analog: the cleaner, dsp/combine.h; HDZero: the stronger while the one in use is weak, dsp/hdz/select.h),
  // for about what one antenna costs; the status then says which is receiving ("ant_active": 0 = A, 1 = B).
  // An adapter with one path runs One and says so in the log.
  void set_diversity(Diversity d);
  // Debug: save the next `seconds` of watched IQ as PREFIX.cs16 + PREFIX.json (kp_replay / hdz_replay read
  // them). With two antennas B goes beside it as PREFIX-b.cs16 (the replay tools' --b).
  void record(double seconds, const std::string &prefix);

  // Status "latency", ms, the mean over the last second's frames: how old the picture is when it is handed to
  // the screen, as a sum of stages. Analog:
  //   usb_q    the bank that completed the field waiting for the DSP thread      (measured)
  //   demod    that bank through unpack, combine and demod                       (measured)
  //   decode_q its samples waiting for the decode thread                         (measured)
  //   decode   from there to the frame going to the FrameSink                    (measured)
  //   field    the picture's mean age when its field is complete: the field's last line is new, its first
  //            most of a field old (from the standard's line counts, not measured: NTSC 7.9, PAL 9.4); in strips
  //            (set_strips) half a strip: 1.0
  // HDZero, of the bank whose symbols completed the frame:
  //   usb_q     waiting for the DSP thread                                       (measured)
  //   resample  through unpack and the resampler(s), to the front end's queue    (measured)
  //   front_end waiting there and through the front end, to the equalizer's queue (measured)
  //   equalize  waiting there and through the equalizer, to the decode queue     (measured)
  //   decode_q, decode  as analog                                                (measured)
  //   frame    the picture's mean age when its frame is complete: half a frame, and the symbols the equalizer
  //            waits for after a frame's last before it finishes that one (from the decoder's constants: 8.6); in
  //            strips (set_strips) half a strip and those symbols: 1.5 (the Quest's larger strips: 2.2)
  // Both:
  //   display  what the FrameSink's owner reports with note_display (the app: until the frame is posted to
  //            the screen's queue; with front-buffer drawing: until it is drawn in the buffer the display shows);
  //            0 if it does not
  //   screen   from there to the display lighting it, as note_screen has it (the app, front-buffer drawing: half
  //            a refresh, the mean wait for the scan to pass a line; a Quest layer: half a refresh and the
  //            runtime's lead; estimates); 0, and not in "latency", where it is not known (the phone
  //            compositor's queue)
  // Not in it: the camera and the transmitter, the adapter and USB before a bank arrives (a bank is 0.2 ms).
  void note_display(double ms) { _display_ms = static_cast<float>(ms); }
  void note_screen(double ms) { _screen_ms = static_cast<float>(ms); }
  // For the UI (polled). "watch" (while watching) has the same keys for both systems; the rest is each
  // system's own detail under its own names. watch.locked means a picture is coming: the decoder is locked and
  // delivered frames in the last second ("video".locked is the decoder's own flag, which HDZero's front end
  // also raises, half a second at a time, on a transmitter a channel away).
  std::string status_json();
  std::vector<Pilot> pilots();
#if KP_HDZ
  // Debug, HDZero: the front-end thread on the fastest core: 1 always, 0 never, -1 (the default) when one core
  // is faster than all the others. Takes effect within 0.1 s.
  void set_pin(int mode) { _pin = mode; }
  // The watched HDZero VTX's data link (its status, the OSD screen). Returns a number that changes whenever the
  // screen does (also when the watch changes: the screen is then empty).
  uint32_t osd(hdz::Osd &out);
#endif

private:
  enum class Mode { Idle, Scan, Watch, Test };
  struct Bank {
    std::vector<uint8_t> data;
    uint64_t seq;
    uint32_t gen;
    double fs, centre_hz, shift_hz;
    Clock::time_point t;  // when it arrived
  };
  struct ScanStep {
    Kind kind;
    double hz;         // what to tune to: analog the centre of a 40 MHz span, HDZero the carrier
    const char *name;  // HDZero: the channel
  };

  // ---- shared (radio.cpp) ----
  void dsp_loop();
  void on_bank(const uint8_t *b, size_t n, uint64_t seq, uint32_t gen, double fs, double centre, double shift);
  void tune(double hz, int rate_sel, Kind kind);
  void handle_scan(Bank &b);
  ScanStep scan_next();  // the step in hand, done capturing; starts the retune to the one after it
  void scan_found(const std::vector<Pilot> &found);  // a step's sightings into the list; after the last step, what next
  void handle_test(Bank &b);
  // Debug recording, by the watch in hand: record_begin gives how many of this bank's ns samples to write to
  // _rec (and _rec_b), 0 when none; record_wrote closes the take when it is complete.
  size_t record_begin(const Bank &b, size_t ns, bool two);
  void record_wrote(size_t ns);
  void start_stream();
  bool reopen();  // DSP thread: a fresh bring-up of the adapter, same settings. False if it could not.
  // What the status's "watch" says of the watch in hand, by its system (under _m).
  struct WatchNow {
    bool locked;
    float fps;
    int bars;           // 0 while not locked
    double load;        // the busiest stage
    double latency_ms;  // 0: none yet
  };
  uint64_t drops() const;  // every queue's, since open()

  FrameSink _frames;
  std::unique_ptr<wsdr::Receiver> _rx;
  int _fd = -1;                        // what open() was given, for reopen()
  std::mutex _rxm;                     // reopen() against close(): the receiver is not theirs at once
  std::atomic<uint64_t> _reopens{0};
  mutable std::mutex _m;  // mode, pilots, status fields below
  Mode _mode = Mode::Idle;
  uint64_t _mode_epoch = 0;  // bumped on every mode change; the DSP thread restarts its state
  double _watch_hz = 0, _req_hz = 0;
  Kind _watch_kind = Kind::Analog;
  int _req_rate = 1;
  int _scan_systems = kBoth;
  double _resume_hz = 0;
  Kind _resume_kind = Kind::Analog;
  double _gain_db = kGainAuto;
  bool _survey = false;  // Mode::Scan as a survey (survey())
  double _survey_lo = 0, _survey_hi = 0, _survey_dwell = 0;
  uint64_t _survey_sweep = 0;  // DSP thread
  bool _survey_now = false;    // DSP thread: this plan is a survey's
  double _gain_now = -1, _gain_max = 0;  // status: the gain in use (-1: the chip's AGC); the receiver's range
  double _level_rms = 0;              // status: the level of the last stretch (rms, 12-bit ADC units)
  double _level_a = 0, _level_b = 0;  // each antenna's (two antennas; _level_rms is the larger)
  double _level_clip = 0;             // analog: the share of its samples at the ADC's limit (the worse antenna's)
  unsigned _gain_changes = 0;         // analog: times the follower has moved the gain in this watch
  Diversity _div_req = Diversity::One;  // set_diversity
  int _paths = 1;                       // what the adapter has
  std::atomic<int> _ants{1};            // antennas the watch listens to (DSP thread writes)
  std::atomic<int> _ant_active{-1};     // Best: the antenna receiving now (DSP thread writes); -1: not a Best watch
  FaultWindow _faults;            // stream restarts in this watch
  uint64_t _dropped_at_watch = 0; // every queue's drops when this watch began
  // recording (DSP thread writes; the request is under _m)
  double _rec_req_s = 0;
  std::string _rec_req_prefix;
  FILE *_rec = nullptr, *_rec_b = nullptr;  // _rec_b: antenna B, beside it as PREFIX-b.cs16
  std::string _rec_prefix;
  uint64_t _rec_left = 0, _rec_samples = 0;
  double _rec_fs = 0, _rec_centre = 0, _rec_shift = 0;
  std::vector<Pilot> _pilots;
  bool _superspeed = false, _open = false;
  std::string _chip;

  // bank queue
  std::mutex _qm;
  std::condition_variable _qcv;
  std::deque<Bank> _q;
  std::vector<std::vector<uint8_t>> _pool;
  size_t _qcap = 512;  // 100 ms at 40 MS/s
  std::atomic<uint64_t> _banks{0}, _dropped{0};
  std::atomic<uint64_t> _usb_gaps[3] = {};  // times the USB thread went 2-5, 5-8, over 8 ms without a bank

  std::thread _dsp;
  std::atomic<bool> _stop{false};
  std::atomic<bool> _strips{false};   // set_strips
  std::atomic<bool> _smooth{false};   // set_smooth_lines
  std::atomic<bool> _fields{false};   // set_fields
  std::atomic<bool> _comb_chroma{false};  // set_comb_chroma
  std::atomic<bool> _fine_sync{false}, _click_repair{false}, _filter_tuned{false};  // set_analog_decoder
  std::atomic<bool> _ctr_auto{true};  // set_centre
  std::atomic<double> _ctr_manual{0};
  std::atomic<double> _ctr_now{0};    // Hz the watch in hand adds to its channel's frequency (status)
  bool _ctr_was_auto = true;          // DSP thread: _ctr_auto as of the bank before
  std::atomic<int> _std_force{0};     // set_video_std
  std::atomic<int> _hdz_rows{kHdzStripRows};  // set_hdz_strip_rows
  std::atomic<float> _display_ms{0};  // note_display
  std::atomic<float> _screen_ms{0};   // note_screen
  // The system whose frames go to the sink (a Kind), -1 while nothing is watched: a frame still on its way
  // through the pipeline of the watch before is not shown as this one's.
  std::atomic<int> _live{-1};

  // DSP-thread state
  uint64_t _epoch_seen = ~0ull;
  uint32_t _gen_seen = ~0u;  // the stream the watch last had a bank of (~0: none, a reopen sets it so)
  GainControl _agc;          // HDZero's gain follower (here: tune() reads it)
  GainControl _again;        // analog's (set_gain(kGainFollow))
  // scan
  std::vector<ScanStep> _plan;
  size_t _step = 0;
  int _settle = 0;
  uint64_t _cap_last_seq = 0;
  double _cap_centre = 0;  // hardware centre of the capture
  int64_t _scan_t0_ms = 0;
  // test
  uint64_t _test_banks = 0, _test_gaps = 0, _test_last_seq = 0, _test_runs = 0;
  uint32_t _test_gen = 0;
  int64_t _test_t0_ms = 0, _test_end_ms = 0;
  double _test_fs = 0;
  std::string _test_result;
  // load
  double _busy_s = 0, _load = 0;
  // under _m: each thread's cpu time over the wall clock, beside its load (busy by the wall clock). Load well over
  // this: the thread waited for a core while it had work.
  double _cpu = 0;
  int64_t _load_t0_ms = 0;
  uint64_t _status_ticks = 0;

  // ---- analog (watch_analog.cpp) ----
  void reset_analog();           // DSP thread, on a mode change
  int begin_watch_analog();      // DSP thread: a new analog watch, before its tune; the rate to tune at
  void watch_analog(Bank &b);
  void tick_analog();            // DSP thread, once a second, under _m
  void log_status_analog();      // under _m
  void status_analog(std::ostream &o);  // under _m: "video" and the pipeline's numbers
  WatchNow now_analog();
  void decode_analog_loop();
  void on_frame(const Frame &f);
  bool watch_fault(double hz);
  void measure_snr(const std::vector<cf> &iq, double fs, double shift_hz);
  // The level of the bank in _iq (and _iq_b), each antenna as it came; with set_gain(kGainFollow), the gain that
  // follows it.
  void level_analog(double fs);
  struct LevelSum {
    double i = 0, q = 0, p = 0;  // sums of I, Q and I^2 + Q^2
    size_t clipped = 0;
    void add(const std::vector<cf> &iq);
    double rms(size_t n) const;  // with the DC out
  };
  LevelSum _lva, _lvb;
  size_t _lv_n = 0;  // samples summed so far (each antenna)
  void read_centre_analog(const std::vector<float> &db, double fs, double shift_hz);
  void spectrum_analog(const Bank &b, double shift);
  void scan_analog(Bank &b);
  void scan_analog_done();
  void survey_step();
  void unpack(const Bank &b, std::vector<cf> &out, std::vector<cf> *out_b = nullptr);

  int _watch_rate = 2;
  bool _fallback = false;  // 40 MS/s kept faulting during a watch: watch at 20 MS/s until open() / set_watch_rate()
  bool _comb = false;
  std::atomic<bool> _watch_comb{false};  // _comb as of the current watch (set by the DSP thread, read by decode)
  float _ant_snr[2] = {};    // each antenna's carrier over noise as the combiner sees it, dB
  // decode thread: watch mode runs demod on the DSP thread and the video decoder here (two cores)
  struct DBlock {
    std::shared_ptr<FrontEnd> fe;
    std::vector<float> d;
    float usb_q_ms, demod_ms;      // its bank's wait for the DSP thread, its time there
    Clock::time_point t_done;      // when the DSP thread queued it
    double t_end;                  // when its bank arrived, s on the steady clock (FrontEnd::decode's t_end)
  };
  // latency (see note_display): the block being decoded (decode thread), sums over this second's frames
  // (decode thread), the last second's means (under _m): usb_q, demod, decode_q, decode, field
  float _lat_blk[3] = {};
  Clock::time_point _lat_t;
  double _lat_sum[5] = {};
  int _lat_n = 0;
  float _lat[5] = {};
  std::thread _decoder;
  std::mutex _dqm;
  std::condition_variable _dqcv;
  std::deque<DBlock> _dq;
  std::vector<std::vector<float>> _dpool;
  std::atomic<uint64_t> _ddropped{0};  // decode queue drops, either system's
  double _dload = 0, _dcpu = 0;        // under _m
  // DSP-thread state
  std::shared_ptr<FrontEnd> _fe;
  // live SNR of the watched carrier: a spectrum of kPsdSpan of IQ every kSnrEveryMs
  std::unique_ptr<Psd> _snr_psd;
  size_t _snr_have = 0, _snr_need = 0;
  int64_t _snr_t_ms = 0;
  float _snr_db = -1;  // < 0: none yet (under _m)
  double _fe_fs = 0, _fe_shift = 0;
  int _fe_std = 0;  // the decoder's DecoderOpts::std_force
  // The automatic centre (set_centre). _actr_adj: Hz added to the bank's shift; _actr_read: this watch has
  // read its spectrum once; _actr_t: when the last reading was, ms.
  double _actr_adj = 0;
  bool _actr_read = false;
  int64_t _actr_t = 0;
  // KP_SPECTRUM in the environment: ten spectra a second of the watched samples to stderr, as HDZero's.
  std::unique_ptr<Psd> _aspec;
  int64_t _aspec_t = 0;
  int _aspec_on = -1;
  std::vector<cf> _iq, _iq_b;           // the bank in hand; antenna B's (two antennas)
  std::unique_ptr<Combiner> _combiner;  // two antennas: built with the decoder
  // scan
  std::vector<std::complex<int16_t>> _cap;
  size_t _cap_need = 0;
  std::vector<Hump> _humps;  // this step's candidates (from the first kPsdSpan of the capture)
  // video stats for status
  DecoderStats _vstats;
  uint64_t _frames_at_last = 0;
  int64_t _fps_t0_ms = 0;
  float _fps = 0;

#if KP_HDZ
  // ---- HDZero (watch_hdz.cpp) ----
  // A watch decodes on five threads (six with two antennas combined: the second antenna's resampler is a stage
  // of its own after the DSP thread; with Diversity::Best that thread idles): the DSP thread resamples (40 -> 27 or 20 -> 17 MS/s), the front-end thread (pinned to the fastest
  // core where one is) finds and corrects each symbol, the equalizer thread turns the symbols into each frame's
  // picture stream, the decode thread and its helper share the rows of the block decoder (picture stream -> RGBX
  // frame, to the FrameSink). No single core keeps up with the whole decoder, and a Quest 3S core held at
  // 1.65 GHz not with the front end and equalizer together (dsp/hdz/README.md). The threads start with open()
  // and wait while nothing is watched as HDZero.
  void start_hdz();              // open(): the threads
  void stop_hdz();               // close(), after the DSP thread is gone
  void reset_hdz();              // DSP thread, on a mode change
  hdz::Format _format_req = hdz::Format::Legacy, _format = hdz::Format::Legacy;  // writes under _m
  bool _auto_format = false;  // DSP thread
  hdz::BandProbe _probe;
  std::vector<int16_t> _probe_a, _probe_b;
  uint64_t _probe_seq = 0;
  int64_t _next_probe = 0, _link_seen = 0;
  bool detect_hdz(const Bank &b, double hz);
  int begin_watch_hdz();        // DSP thread: a new HDZero watch, before its tune
  void watch_hdz(Bank &b);
  void tick_hdz(double dt);      // DSP thread, once a second
  void log_status_hdz();         // under _m
  void status_hdz(std::ostream &o);  // under _m: "video", "link" and the pipeline's numbers
  WatchNow now_hdz();
  void resample_b_loop();
  void gain_bank();  // DSP thread: the level of the bank in _hiq, and the gain that follows it
  void frontend_loop();
  void equalize_loop();
  void decode_hdz_loop();
  // equalizer thread: a frame's picture stream so far, its rows row0 <= r < row1 new (all of them, or a strip) -> decode queue
  void on_cells(const uint8_t *cells, size_t n, int row0, int row1);
  void scan_hdz(Bank &b);
  void scan_hdz_done();

  // latency: when the bank a block came from arrived, was taken by the DSP thread, and when what was made of it
  // was queued for the front end, the equalizer, the decode thread
  using Stamps = std::array<Clock::time_point, 5>;
  // front-end thread: 27 or 17 MS/s blocks from the DSP thread's resampler, one per bank
  struct FBlock {
    std::vector<std::complex<float>> y, y_b;  // y_b: antenna B, the same length (empty with one antenna)
    std::vector<int16_t> iq_b;                // antenna B's bank, on its way to its resampler (_bq only)
    uint64_t watch;  // which watch it belongs to (a new one builds a new front end)
    hdz::Format format;
    double shift;    // where the carrier was before the resampler moved it to 0 Hz (the front end's offset)
    Stamps ts;
  };
  static constexpr size_t kFrontEndQueue = 256;  // ~50 ms
  std::thread _frontend;
  std::mutex _fqm;
  std::condition_variable _fqcv;
  std::deque<FBlock> _fq;
  std::vector<std::vector<std::complex<float>>> _fpool;
  void recycle(FBlock &f);  // its buffers back to _fpool (under _fqm)
  void queue_block(FBlock &blk);  // to the front end (drops the oldest when its queue is full)
  std::atomic<int> _pin{-1};  // set_pin
  std::atomic<uint64_t> _fdropped{0}, _repins{0};  // _repins: times Android moved the front end off its core
  double _fload = 0;  // under _m

  // equalizer thread: the front end's symbols, one batch per block, with the front end that made them
  struct EBatch {
    std::shared_ptr<hdz::FrontEnd> fe;
    std::vector<hdz::EqIn> syms;
    uint64_t watch;
    bool gap;  // batches before this one were dropped: the frame in progress is lost
    Stamps ts;
  };
  static constexpr size_t kEqQueue = 256;  // ~50 ms, about 5 symbols (43 kB) each
  std::thread _equalizer;
  std::mutex _eqm;
  std::condition_variable _eqcv;
  std::deque<EBatch> _eq;
  std::vector<std::vector<hdz::EqIn>> _epool;
  std::atomic<uint64_t> _edropped{0};
  double _eload = 0;  // under _m
  uint64_t _eq_watch = 0;
  const hdz::PictureLayout *_eq_layout = nullptr;
  Stamps _eq_ts{};    // equalizer thread: the batch in hand's

  // decode thread (and the helper it starts): picture streams from the equalizer, one per frame, or per strip of it
  struct HFrame {
    std::vector<uint8_t> cells;
    Stamps ts;
    uint64_t watch;
    const hdz::PictureLayout *layout;
    int row0, row1;  // the picture rows to decode of it
  };
  static constexpr size_t kDecodeQueue = 4;  // frames (in strips: as many rows)
  std::thread _hdecoder;
  std::mutex _hdqm;
  std::condition_variable _hdqcv;
  std::deque<HFrame> _hdq;
  std::vector<std::vector<uint8_t>> _hdpool;
  std::atomic<uint64_t> _decoded{0};
  std::atomic<int64_t> _last_frame_ms{-1};  // when the decoder last finished a frame; -1 before the first of a watch
  double _hdload = 0;  // under _m: the decode thread's share of time on frames (the helper is busy about as long)
  // latency, the last second's means (under _m): usb_q, resample, front_end, equalize, decode_q, decode, frame
  float _hlat[7] = {};

  // DSP-thread state
  std::unique_ptr<hdz::Resampler> _rs;
  bool _two = false;   // this watch runs both antennas through the decoder (Combine)
  bool _best = false;  // this watch runs one at a time (Best): _sel picks, from what the front end reads
  hdz::AntennaSelect _sel;
  std::atomic<bool> _fe_locked{false};  // front-end thread writes after every block: its lock, and the antenna
  std::atomic<float> _fe_reading{0};    // in use's signal over noise, dB
  hdz::FrontEnd::FrameFn _on_cells;  // used by the equalizer thread
  std::atomic<uint64_t> _watch_id{0};
  double _rs_shift = 0;
  // Where the watch starts looking is the band's measured middle, not the channel's number (centre.h). DSP thread
  // only. _ctr_adj: Hz added to the bank's shift; _ctr_t: when the last reading ended, ms; _ctr_try: readings
  // since the picture was last good (each starts a little elsewhere).
  std::unique_ptr<hdz::CentreEstimate> _ce;
  double _ctr_adj = 0;
  int64_t _ctr_t = 0;
  int _ctr_try = 0;
  // KP_SPECTRUM in the environment: ten spectra a second of the watched samples to stderr, one JSON line each
  // (tools/viewer reads them). DSP thread only.
  std::unique_ptr<hdz::CentreEstimate> _spec;
  int64_t _spec_t = 0;
  int _spec_on = -1;
  std::vector<int16_t> _hiq;    // the bank as int16 I, Q (LA value x 16, as .cs16 recordings)
  std::vector<int16_t> _hiq_b;  // antenna B's
  // antenna B's resampler: a thread between the DSP thread and the front end's queue. Blocks come with antenna A
  // done and B's bank beside it. The DSP thread waits when this queue is full, it never drops: the two resamplers
  // must see the same banks to stay in step (what is lost then is lost before both, in the bank queue).
  static constexpr size_t kBQueue = 16;  // ~3 ms
  std::thread _dsp_b;
  std::mutex _bm;
  std::condition_variable _bcv;
  std::deque<FBlock> _bq;
  std::vector<std::vector<int16_t>> _bpool;
  bool _b_quit = false;                // under _bm
  double _b_busy_s = 0, _load_b = 0;   // under _bm; under _m
  double _b_cpu_s = 0;                 // under _bm: the cpu time that thread has had
  double _cpu_b_t0 = 0;                // DSP thread: _b_cpu_s a second ago
  double _lv_power = 0, _lv_power_b = 0;  // sum of I^2 + Q^2 over the stretch so far, each antenna
  int _lv_banks = 0;
  // scan
  std::vector<int16_t> _hcap;
  bool _scan_best = false;
  double _cap_shift = 0;
  // status
  double _cpu_b = 0, _fcpu = 0, _ecpu = 0, _hdcpu = 0;  // under _m
  hdz::Status _vstat{};  // under _m
  hdz::Osd _osd{};       // under _m: the watched front end's, copied by the equalizer thread
  uint32_t _osd_gen = 0; // under _m
  float _hfps = 0;       // under _m
#endif
};

int64_t now_ms();
// For the radio's own files:
constexpr double kFs = 40e6;
constexpr int kSettleBanks = 40;  // ~8 ms after a retune
double thread_cpu_s();  // cpu time this thread has had: against the wall clock it tells a slow path from not running
// Raise this thread's priority (the USB stream thread must never miss a chip deadline; the DSP thread must keep
// up). Best effort: logs what the OS allowed.
void boost_thread(const char *what, int nice = -10);

}  // namespace kp
