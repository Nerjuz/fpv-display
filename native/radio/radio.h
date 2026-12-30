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

#include "analog_decoder.h"
#include "combine.h"
#include "blind_spot_repair.h"
#include "live_snr.h"
#include "analog_gain.h"
#include "picture_grade.h"
#include "stabilize.h"
#include "rules.h"
#include "spectrum.h"

#ifndef KP_HDZ
#define KP_HDZ 1
#endif
#if KP_HDZ
#include "hdz.h"
#include "band.h"
#include "frontend.h"
#include "mode.h"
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
  // raw: each analog frame as the decoder gave it, ahead of Stabilize: what a recording takes (its notes are of that picture)
  explicit Radio(FrameSink frames, FrameSink raw = {});
  ~Radio();
  Radio(const Radio &) = delete;
  Radio &operator=(const Radio &) = delete;

  // fd >= 0: the adapter behind this usbfs fd (Android); fd < 0: the first 8812BU on the bus (desktop).
  // Blocking (~5 s chip bring-up). Throws std::exception with a user-presentable message.
  void open(int fd);
  void close();
  bool is_open() const;
  bool superspeed() const;

  // Scan the systems asked for (kAnalog, kHdz or kBoth; HDZero's channels first, then the analog sweep), then
  // watch (rules.h next_watch): the pilot at prefer_hz / prefer_kind if listed (prefer_hz 0: what is being
  // watched), else the best seen in this scan, else prefer_hz anyway, else idle. The list keeps what earlier
  // scans found, except that pilot when a whole scan of its system no longer sees it (rules.h drop_gone): then
  // it is dropped and not watched.
  void scan(int systems = kBoth, double prefer_hz = 0, Kind prefer_kind = Kind::Analog);
  // The looping scan (the Android apps): pass after pass over the bands, nothing watched, each pass's spectrum into
  // the band picture (spectrum_json). A pass is the low band when low_band, else the common bands; only that band's
  // pilots are listed (rules.h drop_other_band), and after each pass those it did not see are dropped (drop_unseen).
  // Called for the other band while one runs: it starts there at once; for the same band: nothing changes. scan(),
  // watch() and stop_scan() end it.
  void survey(bool low_band);
  // Tune to hz and decode it as `kind`. Needs no scan and nothing has to be there.
  void watch(double hz, Kind kind = Kind::Analog);
  void stream_test(int rate_sel, double seconds);
  void idle();
  // End a scan now: watch what it has found so far (as when it finishes), else idle. A looping scan: idle, the list
  // and the band picture kept. No-op outside a scan.
  void stop_scan();
  // Analog: the rate watch uses (2 = 20 MS/s, the default; 1 = 40 MS/s, the chip tuned beside the carrier: rules.h
  // analog_centre; 20 all the same on USB 2; 3 = 10 MS/s, the chip's 10 MHz channel; kRateAuto = Auto, rules.h
  // AutoRate: 40, down while the link drops data). Takes effect on the next watch(). A change starts Auto at 40 again.
  // HDZero sets its rate from the format.
  void set_watch_rate(int rate_sel);
  // Web multi-window: while on, every stream is 10 MS/s (rate_sel 3): open, idle, every watch whatever set_watch_rate
  // says, and the scan, which steps through narrow_scan_plan of the standard channels (of the
  // band scanned) instead of 40 MHz spans. From the next open, watch or scan pass; an idle stream retunes at once. Off (the
  // default): as before.
  void set_narrow(bool on);
  // Gain from the next tune on. >= kGainAuto (the default): each system's own way, analog one of three rungs, 30 dB
  // for a weak signal, 15 or 0 for one that would reach the receiver's ceiling (analog_gain.h AnalogGain, fpvDROID's;
  // a scan and the stream test at kGainScan), HDZero following the signal level from kGainStart (rules.h
  // GainControl); the chip's AGC steps upset both. 0 .. 49: fixed, dB, both systems. < 0: the chip's AGC for both
  // (debug).
  static constexpr double kGainAuto = 999, kGainStart = 12, kGainScan = 15;
  void set_gain(double db);
  // Low latency: the picture goes to the FrameSink in strips as it is decoded (Frame::y0, y1: analog 32 field
  // lines at a time, PictureOpts::strips; HDZero kHdzStripRows picture rows), from the next field or frame on.
  // For a sink that puts a strip on the screen at once: through a queue that shows every picture in turn it only costs.
  void set_strips(bool on) { _strips = on; }
  // Each field comes with what the decoder knows of its parts (Frame::notes), from the next field on.
  void set_notes(bool on) { _notes = on; }
  // Nobody sees the picture: the watch goes on, with its stream, but nothing is decoded. The status says that nothing is
  // locked. Off again: a new decoder, a picture within half a second.
  void set_rest(bool on) { _rest = on; }
  // Stabilize: a shaking picture (a camera fixed to a wing or a ground vehicle) steadied from the picture alone
  // (dsp/stabilize.h), from the next field on. It needs whole fields: no strips while it is on, so the latency's
  // `field` stage is a whole field's again, and `decode` grows by the stabilizer's time.
  void set_stabilize(bool on) { _stabilize = on; }
  // Weak signal boost, at every rate fpvDROID's three (AnalogDecoder): the carrier followed ahead of the discriminator
  // while the channel filter is in, lines torn by interference held from the picture before, and the noise filter; and
  // our repair of black and white dots (dsp/clicks.h). The decoder starts again when this changes.
  void set_ridge(bool on) { _ridge = on; }
  // The picture's brightness, contrast and saturation, -100 to 100 each (PictureOpts), from the next block on.
  void set_look(int brightness, int contrast, int saturation) {
    const auto held = [](int v) { return static_cast<int8_t>(v < -100 ? -100 : v > 100 ? 100 : v); };
    _brightness = held(brightness), _contrast = held(contrast), _saturation = held(saturation);
  }
  // Analog: the adapter's DC filter undone on the watched stream (Blind spot repair: blind_spot_repair.h), on by
  // default. Debug: off to see the picture without it. Takes effect with the next samples.
  void set_blind_spot_repair(bool on) { _repair.set_wanted(on); }
  // HDZero: how many picture rows a strip has, from the next frame on. kHdzStripRows unless said: 80 lines, 1.9 ms
  // of picture, 9 strips a frame.
  static constexpr int kHdzStripRows = 10;
  // HDZero picture grade lines (picture_grade.h: poor past the first, ok again past the second), by the share of
  // 8 x 8 halves damaged (blocks.h).
  // shortcut: first guess from recordings, confirm in the air
  static constexpr float kPoorDamaged = 0.45f, kOkDamaged = 0.30f;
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
  //   demod    that bank through unpack, combine, its wait for the demod thread and demod (measured)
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
  //            compositor's take to lit, as measured on one headset; estimates); 0, and not in "latency", where it is not known (the phone
  //            compositor's queue)
  // Not in it: the camera and the transmitter, the adapter and USB before a bank arrives (a bank is 0.2 ms).
  void note_display(double ms) { _display_ms = static_cast<float>(ms); }
  void note_screen(double ms) { _screen_ms = static_cast<float>(ms); }
  // For the UI (polled). "watch" (while watching) has the same keys for both systems; the rest is each
  // system's own detail under its own names. watch.locked means a picture is coming: the decoder is locked and
  // delivered frames in the last second ("video".locked is the decoder's own flag, which HDZero's front end
  // also raises, half a second at a time, on a transmitter a channel away).
  // ("passes": the looping scan's finished passes, while it runs and after its stop.)
  std::string status_json();
  // The band picture lo..hi: {"first_mhz":F,"bin_mhz":0.5,"at_mhz":F,"db":[F|null,...]}, dB over the floor (null: not
  // seen), at_mhz the hardware centre of the scan step being taken (0: not scanning).
  std::string spectrum_json(double lo_hz, double hi_hz);
  std::vector<Pilot> pilots();
  // The picture with this number (status "pilots", "pic"), kSnapWidth x kSnapHeight RGBA (dsp/snapshot.h); empty when
  // no listed pilot has it any more.
  std::vector<uint8_t> snapshot(uint64_t id);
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
    double gain_db;       // the gain the chip took it at (wifi-sdr's stamp, BankMeta::gain_db; < 0: not known)
    Clock::time_point t;  // when it arrived
  };
  struct ScanStep {
    Kind kind;
    double hz;         // what to tune to: analog the centre of a 40 MHz span (narrow: 10 MHz), HDZero the carrier
    const char *name;  // HDZero: the channel
    std::vector<double> carriers;  // narrow analog: the standard channels it covers (empty: 40 MS/s step, filler, or HDZero)
  };

  // ---- shared (radio.cpp) ----
  void dsp_loop();
  void on_bank(const uint8_t *b, size_t n, uint64_t seq, uint32_t gen, double fs, double centre, double shift,
               double gain_db);
  void tune(double hz, int rate_sel, Kind kind);
  void handle_scan(Bank &b);
  void plan_pass();  // _plan: one pass's steps, from step 0
  // The step in hand is done capturing: start the retune to the one after it (a looping scan's last step: the next
  // pass's first). True when it was its pass's last.
  bool scan_next();
  // A step's sightings into the list; after a pass's last step (last), what next.
  void scan_found(std::vector<Pilot> found, bool last);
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
    bool poor;          // locked, and the picture grade says it is hard to fly on (the apps' edges)
  };
  uint64_t drops() const;  // every queue's, since open()

  FrameSink _frames, _raw;
  std::unique_ptr<wsdr::Receiver> _rx;
  int _fd = -1;                        // what open() was given, for reopen()
  std::mutex _rxm;                     // reopen() against close(): the receiver is not theirs at once
  std::atomic<uint64_t> _reopens{0};
  mutable std::mutex _m;  // mode, pilots, status fields below
  Mode _mode = Mode::Idle;
  uint64_t _mode_epoch = 0;  // bumped on every mode change; the DSP thread restarts its state
  double _watch_hz = 0, _req_hz = 0;
  double _req_centre = 0;  // tune(): the chip's centre where it was put beside the carrier (0: the nearest, as ever)
  Kind _watch_kind = Kind::Analog;
  int _req_rate = 1;
  int _scan_systems = kBoth;
  double _resume_hz = 0;
  Kind _resume_kind = Kind::Analog;
  double _gain_db = kGainAuto;
  double _gain_now = -1, _gain_max = 0;  // status: the gain in use (-1: the chip's AGC); the receiver's range
  Diversity _div_req = Diversity::One;  // set_diversity
  int _paths = 1;                       // what the adapter has
  std::atomic<double> _beside{0};       // tune(): the carrier from the frequency the chip was asked for (Hz)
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
  bool _loop = false;                     // survey(): a looping scan
  ScanBand _scan_band = ScanBand::Both;   // what its pass goes over (scan(): both)
  uint64_t _passes = 0;                   // the looping scan's finished passes
  double _at_hz = 0;                      // the hardware centre of the scan step being taken
  BandMap _band{5300e6, 6000e6, 0.5e6};   // every scan step's spectrum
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
  std::atomic<bool> _notes{false};    // set_notes
  std::atomic<bool> _rest{false};     // set_rest
  std::atomic<bool> _stabilize{false};  // set_stabilize
  std::atomic<bool> _ridge{false};      // set_ridge
  std::atomic<int8_t> _brightness{0}, _contrast{0}, _saturation{0};  // set_look
  PictureOpts picture_opts(bool boost) const;  // the switches as they are set now; boost: Weak signal boost
  std::atomic<bool> _narrow{false};     // set_narrow
  Stabilizer _steady;                 // decode thread
  bool _steady_on = false;            // ... its last field was steadied
  std::atomic<bool> _picture_poor{false};  // the watched system's PictureGrade or TornGrade, as its decode thread last set it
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
  AnalogGain _again;         // an analog watch's gain on Auto (tune() reads its pick too) ...
  LevelReading _level;       // ... the watched stream's size, as its banks give it
  double _again_hz = 0;      // the carrier those are of
  bool _again_held = false;  // held at the top rung: 40 MS/s with the carrier off the stream's centre
  BlindSpotRepair _repair;   // analog: the adapter's DC filter undone, ahead of the combiner (DSP thread)
  // scan
  std::vector<ScanStep> _plan;
  int _scan_rate = 1;  // the pass's rate_sel: 1, or 3 when narrow (plan_pass)
  size_t _step = 0;
  int _settle = 0;
  uint64_t _cap_last_seq = 0;
  uint64_t _watch_seq = 0;  // the last bank the watch in hand took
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
  void auto_step(double hz);     // DSP thread: Auto stepped down: log it and watch on at its rate
  void place_narrow(double hz);  // DSP thread: a 10 MS/s watch's chip moved where the video lies, at most twice
  void measure_snr(const Bank &b, bool half);  // DSP thread: from the bank as combined, in _half or in _iq
  void watch_gain_analog(const Bank &b);  // DSP thread: Auto gain, from the bank just unpacked
  void scan_analog(Bank &b);
  void scan_analog_done();
  void unpack(const Bank &b, std::vector<cf> &out, std::vector<cf> *out_b = nullptr);

  int _watch_rate = 2;
  AutoRate _auto;  // the rate Auto has come down to, until open() / a set_watch_rate() change
  // A 10 MS/s watch (place_narrow): the chip's centre a placement chose (Hz; 0: none yet, tune() places it by the
  // scan's hump or the carrier); whether the spectrum and the picture's levels have had their say in this watch.
  double _narrow_centre = 0;
  bool _placed_spectrum = false, _placed_lock = false;
  int64_t _place_t_ms = 0;
  float _ant_snr[2] = {};    // each antenna's carrier over noise as the combiner sees it, dB
  // Three threads for a watch, as fpvDROID has them (its analog_watch.h): the DSP thread makes one stream of the
  // antennas, the demod thread takes that through the decoder's first half (AnalogDecoder::demod), the decode thread
  // makes the pictures. One core does not do any two of them on every signal: MEASURED on a Quest 3S at 1.65 GHz, 40 MS/s, a
  // weak signal with Weak signal boost on, combining 310 ms a second of signal and demodulating 832.
  struct MBlock {
    std::shared_ptr<AnalogDecoder> fe;
    std::vector<cf> iq;            // a bank of the stream, the antennas combined
    // ... or (n > 0) its n samples in 16-bit floats, every I and then every Q (AnalogDecoder::demod_halves)
    std::vector<uint16_t> half;
    size_t n = 0;
    float usb_q_ms;                // its wait for the DSP thread
    Clock::time_point t_in;        // when the DSP thread took it
    double span = 0;               // s of the stream it holds ...
    Missing lost;                  // ... and what is missing ahead of it
  };
  void demod_analog_loop();
  std::thread _demod;
  std::mutex _mqm;
  std::condition_variable _mqcv;
  std::deque<MBlock> _mq;
  std::vector<std::vector<cf>> _mpool;
  std::vector<std::vector<uint16_t>> _hpool;  // (MBlock::half's)
  // the bank in hand where it is combined in 16-bit floats (watch_analog): each antenna's I and Q as the ADC's
  // integers, and the stream
  std::vector<int16_t> _x16[4];
  std::vector<uint16_t> _half;
  std::atomic<uint64_t> _mdropped{0};  // demod queue drops
  double _mload = 0, _mcpu = 0;        // under _m
  struct DBlock {
    std::shared_ptr<AnalogDecoder> fe;
    AnalogDecoder::Block b;
    float usb_q_ms, demod_ms;      // its bank's wait for the DSP thread; from there to the end of its demod
    Clock::time_point t_done;      // when the demod thread queued it
    double span = 0;               // s of the stream it holds ...
    Missing lost = {};             // ... and what this queue let go of ahead of it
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
  std::vector<AnalogDecoder::Block> _dpool;  // (for their storage)
  std::atomic<uint64_t> _ddropped{0};  // decode queue drops, either system's
  double _dload = 0, _dcpu = 0;        // under _m
  // DSP-thread state
  std::shared_ptr<AnalogDecoder> _fe;
  LiveSnr _live_snr;   // of the watched carrier
  float _snr_db = -1;  // < 0: none yet (under _m)
  double _fe_fs = 0, _fe_shift = 0;
  bool _fe_ridge = false;               // ... and was made with Weak signal boost
  std::vector<cf> _iq, _iq_b;           // the bank in hand; antenna B's (two antennas)
  std::unique_ptr<Combiner> _combiner;  // two antennas: built with the decoder
  // scan
  std::vector<std::complex<int16_t>> _cap;
  size_t _cap_need = 0;
  uint64_t _pilot_id = 0, _pic_id = 0;  // the last pilot's and picture's number
  std::vector<Hump> _humps;  // this step's candidates (from the first kPsdSpan of the capture)
  // video stats for status
  DecoderStats _vstats;
  std::weak_ptr<AnalogDecoder> _vstats_fe;  // the decoder _vstats are from (a 10 MS/s move builds a new one)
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
  // The band the watch's front end is built for (dsp/hdz/band.h): the wide one, until the samples show the narrow
  // (540p60) while there is no lock. Written by the DSP thread. The mode inside the band is the front end's business.
  std::atomic<hdz::Band> _hdz_band{hdz::Band::Wide};
  hdz::BandProbe _probe;  // DSP thread
  bool detect_hdz();      // DSP thread: true when the band changed (the bank in hand is of the watch before)
  int begin_watch_hdz();        // DSP thread: a new HDZero watch, before its tune
  void watch_hdz(Bank &b);
  void tick_hdz(double dt);      // DSP thread, once a second
  void log_status_hdz();         // under _m
  void status_hdz(std::ostream &o);  // under _m: "video", "link" and the pipeline's numbers
  WatchNow now_hdz();
  void resample_b_loop();
  void gain_bank(const Bank &b);  // DSP thread: the level of the bank in _hiq, and the gain that follows it
  void frontend_loop();
  void equalize_loop();
  void decode_hdz_loop();
  // equalizer thread: a frame's picture stream so far, its rows row0 <= r < row1 new (all of them, or a strip) -> decode queue
  void on_cells(const uint8_t *cells, size_t n, const hdz::Mode &mode, int row0, int row1);
  void scan_hdz(Bank &b);
  void scan_hdz_done();

  // latency: when the bank a block came from arrived, was taken by the DSP thread, and when what was made of it
  // was queued for the front end, the equalizer, the decode thread
  using Stamps = std::array<Clock::time_point, 5>;
  double _level_rms = 0;              // status: the level of the last stretch
  double _level_a = 0, _level_b = 0;  // each antenna's (two antennas; _level_rms is the larger)
  // front-end thread: 27 or 17 MS/s blocks from the DSP thread's resampler, one per bank
  struct FBlock {
    std::vector<std::complex<float>> y, y_b;  // y_b: antenna B, the same length (empty with one antenna)
    std::vector<int16_t> iq_b;                // antenna B's bank, on its way to its resampler (_bq only)
    uint64_t watch;  // which watch it belongs to (a new one builds a new front end)
    hdz::Band band;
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
  Stamps _eq_ts{};    // equalizer thread: the batch in hand's

  // decode thread (and the helper it starts): picture streams from the equalizer, one per frame, or per strip of it
  struct HFrame {
    std::vector<uint8_t> cells;
    Stamps ts;
    uint64_t watch;
    const hdz::Mode *mode;  // (mode.h's own: they stay)
    int row0, row1;  // the picture rows the cells are of: from row0's first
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
  bool _lv_off = false;  // a bank of the stretch so far was not taken at the gain in use (its stamp)
  // scan
  std::vector<int16_t> _hcap;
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
constexpr double kSettleS = 40 * 8192 / 40e6;  // after a retune: 40 banks at 40 MS/s, 10 at 10
double thread_cpu_s();  // cpu time this thread has had: against the wall clock it tells a slow path from not running
// Raise this thread's priority (the USB stream thread must never miss a chip deadline; the DSP thread must keep
// up). Best effort: logs what the OS allowed.
void boost_thread(const char *what, int nice = -10);

}  // namespace kp
