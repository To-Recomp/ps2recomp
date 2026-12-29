// SPDX-License-Identifier: GPL-3.0-or-later
// CD-ROM controller (psx-spx "CDROM Drive"): the host register bank, the command set with its first/second responses, the drive
// (seek, read, play, XA-ADPCM and CD-DA audio) and the timing of all of it against the CPU cycle counter.
#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <atomic>
#include <map>
#include <mutex>

#include "cdrom_disc.hpp"
#include "cdrom_xa.hpp"
#include "ps1rt/machine.hpp"

namespace ps1rt {
namespace {

// Cycle counts are CPU cycles (33.8688 MHz). Command latencies are the averages measured on a real unit (psx-spx "Response Timings").
constexpr u64 kExecDelay = 3000;           // command written -> command executes (BUSYSTS high for this long)
constexpr u64 kAckLatency = 0xc4e1;        // command written -> first response (Nop)
constexpr u64 kInitLatency = 0x13cce;      // Init / ReadTOC first response
constexpr u64 kGetIdDelay = 0x4a00;        // first -> second response of GetID, Init
constexpr u64 kPause1x = 0x21181c, kPause2x = 0x10bd93, kPauseIdle = 0x1df2;
constexpr u64 kStop1x = 0xd38aca, kStop2x = 0x18a6076, kStopIdle = 0x1d7b;
constexpr u64 kRedeliver = 1500;           // INT acknowledged -> next queued interrupt
constexpr u64 kSpinUp = 0x800000;          // motor off -> up to speed [INFERENCE: real spin-up is about a second]
constexpr u64 kSeekBase = 0x10000;         // [INFERENCE] seek time: a fixed settle time plus a per-sector travel cost, capped
constexpr u64 kSeekPerSector = 48;
constexpr u64 kSeekMax = 0x1c00000;
constexpr u64 kReadTocDelay = kCpuHz;      // about one second
constexpr u32 kSector1x = kCpuHz / 75;     // exact INT1 rate: SystemClock*930h/4/44100 (single speed)
constexpr u32 kFastStep = 10;              // sectors skipped per step in Forward / Backward

constexpr u8 kStatError = 0x01, kStatMotor = 0x02, kStatSeekErr = 0x04, kStatIdErr = 0x08, kStatShell = 0x10, kStatRead = 0x20,
             kStatSeek = 0x40, kStatPlay = 0x80;

bool is_bcd(u8 v) { return (v & 0x0f) < 10 && (v >> 4) < 10; }
u8 bcd(u32 v) { return static_cast<u8>(((v / 10) << 4) | (v % 10)); }
u32 unbcd(u8 v) { return (v >> 4) * 10u + (v & 15u); }

struct Resp {
  u8 type = 3;  // interrupt number 1..5
  u8 n = 0;
  u8 b[16] = {};
};
Resp mk(u8 type, std::initializer_list<u8> v) {
  Resp r;
  r.type = type;
  for (u8 x : v) r.b[r.n++] = x;
  return r;
}

enum class Act : u8 { Idle, Read, Play };
enum class Sec : u8 { Block, Drop, Free };  // does a pending second response hold back the next command / get dropped by it

}  // namespace

struct Cdrom::Impl {
  explicit Impl(Machine& machine) : m(machine) {}

  Machine& m;
  Disc disc;
  char region = 0;

  // ---- host interface ----
  u8 index = 0;
  u8 int_enable = 0x1f;
  u8 int_flag = 0;
  bool line = false;
  u8 param[16] = {};
  int nparam = 0;
  Resp cur_resp;
  u32 resp_rd = 0, resp_total = 0;
  bool cmd_pending = false;
  u8 cmd_byte = 0;
  bool bfrd = false;
  std::vector<u8> cur_sec = std::vector<u8>(kSectorRaw), data = std::vector<u8>(0x924), sm_buf = std::vector<u8>(0x900);
  bool cur_valid = false;
  u32 cur_lba = 0, data_size = 0x800, data_pos = 0, pad_pos = 0, dma_bytes = 0, sm_pos = 0;
  bool bfwr = false;
  u8 sm_ci = 0;
  DmaNote dma_note;

  // ---- queued interrupts ----
  std::deque<Resp> waiting;  // responses due while another interrupt was still pending: delivered in order after acknowledge
  bool pend = false;         // one undelivered INT1 (the controller cannot hold more than one)
  Resp pend_resp;
  bool pend_has_sec = false;
  std::vector<u8> pend_sec = std::vector<u8>(kSectorRaw);
  int first_pending = 0, block_count = 0;
  bool drop_pending = false, init_pending = false;
  u64 drop_gen = 0;

  // ---- drive ----
  bool motor = false, seek_err = false, id_err = false, shell = false, disc_absent = false;
  u64 spin_done = 0;  // a disc just inserted: until this cycle the motor is still spinning up (status without the motor bit, disc commands fail)
  bool spinning() const { return now < spin_done; }
  bool seeking = false;
  Act act = Act::Idle;
  u8 mode = 0, filter_file = 0, filter_chan = 0;
  bool muted = false;
  u32 pos = kLeadIn;  // absolute frame of the next sector the head reads
  u32 last_pos = kLeadIn;
  bool have_last = false;
  u32 setloc = 0;
  bool setloc_pending = false;
  int ff_dir = 0;
  u8 play_track = 1;
  u8 last_hdr[8] = {};
  bool last_hdr_valid = false;
  u64 stream_gen = 0;

  // ---- time ----
  u64 t = 0, now = 0;
  // What happens at a given cycle. Plain data (never a closure) so that the schedule can be saved with the rest of the machine.
  enum class Effect : u8 { None, MotorOn, InitDone, MotorOff, MotorOffSeekErr };
  struct Ev {
    enum Kind : u8 { First, Second, Seek, Sector, TryExec, Flush } kind = First;
    Sec sec = Sec::Block;       // Second: how it holds back / is dropped by a command
    Effect effect = Effect::None;
    bool use_stat = false;      // Second: the first byte of the response is stat() | stat_or when it is delivered
    u8 stat_or = 0, what = 0;   // Seek: the Act the head ends up in
    u64 gen = 0;                // Second (Drop): drop_gen; Seek, Sector: stream_gen
    u64 when = 0;               // Sector: the time of that sector
    u32 target = 0;             // Seek
    Resp r;
  };
  std::multimap<u64, Ev> events;

  // ---- audio ----
  struct AF {
    s16 l, r;
    bool xa;
  };
  std::mutex amx;  // guards the ring and the volume registers: audio_frame runs on the audio thread
  std::vector<AF> ring = std::vector<AF>(1u << 16);
  u32 ring_head = 0, ring_count = 0;
  std::atomic<u32> xa_count{0};  // read by the register file without the lock
  u8 atv_new[4] = {0x80, 0, 0x80, 0}, atv[4] = {0x80, 0, 0x80, 0};
  bool adp_mute = false;
  xa::Decoder xdec;
  xa::Resampler xrs;
  std::vector<s16> xl, xr;
  std::vector<xa::Frame> xout;

  // ------------------------------------------------------------------------------------------------------------------------------
  void at(u64 when, Ev ev) { events.emplace(when, std::move(ev)); }
  void at_simple(u64 when, Ev::Kind kind) {
    Ev e;
    e.kind = kind;
    at(when, e);
  }
  void fire(const Ev& e) {
    switch (e.kind) {
      case Ev::First:
        --first_pending;
        post(e.r);
        break;
      case Ev::Second: {
        if (e.sec == Sec::Drop) {
          if (e.gen != drop_gen) return;
          drop_pending = false;
        }
        if (e.sec == Sec::Block) --block_count;
        switch (e.effect) {
          case Effect::None: break;
          case Effect::MotorOn: motor = true; break;
          case Effect::InitDone: init_pending = false; break;
          case Effect::MotorOff: motor = false; break;
          case Effect::MotorOffSeekErr: motor = false; seek_err = true; break;
        }
        Resp r = e.r;
        if (e.use_stat) r.b[0] = static_cast<u8>(stat() | e.stat_or);
        post(r);
        break;
      }
      case Ev::Seek:
        if (e.gen != stream_gen) return;
        seeking = false;
        pos = e.target;
        if (static_cast<Act>(e.what) == Act::Idle) have_last = false;  // a seek leaves the head ON the target: a following ReadN starts there
        load_header(e.target);
        break;
      case Ev::Sector: sector_tick(e.when, e.gen); break;
      case Ev::TryExec: try_exec(); break;
      case Ev::Flush: flush(); break;
    }
  }
  u64 period() const { return (mode & 0x80) ? kSector1x / 2 : kSector1x; }

  u8 stat() const {
    u8 s = 0;
    if (motor && !spinning()) s |= kStatMotor;
    if (seek_err) s |= kStatSeekErr;
    if (id_err) s |= kStatIdErr;
    if (shell) s |= kStatShell;
    if (seeking) s |= kStatSeek;
    else if (act == Act::Read) s |= kStatRead;
    else if (act == Act::Play) s |= kStatPlay;
    return s;
  }
  Resp err(u8 code) const { return mk(5, {static_cast<u8>(stat() | kStatError), code}); }

  void update_line() {
    const bool l = (int_flag & int_enable & 7) != 0;
    if (l && !line) m.raise(Irq::Cdrom);
    line = l;
  }

  void deliver(const Resp& r) {
    static const char* trace_env = std::getenv("PS1RT_TRACE_IO");
    if (trace_env && std::strstr(trace_env, "cdrom")) {
      std::fprintf(stderr, "[cd] cycle %llu INT%u:", static_cast<unsigned long long>(now), static_cast<unsigned>(r.type));
      for (u32 i = 0; i < r.n; ++i) std::fprintf(stderr, " %02x", r.b[i]);
      std::fprintf(stderr, "\n");
    }
    cur_resp = r;
    resp_rd = 0;
    resp_total = r.n;
    int_flag = r.type;
    update_line();
  }
  void post(const Resp& r) {
    if (int_flag == 0 && waiting.empty()) deliver(r);
    else waiting.push_back(r);
  }
  // INT1: a sector (data) or a play report. Only one may wait; a newer one replaces it (the older sector is lost, as on the hardware).
  void post_int1(const Resp& r, const u8* sec, u32 lba) {
    if (int_flag == 0 && waiting.empty()) {
      if (sec) {
        std::memcpy(cur_sec.data(), sec, kSectorRaw);
        cur_valid = true;
        cur_lba = lba;
      }
      deliver(r);
    } else {
      pend = true;
      pend_resp = r;
      pend_has_sec = sec != nullptr;
      if (sec) {
        std::memcpy(pend_sec.data(), sec, kSectorRaw);
        pend_lba = lba;
      }
    }
  }
  u32 pend_lba = 0;

  void flush() {
    if (int_flag == 0) {
      if (!waiting.empty()) {
        const Resp r = waiting.front();
        waiting.pop_front();
        deliver(r);
      } else if (pend) {
        pend = false;
        if (pend_has_sec) {
          std::memcpy(cur_sec.data(), pend_sec.data(), kSectorRaw);
          cur_valid = true;
          cur_lba = pend_lba;
        }
        deliver(pend_resp);
      }
    }
    release();
  }

  void first(const Resp& r, u64 latency = kAckLatency) {
    ++first_pending;
    Ev e;
    e.kind = Ev::First;
    e.r = r;
    at(t + latency - kExecDelay, e);
  }
  u64 first_due(u64 latency = kAckLatency) const { return t + latency - kExecDelay; }
  // A second response `r`, delivered at `due`; `effect` happens just before. With `use_stat` its first byte is the drive status of that moment
  // OR `stat_or` (r.b[0] is then ignored).
  void second(Sec kind, u64 due, const Resp& r, Effect effect = Effect::None, bool use_stat = false, u8 stat_or = 0) {
    if (kind == Sec::Block) ++block_count;
    if (kind == Sec::Drop) drop_pending = true;
    Ev e;
    e.kind = Ev::Second;
    e.sec = kind;
    e.gen = drop_gen;
    e.effect = effect;
    e.use_stat = use_stat;
    e.stat_or = stat_or;
    e.r = r;
    at(due, e);
  }
  // A response whose first byte is the status at delivery time (| `stat_or`), followed by `rest`.
  static Resp lazy(u8 type, std::initializer_list<u8> rest) {
    Resp r;
    r.type = type;
    r.b[r.n++] = 0;
    for (u8 x : rest) r.b[r.n++] = x;
    return r;
  }

  // ------------------------------------------------------------------------------------------------------------------------------
  // Disc geometry helpers.
  u32 msf_abs(u8 m_, u8 s, u8 f) const { return (unbcd(m_) * 60 + unbcd(s)) * 75 + unbcd(f); }
  static void put_msf(u8* p, u32 frames) {
    const u32 s = frames / 75;
    p[0] = bcd(s / 60);
    p[1] = bcd(s % 60);
    p[2] = bcd(frames % 75);
  }
  u32 end_of_data() const { return disc.leadout(); }

  // ------------------------------------------------------------------------------------------------------------------------------
  // Audio ring.
  void ring_push(const xa::Frame* f, size_t n, bool is_xa) {
    std::lock_guard<std::mutex> lk(amx);
    for (size_t i = 0; i < n; ++i) {
      if (ring_count == ring.size()) {  // the consumer is not keeping up: drop the oldest frame
        if (ring[ring_head].xa) --xa_count;
        ring_head = (ring_head + 1) % static_cast<u32>(ring.size());
        --ring_count;
      }
      ring[(ring_head + ring_count) % ring.size()] = {f[i].l, f[i].r, is_xa};
      ++ring_count;
      if (is_xa) ++xa_count;
    }
  }
  void play_xa(const u8* raw) { xa_samples(raw + 24, raw[19]); }
  void xa_samples(const u8* payload, u8 ci) {
    xl.clear();
    xr.clear();
    xdec.decode(payload, ci, xl, xr);
    const bool stereo = (ci & 3) == 1, half = (ci & 4) != 0;
    xout.clear();
    for (size_t i = 0; i < xl.size(); ++i) {
      const s16 l = xl[i], r = stereo ? xr[i] : l;
      xrs.push(l, r, xout);
      if (half) xrs.push(l, r, xout);  // 18900 Hz: every sample twice
    }
    ring_push(xout.data(), xout.size(), true);
  }

  // ------------------------------------------------------------------------------------------------------------------------------
  // Drive motion.
  u64 seek_cycles(u32 from, u32 to) const {
    const u32 d = from > to ? from - to : to - from;
    if (d == 0) return 0;
    return std::min<u64>(kSeekMax, kSeekBase + static_cast<u64>(d) * kSeekPerSector);
  }

  void abort_stream() {
    ++stream_gen;
    seeking = false;
    act = Act::Idle;
    ff_dir = 0;
    pend = false;
  }

  void load_header(u32 abs) {
    if (disc.is_audio(abs)) {
      last_hdr_valid = false;
      return;
    }
    u8 raw[kSectorRaw];
    if (!disc.read(abs, raw)) return;
    std::memcpy(last_hdr, raw + 12, 8);
    last_hdr_valid = true;
  }

  // Moves the head to `target`; for Read/Play the sectors then stream at the sector rate. Returns the time the head arrives.
  u64 start_motion(Act what, u32 target) {
    abort_stream();
    xdec.reset();
    xrs.reset();
    const u64 cost = seek_cycles(pos, target) + (motor ? 0 : kSpinUp);
    motor = true;
    act = what;
    const u64 done = t + cost;
    const u64 gen = stream_gen;
    play_track = disc.subq(target).track;
    if (cost) {
      seeking = true;
      Ev e;
      e.kind = Ev::Seek;
      e.gen = gen;
      e.target = target;
      e.what = static_cast<u8>(what);
      at(done, e);
    } else {
      pos = target;
      if (what == Act::Idle) have_last = false;
      load_header(target);
    }
    if (what != Act::Idle) {
      const u64 first_sector = done + period();
      Ev e;
      e.kind = Ev::Sector;
      e.when = first_sector;
      e.gen = gen;
      at(first_sector, e);
    }
    return done;
  }

  void end_of_media(bool stop_motor) {
    const bool was_play = act == Act::Play;
    ++stream_gen;
    act = Act::Idle;
    seeking = false;
    ff_dir = 0;
    if (stop_motor && was_play) motor = false;
    post(mk(4, {stat()}));
  }

  void sector_tick(u64 when, u64 gen) {
    if (gen != stream_gen || act == Act::Idle) return;
    t = when;
    const u64 next = when + period();
    if (pos >= end_of_data()) {
      end_of_media(true);
      return;
    }
    if (act == Act::Play) play_sector();
    else read_sector();
    if (gen == stream_gen && act != Act::Idle) {
      Ev e;
      e.kind = Ev::Sector;
      e.when = next;
      e.gen = gen;
      at(next, e);
    }
  }

  void play_sector() {
    const u32 abs = pos;
    const Disc::Q q = disc.subq(abs);
    if (ff_dir == 0 && (mode & 2) && q.track != play_track) {  // AutoPause: the track number changed; the head stays at the old end
      ++stream_gen;
      act = Act::Idle;
      post(mk(4, {stat()}));
      return;
    }
    u8 raw[kSectorRaw];
    if (!disc.read(abs, raw)) {
      end_of_media(true);
      return;
    }
    u32 peak = 0;
    if (disc.is_audio(abs)) {
      xa::Frame f[588];
      for (int i = 0; i < 588; ++i) {
        f[i].l = static_cast<s16>(raw[i * 4] | (raw[i * 4 + 1] << 8));
        f[i].r = static_cast<s16>(raw[i * 4 + 2] | (raw[i * 4 + 3] << 8));
        peak = std::max<u32>(peak, std::max<u32>(std::abs(f[i].l), std::abs(f[i].r)));
      }
      if (ff_dir == 0) ring_push(f, 588, false);
    }
    if (mode & 4) {
      const u32 ph = abs % 75;
      const bool absolute = ph == 0 || ph == 20 || ph == 40 || ph == 60;
      const bool relative = ph == 10 || ph == 30 || ph == 50 || ph == 70;
      if (absolute || relative) {
        Resp r = mk(1, {stat(), bcd(q.track == 0xaa ? 0xaa : q.track), bcd(q.index)});
        if (q.track == 0xaa) r.b[1] = 0xaa;
        u8 tm[3];
        put_msf(tm, absolute ? abs : q.rel);
        r.b[3] = tm[0];
        r.b[4] = relative ? static_cast<u8>(tm[1] | 0x80) : tm[1];
        r.b[5] = tm[2];
        r.b[6] = static_cast<u8>(peak & 0xff);
        r.b[7] = static_cast<u8>((peak >> 8) & 0x7f);
        r.n = 8;
        post_int1(r, nullptr, 0);
      }
    }
    last_pos = abs;
    have_last = true;
    if (ff_dir > 0) {
      pos += kFastStep;
      if (pos >= end_of_data()) end_of_media(true);
    } else if (ff_dir < 0) {
      const u32 first = disc.tracks().front().index1;
      if (pos < first + kFastStep) {  // Backward switches to Play at the start of track 1
        pos = first;
        ff_dir = 0;
      } else {
        pos -= kFastStep;
      }
    } else {
      ++pos;
    }
  }

  void read_sector() {
    const u32 abs = pos;
    u8 raw[kSectorRaw];
    if (!disc.read(abs, raw)) {
      end_of_media(false);
      return;
    }
    const bool audio_track = disc.is_audio(abs);
    if (!audio_track) {
      std::memcpy(last_hdr, raw + 12, 8);
      last_hdr_valid = true;
    }
    const u8 file = raw[16], chan = raw[17], sm = raw[18];
    const bool xa_audio = !audio_track && raw[15] == 2 && (sm & 0x44) == 0x44;
    const bool match = !(mode & 8) || (file == filter_file && chan == filter_chan);
    if (xa_audio && (mode & 0x40) && match) {
      play_xa(raw);
    } else if (xa_audio && (mode & 8)) {
      // a real-time audio sector of another file/channel: neither played nor delivered
    } else {
      post_int1(mk(1, {stat()}), raw, abs - kLeadIn);
    }
    last_pos = abs;
    have_last = true;
    ++pos;
  }

  // ------------------------------------------------------------------------------------------------------------------------------
  // Data FIFO.
  void load_data() {
    const bool whole = (mode & 0x20) != 0;
    data_size = whole ? 0x924 : 0x800;
    std::fill(data.begin(), data.end(), 0);
    if (cur_valid) {
      const u32 off = whole ? 12 : (cur_sec[15] == 1 ? 16 : 24);
      std::memcpy(data.data(), cur_sec.data() + off, data_size);
    }
    data_pos = pad_pos = dma_bytes = 0;
    dma_note.lba = cur_lba;
    dma_note.count = 0;
  }
  u8 data_byte() {
    const u32 pad = data_size == 0x924 ? 4 : 8;  // past the end the last 8 (4) bytes repeat
    u32 i;
    if (data_pos < data_size) i = data_pos++;
    else i = data_size - pad + (pad_pos++ % pad);
    return data[i];
  }

  // ------------------------------------------------------------------------------------------------------------------------------
  // Commands.
  bool blocked() const { return int_flag != 0 || !waiting.empty() || first_pending > 0 || block_count > 0; }
  // The command runs kExecDelay after it was written, or after whatever held it back (a pending interrupt, a second response) is gone.
  void try_exec() {
    if (!cmd_pending || t < exec_at) return;
    if (blocked()) {
      was_blocked = true;
      return;
    }
    cmd_pending = false;
    exec(cmd_byte);
  }
  void release() {
    if (!cmd_pending || blocked()) return;
    if (was_blocked) {
      was_blocked = false;
      exec_at = t + kExecDelay;
      at_simple(exec_at, Ev::TryExec);
    }
  }
  u64 exec_at = 0;
  bool was_blocked = false;

  bool params_ok(u8 cmd, int n) const {
    switch (cmd) {
      case 0x02: return n == 3;
      case 0x03: return n <= 1;
      case 0x0d: return n == 2;
      case 0x0e: case 0x12: case 0x14: return n == 1;
      case 0x19: return n >= 1;
      case 0x1d: return n == 2;
      default: return n == 0;
    }
  }

  u32 track_of(u32 abs) const { return disc.subq(abs).track; }

  void exec(u8 cmd) {
    u8 p[16];
    const int np = nparam;
    std::memcpy(p, param, sizeof p);
    nparam = 0;
    t = std::max(t, now);
    if (drop_pending) {  // a new command drops the pending second response of Stop
      ++drop_gen;
      drop_pending = false;
    }
    static const char* trace_env = std::getenv("PS1RT_TRACE_IO");
    if (trace_env && std::strstr(trace_env, "cdrom")) {
      std::fprintf(stderr, "[cd] cycle %llu command %02x, %d parameter(s):", static_cast<unsigned long long>(now), cmd, np);
      for (int i = 0; i < np; ++i) std::fprintf(stderr, " %02x", p[i]);
      std::fprintf(stderr, "  (pos %u, setloc %u%s)\n", pos, setloc, setloc_pending ? " pending" : "");
    }
    run(cmd, p, np);
    seek_err = false;  // reported once by the command that follows the failure
  }

  void run(u8 cmd, const u8* p, int np) {
    const bool needs_disc = (cmd >= 0x02 && cmd <= 0x09) || (cmd >= 0x0b && cmd <= 0x0d) || (cmd >= 0x10 && cmd <= 0x16) || cmd == 0x1b ||
                            cmd == 0x1d;
    if (cmd <= 0x1e && cmd != 0x00 && cmd != 0x17 && cmd != 0x18 && !params_ok(cmd, np)) return first(err(0x20));
    if (needs_disc && (!disc.opened() || spinning())) return first(err(0x80));

    switch (cmd) {
      case 0x01:  // Getstat / Nop
        first(mk(3, {stat()}));
        if (!disc_absent) shell = false;  // the bit stays set while the lid is open
        return;

      case 0x02: {  // Setloc
        if (!is_bcd(p[0]) || !is_bcd(p[1]) || !is_bcd(p[2]) || p[1] >= 0x60 || p[2] >= 0x75) return first(err(0x10));
        setloc = msf_abs(p[0], p[1], p[2]);
        setloc_pending = true;
        return first(mk(3, {stat()}));
      }

      case 0x03: {  // Play [track]
        u32 target;
        bool continue_play = false;
        if (np == 1 && p[0] != 0) {
          const unsigned n = is_bcd(p[0]) ? unbcd(p[0]) : 0;
          const Disc::Track* tr = disc.track_by_number(n);
          if (tr) target = tr->index1;
          else target = disc.tracks()[std::min<size_t>(track_of(pos), disc.tracks().size()) - 1].index1;  // N+1..99: restart the track
          setloc_pending = false;
        } else if (setloc_pending) {
          target = setloc;
          setloc_pending = false;
        } else {
          target = pos;
          continue_play = act == Act::Play;
        }
        first(mk(3, {stat()}));
        if (continue_play) {
          ff_dir = 0;
          return;
        }
        start_motion(Act::Play, target);
        return;
      }

      case 0x04:
      case 0x05:  // Forward / Backward
        if (act != Act::Play || seeking) return first(err(0x80));
        first(mk(3, {stat()}));
        ff_dir = cmd == 0x04 ? 1 : -1;
        return;

      case 0x06:
      case 0x1b: {  // ReadN / ReadS
        u32 target;
        bool continue_read = false;
        if (setloc_pending) {
          target = setloc;
          setloc_pending = false;
        } else if (act == Act::Read) {
          target = pos;
          continue_read = true;
        } else {
          target = (act == Act::Idle && have_last && pos > kLeadIn) ? pos - 1 : pos;  // resumes at the sector received last
        }
        if (disc.is_audio(target) && !(mode & 1)) return first(err(0x40));
        first(mk(3, {stat()}));
        if (continue_read) return;
        start_motion(Act::Read, target);
        return;
      }

      case 0x07: {  // MotorOn
        if (motor) return first(err(0x20));
        first(mk(3, {stat()}));
        motor = false;
        second(Sec::Block, first_due() + kSpinUp, lazy(2, {}), Effect::MotorOn, true);
        return;
      }

      case 0x08: {  // Stop
        const bool was_on = motor;
        abort_stream();
        const u64 delay = !was_on ? kStopIdle : (mode & 0x80) ? kStop2x : kStop1x;
        first(mk(3, {stat()}));
        motor = false;
        pos = disc.tracks().front().index1;
        have_last = false;
        second(Sec::Drop, first_due() + delay, lazy(2, {}), Effect::None, true);
        return;
      }

      case 0x09: {  // Pause
        const bool active = act != Act::Idle;
        const u64 delay = active ? ((mode & 0x80) ? kPause2x : kPause1x) : kPauseIdle;
        first(mk(3, {stat()}));
        abort_stream();
        second(Sec::Block, first_due() + delay, lazy(2, {}), Effect::None, true);
        return;
      }

      case 0x0a: {  // Init
        if (init_pending) return;  // silently dropped
        const bool was_on = motor;
        abort_stream();
        mode = 0x20;
        motor = true;
        setloc_pending = false;
        first(mk(3, {stat()}), kInitLatency);
        init_pending = true;
        second(Sec::Free, first_due(kInitLatency) + kGetIdDelay + (was_on ? 0 : kSpinUp), lazy(2, {}), Effect::InitDone, true);
        return;
      }

      case 0x0b:
      case 0x0c:  // Mute / Demute
        {
          std::lock_guard<std::mutex> lk(amx);
          muted = cmd == 0x0b;
        }
        return first(mk(3, {stat()}));

      case 0x0d:  // Setfilter
        filter_file = p[0];
        filter_chan = p[1];
        xdec.reset();
        xrs.reset();
        return first(mk(3, {stat()}));

      case 0x0e:  // Setmode
        mode = p[0];
        return first(mk(3, {stat()}));

      case 0x0f:  // Getparam
        return first(mk(3, {stat(), mode, 0, filter_file, filter_chan}));

      case 0x10: {  // GetlocL
        if (act == Act::Play || seeking || !last_hdr_valid) return first(err(0x80));
        Resp r = mk(3, {});
        std::memcpy(r.b, last_hdr, 8);
        r.n = 8;
        return first(r);
      }

      case 0x11: {  // GetlocP
        if (!motor) return first(err(0x80));
        const u32 abs = (act != Act::Idle && have_last && !seeking) ? last_pos : pos;
        const Disc::Q q = disc.subq(abs);
        Resp r = mk(3, {});
        r.b[0] = q.track == 0xaa ? 0xaa : bcd(q.track);
        r.b[1] = bcd(q.index);
        put_msf(r.b + 2, q.rel);
        put_msf(r.b + 5, abs);
        r.n = 8;
        return first(r);
      }

      case 0x12: {  // SetSession
        if (p[0] == 0) return first(err(0x10));
        if (act != Act::Idle && !seeking) return first(err(0x80));
        first(mk(3, {stat()}));
        if (p[0] == 1) {
          abort_stream();
          second(Sec::Block, first_due() + kSeekBase + kSpinUp / 8, lazy(2, {}), Effect::None, true);
        } else {  // sessions that do not exist: a seek error, twice
          second(Sec::Block, first_due() + kSeekBase * 8, mk(5, {0x06, 0x40}), Effect::MotorOff);
          second(Sec::Block, first_due() + kSeekBase * 16, mk(5, {0x06, 0x40}));
        }
        return;
      }

      case 0x13: {  // GetTN
        const auto& tr = disc.tracks();
        return first(mk(3, {stat(), bcd(tr.front().number), bcd(tr.back().number)}));
      }

      case 0x14: {  // GetTD
        if (!is_bcd(p[0])) return first(err(0x10));
        const unsigned n = unbcd(p[0]);
        u32 abs;
        if (n == 0) abs = disc.leadout();
        else if (const Disc::Track* tr = disc.track_by_number(n)) abs = tr->index1;
        else return first(err(0x10));
        u8 tm[3];
        put_msf(tm, abs);
        return first(mk(3, {stat(), tm[0], tm[1]}));
      }

      case 0x15:
      case 0x16: {  // SeekL / SeekP
        u32 target = pos;
        if (setloc_pending) {
          target = setloc;
          setloc_pending = false;
        }
        const bool bad = cmd == 0x15 && disc.is_audio(target);  // SeekL needs data headers: it fails on audio tracks
        first(mk(3, {stat()}));
        const u64 done = start_motion(Act::Idle, target);
        const u64 due = std::max(done, first_due() + 1);
        if (bad) {
          second(Sec::Block, due + kCpuHz / 4, lazy(5, {0x04}), Effect::MotorOffSeekErr, true);
        } else {
          second(Sec::Block, due, lazy(2, {}), Effect::None, true);
        }
        return;
      }

      case 0x19:
        return test(p, np);

      case 0x1a: {  // GetID
        first(mk(3, {stat()}));
        const u64 due = first_due() + kGetIdDelay;
        if (!disc.opened()) {
          second(Sec::Block, due, mk(5, {0x08, 0x40, 0, 0, 0, 0, 0, 0}));
        } else if (disc.tracks().front().audio) {
          second(Sec::Block, due, lazy(5, {0x90, 0, 0, 0, 0, 0, 0}), Effect::None, true, kStatIdErr);
        } else if (region && disc.tracks().front().mode2) {
          const u8 c = static_cast<u8>(region);
          second(Sec::Block, due, lazy(2, {0x00, 0x20, 0x00, 'S', 'C', 'E', c}), Effect::None, true);
        } else {
          const u8 type = disc.tracks().front().mode2 ? 0x20 : 0x00;
          second(Sec::Block, due, lazy(5, {0x80, type, 0, 0, 0, 0, 0}), Effect::None, true, kStatIdErr);
        }
        return;
      }

      case 0x1c:  // Reset
        first(mk(3, {stat()}));
        abort_stream();
        mode = 0;
        filter_file = filter_chan = 0;
        setloc_pending = false;
        have_last = false;
        last_hdr_valid = false;
        init_pending = false;
        motor = disc.opened();
        return;

      case 0x1d: {  // GetQ: the TOC entry of a lead-in point
        const u8 point = p[1];
        const auto& tr = disc.tracks();
        u8 q[11] = {};
        bool found = true;
        auto ctrl = [&](const Disc::Track& x) { return static_cast<u8>(x.audio ? 0x01 : 0x41); };
        if (is_bcd(point) && point != 0 && disc.track_by_number(unbcd(point))) {
          const Disc::Track& x = *disc.track_by_number(unbcd(point));
          q[0] = ctrl(x);
          q[2] = point;
          put_msf(q + 7, x.index1);
        } else if (point == 0xa0) {
          q[0] = ctrl(tr.front());
          q[2] = 0xa0;
          q[7] = bcd(tr.front().number);
          q[8] = tr.front().mode2 ? 0x20 : 0x00;
        } else if (point == 0xa1) {
          q[0] = ctrl(tr.front());
          q[2] = 0xa1;
          q[7] = bcd(tr.back().number);
        } else if (point == 0xa2) {
          q[0] = ctrl(tr.front());
          q[2] = 0xa2;
          put_msf(q + 7, disc.leadout());
        } else {
          found = false;
        }
        first(mk(3, {stat()}));
        if (found) {
          Resp toc = mk(2, {});
          std::memcpy(toc.b, q, 11);
          toc.n = 11;
          second(Sec::Block, first_due() + kReadTocDelay / 8, toc);
        } else {  // not in the TOC: a timeout of about six seconds, then error
          second(Sec::Block, first_due() + 6ull * kCpuHz, lazy(5, {0x04}), Effect::None, true, kStatSeekErr);
          second(Sec::Block, first_due() + 7ull * kCpuHz, lazy(5, {0x04}), Effect::None, true, kStatSeekErr);
        }
        return;
      }

      case 0x1e:  // ReadTOC
        first(mk(3, {stat()}), kInitLatency);
        second(Sec::Block, first_due(kInitLatency) + kReadTocDelay, lazy(2, {}), Effect::None, true);
        return;

      default:  // Sync (00h), the unused numbers, Video CD, the secret unlock commands: all refused
        return first(err(0x40));
    }
  }

  void test(const u8* p, int np) {
    const u8 sub = p[0];
    auto str = [&](const char* s) {
      Resp r = mk(3, {});
      r.n = static_cast<u8>(std::min<size_t>(16, std::strlen(s)));
      std::memcpy(r.b, s, r.n);
      return r;
    };
    switch (sub) {
      case 0x20: return first(mk(3, {0x98, 0x06, 0x10, 0xc3}));  // PU-22, version vC3 (a)
      case 0x21: return first(mk(3, {0x00}));
      case 0x22: return first(str(region == 'E' ? "for Europe" : region == 'A' ? "for U/C" : "for Japan"));
      case 0x23: return first(str("CXD2940Q/CXD1817Q/CXD2545Q/CXD1782BR"));
      case 0x24: return first(str("CXD2940Q/CXD1817Q/CXD2545Q/CXD2510Q"));
      case 0x25: return first(str("CXD2940Q/CXD1817Q/CXD1815Q/CXD1199BQ"));
      case 0x05: return first(mk(3, {0, 0}));
      case 0x00: case 0x01: case 0x02: case 0x10: case 0x17: case 0x18:
        if (disc.opened()) motor = true;
        return first(mk(3, {stat()}));
      case 0x03:
        motor = false;
        return first(mk(3, {stat()}));
      case 0x04: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15: case 0x16: case 0x19: case 0x1a: case 0x50: case 0x72: case 0x74:
      case 0x76:
        return first(mk(3, {stat()}));
      case 0x51: return first(mk(3, {stat(), 0, 0}));
      case 0x60: case 0x71: return first(mk(3, {0}));
      case 0x73: {
        Resp r = mk(3, {});
        r.n = np >= 3 ? static_cast<u8>(std::min<int>(p[2], 16)) : 0;
        return first(r);
      }
      case 0x75: return first(mk(3, {0, 0, 0, 0}));
      default: return first(mk(5, {static_cast<u8>(stat() | kStatError), 0x10}));
    }
  }

  // ------------------------------------------------------------------------------------------------------------------------------
  // Register access.
  u8 status_reg() const {
    u8 s = index;
    if (xa_count) s |= 0x04;
    if (nparam == 0) s |= 0x08;
    if (nparam < 16) s |= 0x10;
    if (resp_rd < resp_total) s |= 0x20;
    if (bfrd && data_pos < data_size) s |= 0x40;
    if (cmd_pending) s |= 0x80;
    return s;
  }
  u8 read_resp() {
    const u32 i = resp_rd++;
    return resp_rd > 32 ? 0 : (i & 15) < resp_total ? cur_resp.b[i & 15] : 0;
  }

  void write_command(u8 v) {
    cmd_byte = v;
    cmd_pending = true;
    exec_at = t + kExecDelay;
    at_simple(exec_at, Ev::TryExec);
  }

  void ack(u8 v) {
    int_flag &= static_cast<u8>(~(v & 7));
    if (v & 0x40) nparam = 0;
    if (int_flag == 0) {
      resp_rd = resp_total = 0;
      at_simple(t + kRedeliver, Ev::Flush);
    }
    update_line();
  }

  void request(u8 v) {
    if (v & 0x80) {
      // "Want data" loads the sector into the data FIFO only when the FIFO is empty: libcd asks again (0x80 without a 0 in between) before
      // its second DMA, which must continue behind the header it read first, not start over.
      if (!bfrd || data_pos >= data_size) load_data();
      bfrd = true;
    } else {
      bfrd = false;
      data_pos = data_size;  // the data FIFO is emptied
    }
    bfwr = (v & 0x40) != 0;
    if (bfwr) sm_pos = 0;
  }

  void wrdata(u8 v) {
    if (!bfwr || sm_pos >= 0x900) return;
    sm_buf[sm_pos++] = v;
    if (sm_pos == 0x900) {  // sound map: the sector starts playing once its last byte arrives
      xa_samples(sm_buf.data(), sm_ci);
      sm_pos = 0;
    }
  }

  void apply_volume(u8 v) {
    std::lock_guard<std::mutex> lk(amx);
    adp_mute = (v & 1) != 0;
    if (v & 0x20) std::memcpy(atv, atv_new, sizeof atv);
  }

  void detect_region() {
    region = 0;
    if (!disc.opened() || disc.tracks().front().audio) return;
    u8 raw[kSectorRaw];
    if (!disc.read(kLeadIn + 4, raw)) return;
    static const char kSce[] = "Sony Computer Entertainment";
    const u8* e = raw + kSectorRaw;
    const u8* hit = std::search(static_cast<const u8*>(raw), e, reinterpret_cast<const u8*>(kSce), reinterpret_cast<const u8*>(kSce) + sizeof kSce - 1);
    if (hit == e) return;
    // The licence text ends in "Inc." (Japan), "Amer ica" (America) or "Euro pe" (Europe).
    const u8* tail = hit + sizeof kSce - 1;
    for (const u8* q = tail; q + 4 <= e && q < tail + 24; ++q) {
      if (!std::memcmp(q, "Inc.", 4)) { region = 'I'; return; }
      if (!std::memcmp(q, "Amer", 4)) { region = 'A'; return; }
      if (!std::memcmp(q, "Euro", 4)) { region = 'E'; return; }
    }
  }

  void reset_state() {
    index = 0;
    int_flag = 0;
    line = false;
    nparam = 0;
    resp_rd = resp_total = 0;
    cmd_pending = false;
    was_blocked = false;
    bfrd = false;
    data_size = 0x800;
    data_pos = pad_pos = 0;
    waiting.clear();
    pend = false;
    events.clear();
    first_pending = block_count = 0;
    drop_pending = init_pending = false;
    seek_err = id_err = shell = false;
    seeking = false;
    act = Act::Idle;
    mode = 0x20;
    filter_file = filter_chan = 0;
    pos = last_pos = kLeadIn;
    have_last = false;
    setloc_pending = false;
    ff_dir = 0;
    last_hdr_valid = false;
    cur_valid = false;
    ++stream_gen;
    std::lock_guard<std::mutex> lk(amx);
    ring_head = ring_count = 0;
    xa_count = 0;
    muted = false;
  }
};

// ----------------------------------------------------------------------------------------------------------------------------------
void Cdrom::sync(Ar& ar) {
  Impl& d = *impl_;
  ar.tag(0x43445231);
  std::lock_guard<std::mutex> lk(d.amx);
  ar(d.index)(d.int_enable)(d.int_flag)(d.line)(d.param)(d.nparam)(d.cur_resp)(d.resp_rd)(d.resp_total)(d.cmd_pending)(d.cmd_byte)(d.bfrd)(d.cur_sec)(d.data)(d.sm_buf);
  ar(d.cur_valid)(d.cur_lba)(d.data_size)(d.data_pos)(d.pad_pos)(d.dma_bytes)(d.sm_pos)(d.bfwr)(d.sm_ci)(d.dma_note);
  std::vector<Resp> waiting(d.waiting.begin(), d.waiting.end());
  ar(waiting);
  d.waiting.assign(waiting.begin(), waiting.end());
  ar(d.pend)(d.pend_resp)(d.pend_has_sec)(d.pend_sec)(d.pend_lba)(d.first_pending)(d.block_count)(d.drop_pending)(d.init_pending)(d.drop_gen);
  ar(d.motor)(d.seek_err)(d.id_err)(d.shell)(d.disc_absent)(d.spin_done)(d.seeking)(d.act)(d.mode)(d.filter_file)(d.filter_chan)(d.muted)(d.pos)(d.last_pos)(d.have_last);
  ar(d.setloc)(d.setloc_pending)(d.ff_dir)(d.play_track)(d.last_hdr)(d.last_hdr_valid)(d.stream_gen)(d.t)(d.now)(d.exec_at)(d.was_blocked);
  struct Rec { u64 when; Impl::Ev ev; };
  std::vector<Rec> events;
  for (const auto& e : d.events) events.push_back({e.first, e.second});
  ar(events);
  d.events.clear();
  for (const Rec& e : events) d.events.emplace(e.when, e.ev);
  ar(d.atv_new)(d.atv)(d.adp_mute)(d.ring)(d.ring_head)(d.ring_count);
  u32 xa = 0;
  for (u32 i = 0; i < d.ring_count; ++i) xa += d.ring[(d.ring_head + i) % d.ring.size()].xa ? 1 : 0;
  d.xa_count = xa;
  d.xdec.sync(ar);
  d.xrs.sync(ar);
}

Cdrom::Cdrom(Machine& machine) : impl_(new Impl(machine)) {}
Cdrom::~Cdrom() { delete impl_; }

bool Cdrom::open(const std::string& path, std::string* error) {
  Impl& d = *impl_;
  if (!d.disc.open(path, error)) return false;
  d.reset_state();
  d.motor = true;  // the boot ROM has spun the disc up and read its table of contents before a game runs
  d.pos = d.last_pos = d.disc.tracks().front().index1;
  d.detect_region();
  return true;
}

void Cdrom::open_lid() {
  Impl& d = *impl_;
  d.reset_state();
  d.spin_done = 0;
  d.disc.close();
  d.motor = false;
  d.shell = true;
  d.disc_absent = true;
  d.region = 0;
}

bool Cdrom::close_lid(const std::string& path, std::string* error) {
  Impl& d = *impl_;
  d.reset_state();
  d.disc_absent = false;
  if (!d.disc.open(path, error)) {
    d.motor = false;
    d.shell = true;
    d.disc_absent = true;
    return false;
  }
  d.motor = true;
  d.shell = true;  // cleared by the next Getstat
  d.spin_done = d.now + 60000000;  // about 1.8 s: a game that waits for the motor to stop and start again (Tales of Eternia) sees it
  d.pos = d.last_pos = d.disc.tracks().front().index1;
  d.detect_region();
  return true;
}

bool Cdrom::has_disc() const { return impl_->disc.opened(); }
const Cdrom::DmaNote& Cdrom::last_dma() const { return impl_->dma_note; }
char Cdrom::disc_region() const { return impl_->region; }

u32 Cdrom::read(u32 offset, unsigned size) {
  Impl& d = *impl_;
  d.t = std::max(d.m.cpu.cycles, d.now);
  switch (offset & 3) {
    case 0: return d.status_reg();
    case 1: {
      u32 v = 0;
      for (unsigned i = 0; i < size; ++i) v |= static_cast<u32>(d.read_resp()) << (8 * i);
      return v;
    }
    case 2: {
      u32 v = 0;
      for (unsigned i = 0; i < size; ++i) v |= static_cast<u32>(d.data_byte()) << (8 * i);
      return v;
    }
    default: {
      const u8 b = (d.index & 1) ? static_cast<u8>(d.int_flag | 0xe0) : static_cast<u8>(d.int_enable | 0xe0);
      return b;
    }
  }
}

void Cdrom::write(u32 offset, unsigned, u32 value) {
  Impl& d = *impl_;
  d.t = std::max(d.m.cpu.cycles, d.now);
  const u8 v = static_cast<u8>(value);
  switch (offset & 3) {
    case 0: d.index = v & 3; return;
    case 1:
      switch (d.index) {
        case 0: d.write_command(v); return;
        case 1: d.wrdata(v); return;
        case 2: d.sm_ci = v; return;
        default: d.atv_new[2] = v; return;
      }
    case 2:
      switch (d.index) {
        case 0:
          if (d.nparam < 16) d.param[d.nparam++] = v;
          return;
        case 1:
          d.int_enable = v & 0x1f;
          d.update_line();
          return;
        case 2: d.atv_new[0] = v; return;
        default: d.atv_new[3] = v; return;
      }
    default:
      switch (d.index) {
        case 0: d.request(v); return;
        case 1: d.ack(v); return;
        case 2: d.atv_new[1] = v; return;
        default: d.apply_volume(v); return;
      }
  }
}

void Cdrom::tick(u64 now) {
  Impl& d = *impl_;
  d.now = std::max(d.now, now);
  while (!d.events.empty() && d.events.begin()->first <= now) {
    auto it = d.events.begin();
    d.t = it->first;
    const Impl::Ev ev = it->second;
    d.events.erase(it);
    d.fire(ev);
  }
  d.t = std::max(d.m.cpu.cycles, d.now);
}

void Cdrom::dma_read(u32* out, u32 count) {
  Impl& d = *impl_;
  for (u32 i = 0; i < count; ++i) {
    u32 w = 0;
    for (int b = 0; b < 4; ++b) w |= static_cast<u32>(d.bfrd ? d.data_byte() : 0) << (8 * b);
    out[i] = w;
  }
  d.dma_bytes += count * 4;
  d.dma_note.count = std::max<u32>(1, (d.dma_bytes + d.data_size - 1) / d.data_size);
}

bool Cdrom::audio_frame(s16& left, s16& right) {
  Impl& d = *impl_;
  std::lock_guard<std::mutex> lk(d.amx);
  if (d.ring_count == 0) return false;
  const Impl::AF f = d.ring[d.ring_head];
  d.ring_head = (d.ring_head + 1) % static_cast<u32>(d.ring.size());
  --d.ring_count;
  if (f.xa) --d.xa_count;
  if (d.muted || (f.xa && d.adp_mute)) return false;
  auto clamp = [](s32 v) { return static_cast<s16>(std::min<s32>(0x7fff, std::max<s32>(-0x8000, v))); };
  left = clamp((f.l * d.atv[0] + f.r * d.atv[3]) >> 7);
  right = clamp((f.l * d.atv[1] + f.r * d.atv[2]) >> 7);
  return true;
}

bool Cdrom::read_user_sectors(u32 lba, u32 count, u8* out) {
  Impl& d = *impl_;
  u8 raw[kSectorRaw];
  for (u32 i = 0; i < count; ++i) {
    const u32 abs = lba + i + kLeadIn;
    if (d.disc.is_audio(abs) || !d.disc.read(abs, raw)) return false;
    std::memcpy(out + 2048u * i, raw + (raw[15] == 1 ? 16 : 24), 2048);
  }
  return true;
}

}  // namespace ps1rt
