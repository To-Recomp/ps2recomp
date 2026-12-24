// SPDX-License-Identifier: GPL-3.0-or-later
// ps2-replay: runs a capture file (see ps2rt/replay.hpp) through one implementation of the unit it was taken from and prints hashes, so
// that two implementations (or two builds) can be compared on the same input without the game.
//
//   ps2-replay vu1 FILE [--engine jit|fast|interp|ref] [--sse2] [--limit N] [--times N]
//       (fast: the block engine, interp: the pair interpreter it falls back on, ref: the frozen interpreter of tests/vu1_ref) every recorded microprogram run is started again from the recorded machine; the state hash after the run and the hash of
//       the packets it sent are compared with the ones the capturing run recorded (they come from the interpreter). Prints the
//       counts, the wall time and a hash of all results; exit status 1 when a run differs.
//   ps2-replay gs FILE [--hash-every OPS] [--threads N] [--backend software|gl] [--compare] [--times N]
//       restores the snapshot and runs the ops; prints a hash of local memory every OPS ops and at the end, and the wall time. With
//       --compare the host backend draws beside the chosen one and the buffers drawn into are compared at the end. With
//       --dump PREFIX PSM BP BW W H the picture of that buffer (and, with --compare, the shadow's) is written to PREFIX.main.png
//       (PREFIX.shadow.png). --ops N stops after N ops, --trace FROM TO prints those ops.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include "ps2rt/gs.hpp"
#include "ps2rt/png.hpp"
#include "ps2rt/replay.hpp"
#include "ref_vu1.hpp"
#include "vu1.hpp"

using namespace ps2rt;

namespace {

struct HashSink : GifSink {
  std::uint64_t h = replay::kFnvBasis;
  std::uint32_t n = 0;
  void submit(int path, const std::uint8_t* data, std::size_t qwords) override {
    const std::uint32_t head[2] = {static_cast<std::uint32_t>(path), static_cast<std::uint32_t>(qwords)};
    h = replay::fnv(h, head, sizeof head);
    h = replay::fnv(h, data, qwords * 16);
    ++n;
  }
};

double now() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

template <class CoreT>
int run_vu1(const std::string& file, std::uint64_t limit, int times, bool skip_run = false) {
  int bad_total = 0;
  for (int pass = 0; pass < times; ++pass) {
    replay::Vu1Reader rd(file);
    if (!rd.ok()) {
      std::fprintf(stderr, "cannot read %s\n", file.c_str());
      return 2;
    }
    auto core = std::make_unique<CoreT>();
    HashSink sink;
    core->sink = &sink;
    replay::Vu1Record rec;
    std::uint64_t runs = 0, bad = 0, all = replay::kFnvBasis;
    double busy = 0;
    std::vector<std::uint8_t> last_micro;
    while ((limit == 0 || runs < limit) && rd.next(rec)) {
      std::memcpy(core->data, rec.data.data(), vu1::kDataBytes);
      if (rec.micro != last_micro) {
        std::memcpy(core->micro, rec.micro.data(), vu1::kMicroBytes);
        last_micro = rec.micro;
      }
      core->load_regs(rec.regs);
      sink.h = replay::kFnvBasis;
      sink.n = 0;
      const double t0 = now();
      if (!skip_run) core->run(rec.start);
      busy += now() - t0;
      const std::uint64_t sh = core->state_hash();
      if (sh != rec.state_hash || sink.h != rec.packet_hash || sink.n != rec.packets) {
        if (bad < 5)
          std::fprintf(stderr, "run %llu (start %u): state %016llx (recorded %016llx), packets %016llx (recorded %016llx), %u packets (recorded %u)\n",
                       static_cast<unsigned long long>(runs), rec.start, static_cast<unsigned long long>(sh),
                       static_cast<unsigned long long>(rec.state_hash), static_cast<unsigned long long>(sink.h),
                       static_cast<unsigned long long>(rec.packet_hash), sink.n, rec.packets);
        ++bad;
      }
      all = replay::fnv(all, &sh, 8);
      all = replay::fnv(all, &sink.h, 8);
      ++runs;
    }
    std::printf("vu1: %llu runs, %llu differ from the record, results %016llx, %.3f s in the VU1, %llu VU cycles (%.2f ns each)\n", static_cast<unsigned long long>(runs),
                static_cast<unsigned long long>(bad), static_cast<unsigned long long>(all), busy, static_cast<unsigned long long>(core->cycle),
                core->cycle ? busy * 1e9 / static_cast<double>(core->cycle) : 0.0);
    if constexpr (std::is_same_v<CoreT, vu1::Core>)
      std::printf("block engine: %llu pairs in %llu blocks (%llu left early), %llu pairs by the interpreter, %llu blocks run as machine code\n", static_cast<unsigned long long>(core->stats.block_pairs),
                  static_cast<unsigned long long>(core->stats.blocks), static_cast<unsigned long long>(core->stats.early_exits), static_cast<unsigned long long>(core->stats.interp_pairs), static_cast<unsigned long long>(core->stats.native_blocks));
    bad_total += static_cast<int>(bad);
  }
  return bad_total ? 1 : 0;
}

int do_vu1(const std::string& file, const std::string& engine, std::uint64_t limit, int times) {
  if (engine == "ref") return run_vu1<vu1ref::Core>(file, limit, times);
  if (engine == "none") return run_vu1<vu1::Core>(file, limit, times, true);  // only the replay's own work (reading, hashing): subtract it from a count of instructions
  if (engine != "jit" && engine != "fast" && engine != "interp") {
    std::fprintf(stderr, "engine is jit, fast, interp, ref or none\n");
    return 2;
  }
  vu1::set_default_engine(engine == "interp" ? vu1::Engine::Interp : engine == "fast" ? vu1::Engine::Fast : vu1::Engine::Jit);
  return run_vu1<vu1::Core>(file, limit, times);
}

struct DumpReq {
  std::string prefix;
  int psm = 0;
  std::uint32_t bp = 0, bw = 0, w = 0, h = 0;
};

int do_gs(const std::string& file, std::uint64_t hash_every, int threads, int times, const std::string& backend, bool compare, std::size_t chunk, const DumpReq& dump, std::uint64_t stop_ops, std::uint64_t trace_lo, std::uint64_t trace_hi, const std::string& raw_dump) {
  for (int pass = 0; pass < times; ++pass) {
    replay::GsReader rd(file);
    std::vector<std::uint8_t> vram, state;
    if (!rd.ok() || !rd.snapshot(vram, state)) {
      std::fprintf(stderr, "cannot read %s\n", file.c_str());
      return 2;
    }
    Gs gs;
    Gs shadow;
    if (threads >= 0) gs.set_raster_threads(threads);
    std::string why;
    if (backend == "gl") {
      auto be = make_gl_backend(gs.vram(), &why);
      if (!be) { std::fprintf(stderr, "no OpenGL backend: %s\n", why.c_str()); return 2; }
      gs.set_backend(std::move(be));
    }
    if (compare) {
      auto be = make_gl_backend(shadow.vram(), &why);
      if (!be) { std::fprintf(stderr, "no OpenGL backend: %s\n", why.c_str()); return 2; }
      shadow.set_backend(std::move(be));
      gs.set_shadow(&shadow);
    }
    std::memcpy(gs.vram(), vram.data(), std::min(vram.size(), Gs::kVramSize));
    if (!gs.load_state(state.data(), state.size())) {
      std::fprintf(stderr, "state does not load\n");
      return 2;
    }
    if (compare) {
      std::memcpy(shadow.vram(), vram.data(), std::min(vram.size(), Gs::kVramSize));
      shadow.load_state(state.data(), state.size());
    }
    std::vector<Gs::Op> ops;
    std::uint64_t n = 0, next = hash_every;
    const double t0 = now();
    while ((!stop_ops || n < stop_ops) && rd.ops(ops)) {
      std::size_t i = 0;
      while (i < ops.size()) {
        std::size_t take = std::min<std::size_t>(ops.size() - i, chunk);
        if (stop_ops && n + take > stop_ops) take = static_cast<std::size_t>(stop_ops - n);
        if (take == 0) break;
        if (hash_every && n + take > next) take = static_cast<std::size_t>(next - n);
        if (trace_lo < trace_hi)
          for (std::size_t k = 0; k < take; ++k) {
            const std::uint64_t at = n + k;
            if (at >= trace_lo && at < trace_hi) {
              const Gs::Op& o = ops[i + k];
              std::printf("op %llu: kind %d reg %02x a %016llx b %016llx\n", static_cast<unsigned long long>(at), o.kind, o.reg, static_cast<unsigned long long>(o.a), static_cast<unsigned long long>(o.b));
            }
          }
        gs.execute(ops.data() + i, take);
        i += take;
        n += take;
        if (hash_every && n == next) {
          std::printf("ops %llu: vram %016llx\n", static_cast<unsigned long long>(n),
                      static_cast<unsigned long long>(replay::fnv(replay::kFnvBasis, gs.vram_view(), Gs::kVramSize)));
          next += hash_every;
        }
      }
    }
    const std::uint64_t h = replay::fnv(replay::kFnvBasis, gs.vram_view(), Gs::kVramSize);
    const double t = now() - t0;
    std::printf("gs: %llu ops, vram %016llx, %.3f s\n", static_cast<unsigned long long>(n), static_cast<unsigned long long>(h), t);
    std::fputs(gs.stats().c_str(), stdout);
    if (compare) std::fputs(gs.compare_shadow().c_str(), stdout);
    if (!raw_dump.empty()) {
      if (FILE* f = std::fopen(raw_dump.c_str(), "wb")) {
        std::fwrite(gs.vram_view(), 1, Gs::kVramSize, f);
        std::fclose(f);
      }
    }
    if (!dump.prefix.empty()) {
      std::vector<std::uint32_t> rgba;
      gs.read_image(dump.psm, dump.bp, dump.bw, 0, 0, dump.w, dump.h, rgba);
      write_png(dump.prefix + ".main.png", static_cast<int>(dump.w), static_cast<int>(dump.h), rgba);
      if (compare) {
        shadow.read_image(dump.psm, dump.bp, dump.bw, 0, 0, dump.w, dump.h, rgba);
        write_png(dump.prefix + ".shadow.png", static_cast<int>(dump.w), static_cast<int>(dump.h), rgba);
      }
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fputs("usage: ps2-replay vu1 FILE [--engine jit|fast|interp|ref] [--sse2] [--limit N] [--times N]\n"
               "       ps2-replay gs FILE [--hash-every OPS] [--threads N] [--backend software|gl] [--compare] [--dump PREFIX PSM BP BW W H] [--ops N] [--trace FROM TO] [--dump-vram FILE] [--chunk OPS] [--times N]\n", stderr);
    return 2;
  }
  const std::string mode = argv[1], file = argv[2];
  std::string engine = "jit", backend = "software";
  std::uint64_t limit = 0, hash_every = 0;
  int times = 1, threads = -1;
  bool compare = false;
  DumpReq dump;
  std::uint64_t stop_ops = 0, trace_lo = 0, trace_hi = 0;
  std::string raw_dump;
  std::size_t chunk = ~static_cast<std::size_t>(0);
  for (int i = 3; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--engine" && i + 1 < argc) engine = argv[++i];
    else if (a == "--backend" && i + 1 < argc) backend = argv[++i];
    else if (a == "--limit" && i + 1 < argc) limit = std::strtoull(argv[++i], nullptr, 0);
    else if (a == "--hash-every" && i + 1 < argc) hash_every = std::strtoull(argv[++i], nullptr, 0);
    else if (a == "--threads" && i + 1 < argc) threads = std::atoi(argv[++i]);
    else if (a == "--compare") compare = true;
    else if (a == "--trace" && i + 2 < argc) { trace_lo = std::strtoull(argv[i + 1], nullptr, 0); trace_hi = std::strtoull(argv[i + 2], nullptr, 0); i += 2; }
    else if (a == "--dump-vram" && i + 1 < argc) raw_dump = argv[++i];
    else if (a == "--ops" && i + 1 < argc) stop_ops = std::strtoull(argv[++i], nullptr, 0);
    else if (a == "--dump" && i + 5 < argc) {
      dump.prefix = argv[++i];
      dump.psm = std::atoi(argv[++i]);
      dump.bp = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      dump.bw = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      dump.w = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      dump.h = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
    }
    else if (a == "--sse2") vu1::force_sse2(true);
    else if (a == "--chunk" && i + 1 < argc) chunk = static_cast<std::size_t>(std::strtoull(argv[++i], nullptr, 0));
    else if (a == "--times" && i + 1 < argc) times = std::atoi(argv[++i]);
    else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
  }
  if (mode == "vu1") return do_vu1(file, engine, limit, times);
  if (mode == "gs") {
    if (backend != "software" && backend != "gl") { std::fprintf(stderr, "backend is software or gl\n"); return 2; }
    return do_gs(file, hash_every, threads, times, backend, compare, chunk, dump, stop_ops, trace_lo, trace_hi, raw_dump);
  }
  std::fputs("mode is vu1 or gs\n", stderr);
  return 2;
}
