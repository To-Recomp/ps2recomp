// SPDX-License-Identifier: GPL-3.0-or-later
// Machine: memory, the allocator behind sceKernelAllocPartitionMemory, boot (module load, binding of imports), the display and its frame output.
#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "gepng.hpp"
#include "ps2recomp/psp_module.hpp"
#include "ps2rt/disc.hpp"
#include "psprt/ge.hpp"
#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

Machine* g_machine = nullptr;
std::vector<StoreRecord>* g_store_trace = nullptr;
std::vector<PcSnapshot>* g_block_trace = nullptr;
std::vector<PcSnapshot>* g_pc_trace = nullptr;
u32 g_watch_lo = 0, g_watch_hi = 0;
u32 g_interp_pc = 0;
void watch_hit(Cpu& c, u32 addr, u32 value, unsigned size) {
  static const u64 from = std::getenv("PSPRT_WATCH_FROM") ? std::strtoull(std::getenv("PSPRT_WATCH_FROM"), nullptr, 0) : 0;
  if (c.m.frames_shown < from) return;
  const u32 block = g_block_ring ? g_block_ring[(g_block_ring_pos - 1) & (kBlockRing - 1)].pc : 0;
  std::fprintf(stderr, "psprt: watch: write%u 0x%08x = 0x%x (thread %s, frame %llu, ra=0x%08x sp=0x%08x, last block 0x%08x, interpreter pc 0x%08x)\n", size * 8, addr, value,
               c.th ? c.th->name.c_str() : "?", static_cast<unsigned long long>(c.m.frames_shown), c.r[31], c.r[29], block, g_interp_pc);
}
PcSnapshot* g_block_ring = nullptr;
u32 g_block_ring_pos = 0;

Cpu::Cpu(Machine& machine)
    : m(machine), clock(&machine.clock), next_event(&machine.next_event), ram(machine.ram.data()), vram(machine.vram.data()), scratch(machine.scratch.data()) {}

[[noreturn]] void bad_code(Cpu& c, u32 pc, const char* what) {
  std::fprintf(stderr, "psprt: fatal: %s at 0x%08x (thread %s, ra=0x%08x sp=0x%08x)\n", what, pc, c.th ? c.th->name.c_str() : "?", c.r[31], c.r[29]);
  std::fflush(stderr);
  std::exit(3);
}

u32 bus_read(Cpu& c, u32 addr, unsigned size) {
  const u32 p = addr & 0x1fffffffu;
  if (p - kScratchBase < kScratchSize) {
    u32 v = 0;
    std::memcpy(&v, c.scratch + (p - kScratchBase), size);
    return v;
  }
  c.m.unimplemented("read of unmapped address " + std::to_string(addr));
  std::fprintf(stderr, "psprt: read%u of unmapped 0x%08x (thread %s, ra=0x%08x)\n", size * 8, addr, c.th ? c.th->name.c_str() : "?", c.r[31]);
  if (std::getenv("PSPRT_BACKTRACE")) {  // the return addresses the guest stack holds: words that point into .text (a guess, not an unwind)
    const ModuleDesc* mod = registered_module();
    std::fprintf(stderr, "psprt:   stack of sp=0x%08x:", c.r[29]);
    unsigned shown = 0;
    for (u32 sp = c.r[29]; mod && shown < 24 && sp < c.r[29] + 0x400; sp += 4) {
      const u32 w = c.m.rd32g(sp);
      if ((w & 3) == 0 && w >= mod->text_lo + 8 && w < mod->text_hi) { std::fprintf(stderr, " %08x", w); ++shown; }
    }
    std::fputc('\n', stderr);
    static bool dumped = false;
    if (g_block_ring && !dumped) {  // the last blocks that ran: pc, then s0, a0, v0, ra, sp
      dumped = true;
      const char* dn = std::getenv("PSPRT_BLOCK_DUMP");
      for (u32 k = std::min<u32>(kBlockRing, dn ? static_cast<u32>(std::strtoul(dn, nullptr, 0)) : 400); k > 0; --k) {
        const PcSnapshot& s = g_block_ring[(g_block_ring_pos - k) & (kBlockRing - 1)];
        std::fprintf(stderr, "psprt:   block %08x s0=%08x s1=%08x a0=%08x v0=%08x ra=%08x sp=%08x\n", s.pc, s.r[16], s.r[17], s.r[4], s.r[2], s.r[31], s.r[29]);
      }
    }
  }
  return 0;
}

void bus_write(Cpu& c, u32 addr, unsigned size, u32 value) {
  const u32 p = addr & 0x1fffffffu;
  if (p - kScratchBase < kScratchSize) {
    std::memcpy(c.scratch + (p - kScratchBase), &value, size);
    return;
  }
  std::fprintf(stderr, "psprt: write%u of unmapped 0x%08x = 0x%x (thread %s, ra=0x%08x)\n", size * 8, addr, value, c.th ? c.th->name.c_str() : "?", c.r[31]);
}

Machine::Machine(const Options& options)
    : opt(options), ram(kRamSize, 0), vram(kVramSize, 0), scratch(kScratchSize, 0) {
  g_machine = this;
  boot_cpu = std::make_unique<Cpu>(*this);
  intr_cpu = std::make_unique<Cpu>(*this);
  ge = std::make_unique<Ge>(*this);
  ge->set_scale(opt.resolution);
  vblank_at = us_to_clock(kVblankUs);
}

Machine::~Machine() {
  stop_flag = true;
  for (auto& [id, t] : threads)
    if (t->host.joinable()) t->host.join();
  if (g_machine == this) g_machine = nullptr;
}

void Machine::unimplemented(const std::string& what) {
  if (reported.emplace(what, true).second) std::fprintf(stderr, "psprt: unimplemented: %s\n", what.c_str());
}

u8* Machine::host_ptr(u32 addr, u32 len) {
  const u32 p = addr & 0x1fffffffu;
  if (p - kRamBase < kRamSize && len <= kRamSize - (p - kRamBase)) return ram.data() + (p - kRamBase);
  if (p - kVramBase < 0x00800000u) {
    const u32 o = p & (kVramSize - 1);
    if (len <= kVramSize - o) return vram.data() + o;
  }
  if (p - kScratchBase < kScratchSize && len <= kScratchSize - (p - kScratchBase)) return scratch.data() + (p - kScratchBase);
  return nullptr;
}

std::string Machine::cstr(u32 addr, u32 max) {
  std::string s;
  for (u32 i = 0; i < max; ++i) {
    const u8* p = host_ptr(addr + i, 1);
    if (!p || !*p) break;
    s.push_back(static_cast<char>(*p));
  }
  return s;
}

// ---- Allocator ---------------------------------------------------------------------------------------------------------------------
// A free list over [heap_lo, heap_hi): first fit from the bottom, or last fit from the top. Blocks are remembered by uid.
u32 Machine::alloc(u32 size, u32 align, bool top, const std::string& name, u32* uid, u32 fixed) {
  auto& fl = free_ranges;
  if (fl.empty() && heap_hi > heap_lo && blocks.empty()) fl[heap_lo] = heap_hi;
  if (align < 4) align = 4;
  size = (size + 63u) & ~63u;  // the kernel rounds blocks up
  u32 at = 0;
  if (fixed) {
    for (auto& [lo, hi] : fl)
      if (fixed >= lo && fixed + size <= hi) { at = fixed; break; }
  } else if (!top) {
    for (auto& [lo, hi] : fl) {
      const u32 a = (lo + align - 1) & ~(align - 1);
      if (a >= lo && a + size <= hi && a + size > a) { at = a; break; }
    }
  } else {
    for (auto it = fl.rbegin(); it != fl.rend(); ++it) {
      if (it->second < size) continue;
      const u32 a = (it->second - size) & ~(align - 1);
      if (a >= it->first) { at = a; break; }
    }
  }
  if (!at) return 0;
  // carve [at, at+size) out of its free range
  for (auto it = fl.begin(); it != fl.end(); ++it) {
    if (at >= it->first && at + size <= it->second) {
      const u32 lo = it->first, hi = it->second;
      fl.erase(it);
      if (lo < at) fl[lo] = at;
      if (at + size < hi) fl[at + size] = hi;
      break;
    }
  }
  MemBlock b;
  b.id = new_uid();
  b.name = name;
  b.addr = at;
  b.size = size;
  blocks[b.id] = b;
  if (uid) *uid = b.id;
  return at;
}

void Machine::free_block(u32 uid) {
  const auto it = blocks.find(uid);
  if (it == blocks.end()) return;
  auto& fl = free_ranges;
  u32 lo = it->second.addr, hi = lo + it->second.size;
  blocks.erase(it);
  auto next = fl.lower_bound(lo);
  if (next != fl.begin()) {
    auto prev = std::prev(next);
    if (prev->second == lo) { lo = prev->first; fl.erase(prev); }
  }
  next = fl.find(hi);
  if (next != fl.end()) { hi = next->second; fl.erase(next); }
  fl[lo] = hi;
}

// ---- Calls from the kernel into guest code -----------------------------------------------------------------------------------------
void Machine::call_guest(Cpu& c, u32 addr, u32 a0, u32 a1, u32 a2, u32 a3) {
  c.r[4] = a0;
  c.r[5] = a1;
  c.r[6] = a2;
  c.r[7] = a3;
  c.r[31] = 0x08000000u;  // returns to the kernel: generated code returns through C++, the interpreter stops at this value
  struct Nest {
    int& n;
    explicit Nest(int& v) : n(v) { ++n; }
    ~Nest() { --n; }
  } nest(guest_nesting);
  call_top(c, addr);
}

// ---- Display -----------------------------------------------------------------------------------------------------------------------
namespace {
// 5 and 6 bit colour components to 8 bits: v * 255 / 31 and v * 255 / 63, tabulated.
struct Expand {
  u8 v5[32], v6[64];
  Expand() {
    for (u32 i = 0; i < 32; ++i) v5[i] = static_cast<u8>(i * 255 / 31);
    for (u32 i = 0; i < 64; ++i) v6[i] = static_cast<u8>(i * 255 / 63);
  }
};
const Expand g_expand;
}  // namespace

Frame Machine::capture_frame() const {
  if (ge->scale() > 1) {  // internal resolution: the picture of the copy of this buffer, when it has one
    Frame hf;
    int w = 0, h = 0;
    if (ge->hires_frame(display.fb_addr, display.linesize, display.format, hf.rgba, w, h)) {
      hf.width = static_cast<u32>(w);
      hf.height = static_cast<u32>(h);
      return hf;
    }
  }
  const u8* kExpand5 = g_expand.v5;
  const u8* kExpand6 = g_expand.v6;
  Frame f;
  f.width = 480;
  f.height = 272;
  f.rgba.assign(480u * 272u, 0xff000000u);
  const u32 addr = display.fb_addr;
  const u32 p = addr & 0x1fffffffu;
  const u8* base = nullptr;
  u32 avail = 0;
  if (p - kVramBase < 0x00800000u) { base = vram.data() + (p & (kVramSize - 1)); avail = kVramSize - (p & (kVramSize - 1)); }
  else if (p - kRamBase < kRamSize) { base = ram.data() + (p - kRamBase); avail = kRamSize - (p - kRamBase); }
  if (!base) return f;
  const u32 bpp = display.format == 3 ? 4 : 2;
  const u32 stride = display.linesize * bpp;
  for (u32 y = 0; y < 272; ++y) {
    if ((y + 1) * stride > avail && y * stride + 480 * bpp > avail) break;
    const u8* row = base + y * stride;
    u32* out = &f.rgba[y * 480];
    switch (display.format) {
      case 0:
        for (u32 x = 0; x < 480; x++) {
          const u16 v = detail::load<u16>(row + 2 * x);
          out[x] = 0xff000000u | (kExpand5[v >> 11] << 16) | (kExpand6[(v >> 5) & 63] << 8) | kExpand5[v & 31];
        }
        break;
      case 1:
        for (u32 x = 0; x < 480; x++) {
          const u16 v = detail::load<u16>(row + 2 * x);
          out[x] = 0xff000000u | (kExpand5[(v >> 10) & 31] << 16) | (kExpand5[(v >> 5) & 31] << 8) | kExpand5[v & 31];
        }
        break;
      case 2:
        for (u32 x = 0; x < 480; x++) {
          const u16 v = detail::load<u16>(row + 2 * x);
          out[x] = 0xff000000u | (((v >> 8) & 15) * 17u << 16) | (((v >> 4) & 15) * 17u << 8) | ((v & 15) * 17u);
        }
        break;
      default:
        for (u32 x = 0; x < 480; x++) {
          const u32 v = detail::load<u32>(row + 4 * x);
          out[x] = 0xff000000u | (v & 0x00ffffffu);
        }
        break;
    }
  }
  return f;
}

u64 Machine::frame_hash() const {
  const Frame f = capture_frame();
  return fnv1a(reinterpret_cast<const u8*>(f.rgba.data()), f.rgba.size() * 4);
}

void Machine::write_shot(const std::string& path) const {
  const Frame f = capture_frame();
  write_png_rgba(path, f.width, f.height, reinterpret_cast<const u8*>(f.rgba.data()));
}

// ---- Boot --------------------------------------------------------------------------------------------------------------------------
int Machine::run() {
  const ModuleDesc* mod = registered_module();
  if (!mod) {
    std::fprintf(stderr, "psprt: no generated module registered\n");
    return 2;
  }
  std::vector<u8> bytes;
  if (!opt.disc.empty()) {
    disc = std::make_unique<ps2rt::Disc>();
    if (!disc->open(opt.disc)) {
      std::fprintf(stderr, "psprt: cannot open the disc image %s\n", opt.disc.c_str());
      return 2;
    }
  }
  if (!opt.module_file.empty()) {
    std::FILE* f = std::fopen(opt.module_file.c_str(), "rb");
    if (!f) {
      std::fprintf(stderr, "psprt: cannot read %s\n", opt.module_file.c_str());
      return 2;
    }
    u8 buf[65536];
    for (std::size_t n; (n = std::fread(buf, 1, sizeof buf, f)) > 0;) bytes.insert(bytes.end(), buf, buf + n);
    std::fclose(f);
  } else if (!disc || !disc->read_file(opt.module_path, bytes)) {
    std::fprintf(stderr, "psprt: %s is not on the disc\n", opt.module_path.c_str());
    return 2;
  } else if (opt.module_path == "PSP_GAME/SYSDIR/BOOT.BIN" && !(bytes.size() >= 4 && std::memcmp(bytes.data(), "\x7f" "ELF", 4) == 0)) {
    // No --module: a disc whose BOOT.BIN is not a plain module (Narikiri Dungeon X: zero-filled) keeps its program in EBOOT.BIN, which is
    // plain on the prototype and on the fan translations.
    std::vector<u8> eboot;
    if (disc->read_file("PSP_GAME/SYSDIR/EBOOT.BIN", eboot)) {
      bytes = std::move(eboot);
      opt.module_path = "PSP_GAME/SYSDIR/EBOOT.BIN";
    }
  }
  if (std::getenv("PSPRT_BLOCK_RING")) g_block_ring = new PcSnapshot[kBlockRing]();
  if (const char* w = std::getenv("PSPRT_WATCH")) {
    char* end = nullptr;
    const u32 lo = static_cast<u32>(std::strtoul(w, &end, 0)), len = *end == ':' ? static_cast<u32>(std::strtoul(end + 1, nullptr, 0)) : 4;
    g_watch_lo = lo & 0x1fffffffu;
    g_watch_hi = g_watch_lo + len;
  }
  ps2recomp::PspModule pm;
  try {
    pm = ps2recomp::load_psp_module(bytes, mod->base);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "psprt: cannot load %s: %s\n", opt.module_path.c_str(), e.what());
    return 2;
  }
  for (const auto& s : pm.image.segments()) {
    if (s.vaddr - kRamBase >= kRamSize || s.mem_size > kRamSize - (s.vaddr - kRamBase)) {
      std::fprintf(stderr, "psprt: module does not fit in RAM\n");
      return 2;
    }
    std::memcpy(ram.data() + (s.vaddr - kRamBase), s.data.data(), s.data.size());
  }
  if (const u8* text = ram.data() + (mod->text_lo - kRamBase); fnv1a(text, mod->text_hi - mod->text_lo) != mod->text_hash) {
    std::fprintf(stderr, "psprt: %s is not the module the code was generated from (text hash differs)\n", opt.module_path.c_str());
    return 2;
  }
  u32 image_end = 0;
  for (const auto& s : pm.image.segments()) image_end = std::max(image_end, s.vaddr + s.mem_size);
  heap_lo = (image_end + 0xfffu) & ~0xfffu;
  heap_hi = kRamBase + kRamSize - 0x00400000u;  // the top 4 MiB: kernel-side use (stacks of the idle/interrupt contexts live in the heap itself)
  main_module_id = 0x2000;
  modules[main_module_id] = pm.name;
  bind_imports(*this, *mod);

  // Interrupt context: a stack of its own.
  u32 sp_block = 0;
  const u32 istack = alloc(0x8000, 64, false, "intr", &sp_block);
  intr_stack = istack;
  intr_cpu->r[29] = istack + 0x8000 - 0x180;
  intr_cpu->r[28] = mod->gp;
  intr_cpu->r[26] = istack + 0x8000 - 0x100;
  boot_cpu->r[28] = mod->gp;

  if (!opt.load_state.empty()) {
    // Starting from a save state: it holds the threads (the first one included) and everything the boot made.
    Ar ar(opt.load_state.data(), opt.load_state.size());
    u8 at_idle = 0;
    ar(at_idle);
    sync(ar);
    if (!ar.ok() || ar.left() != 0 || !cur) {
      std::fprintf(stderr, "psprt: the state does not fit this machine\n");
      return 2;
    }
    opt.load_state.clear();
    opt.load_state.shrink_to_fit();
    start_resumed_threads();
    {
      std::unique_lock<std::mutex> lk(baton);
      cur->go = true;
      cur->cv.notify_one();
    }
    recompute_next_event();
    while (!stop_flag.load()) {
      if (load_pending.load()) reload_from_pending();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return finish_run();
  }
  // The module start thread. The kernel makes it with the module's start parameters (priority 0x20, a stack of at least 0x4000 here).
  Thread* t = create_thread("user_main", mod->start, mod->start_priority ? static_cast<s32>(mod->start_priority) : 0x20,
                            std::max<u32>(mod->start_stack, 0x8000), 0);
  if (!t) {
    std::fprintf(stderr, "psprt: out of memory for the start thread\n");
    return 2;
  }
  const char* arg = "disc0:/PSP_GAME/SYSDIR/EBOOT.BIN";
  std::vector<u8> args(arg, arg + std::strlen(arg) + 1);
  start_thread(t, static_cast<u32>(args.size()), args.data());
  // Hand the baton to the first thread and wait for the game to end.
  {
    std::unique_lock<std::mutex> lk(baton);
    Thread* first = pick_next();
    cur = first;
    if (prof::g_on) {
      prof::start();
      prof::switch_to(&first->prof);
    }
    first->state = Thread::State::Running;
    first->go = true;
    first->cv.notify_one();
  }
  recompute_next_event();
  while (!stop_flag.load()) {
    if (load_pending.load()) reload_from_pending();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return finish_run();
}

int Machine::finish_run() {
  // Unwind whatever is still blocked and wait for the host threads.
  {
    std::unique_lock<std::mutex> lk(baton);
    quitting = true;
    for (auto& [id, th] : threads) {
      th->go = true;
      th->cv.notify_all();
    }
  }
  for (auto& [id, th] : threads)
    if (th->host.joinable()) th->host.join();
  prof::print_report();
  if (std::getenv("PSPRT_STATS")) {
    std::fprintf(stderr, "psprt: %llu frames, %llu prims (%llu triangles, %llu sprites), %llu instructions\n", static_cast<unsigned long long>(frames_shown),
                 static_cast<unsigned long long>(ge->prims), static_cast<unsigned long long>(ge->triangles), static_cast<unsigned long long>(ge->sprites),
                 static_cast<unsigned long long>(clock));
    std::fprintf(stderr, "  pixels: %llu in sprites, %llu in triangles; %llu textured, %llu blended\n", static_cast<unsigned long long>(ge->sprite_pixels),
                 static_cast<unsigned long long>(ge->triangle_pixels), static_cast<unsigned long long>(ge->textured_pixels), static_cast<unsigned long long>(ge->blended_pixels));
    std::fprintf(stderr, "  interpreted instructions: %llu\n", static_cast<unsigned long long>(g_interpreted_instructions));
    for (const auto& [name, n] : ge->features) std::fprintf(stderr, "  ge feature %-24s %llu primitives\n", name.c_str(), static_cast<unsigned long long>(n));
    for (const auto& [cmd, n] : ge->command_counts) std::fprintf(stderr, "  ge cmd 0x%02x: %llu\n", cmd, static_cast<unsigned long long>(n));
    print_hle_stats();
    for (auto& [id, th] : threads)
      std::fprintf(stderr, "  thread %-20s id %x state %d wait %d object 0x%x prio %d\n", th->name.c_str(), id, static_cast<int>(th->state), static_cast<int>(th->wait), th->wait_object, th->prio);
  }
  if (!opt.dump_ram.empty()) {
    if (std::FILE* f = std::fopen(opt.dump_ram.c_str(), "wb")) {
      std::fwrite(ram.data(), 1, ram.size(), f);
      std::fclose(f);
    }
  }
  if (!opt.shot.empty()) write_shot(opt.shot);
  return exit_status;
}

}  // namespace psprt
