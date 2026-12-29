// SPDX-License-Identifier: GPL-3.0-or-later
// The PSP as the recompiled program sees it: memory, a deterministic thread scheduler (one host thread per guest thread, only one runs at a
// time: the "baton"), the kernel objects the imported libraries create, the display, the GE (graphics engine) and the input.
#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "psprt/cpu.hpp"
#include "psprt/dispatch.hpp"
#include "psprt/profile.hpp"

namespace ps2rt { class Disc; }

namespace psprt {

// SCE error codes the HLE returns.
enum : s32 {
  kOk = 0,
  kErrInvalidArg = static_cast<s32>(0x80000107),
  kErrIllegalAddr = static_cast<s32>(0x80000103),
  kErrNoMem = static_cast<s32>(0x80000022),
  kErrKernelNotFound = static_cast<s32>(0x80020002),  // wrong object / file
  kErrBadId = static_cast<s32>(0x80020194),           // SCE_KERNEL_ERROR_UNKNOWN_THID...
  kErrUnknownThid = static_cast<s32>(0x80020197),
  kErrUnknownSemid = static_cast<s32>(0x80020199),
  kErrUnknownEvfid = static_cast<s32>(0x8002019a),
  kErrUnknownUid = static_cast<s32>(0x800200cb),
  kErrWaitTimeout = static_cast<s32>(0x800201a8),
  kErrWaitCancel = static_cast<s32>(0x800201a9),
  kErrThreadDormant = static_cast<s32>(0x800201a2),
  kErrSemaZero = static_cast<s32>(0x800201ad),
  kErrSemaOvf = static_cast<s32>(0x800201ae),
  kErrEvfCond = static_cast<s32>(0x800201af),
  kErrEvfMulti = static_cast<s32>(0x800201b0),
  kErrNotWaitThread = static_cast<s32>(0x800201a4),
  kErrNotDormant = static_cast<s32>(0x800201a3),
  kErrWaitDelete = static_cast<s32>(0x800201aa),
  kErrIoNoEnt = static_cast<s32>(0x80010002),
  kErrIoBadFd = static_cast<s32>(0x80010009),
  kErrIoInval = static_cast<s32>(0x80010016),
  kErrIoNotSup = static_cast<s32>(0x80010086),
  kErrIoAsyncBusy = static_cast<s32>(0x80020329),
};

// Thrown through the generated code's C++ frames to end a guest thread (sceKernelExitThread, termination, game exit).
struct ThreadExit { s32 status; };
struct GameQuit {};

enum class WaitKind : u8 { None, Sleep, Delay, Sema, EventFlag, ThreadEnd, Vblank, Io, Audio, Callback, Vpl, Fpl, Mutex };

struct Thread {
  u32 id = 0;
  std::string name;
  u32 entry = 0, attr = 0;
  s32 init_prio = 0, prio = 0;
  u32 stack_addr = 0, stack_size = 0, stack_block = 0;
  u32 arg_len = 0;
  std::vector<u8> arg;
  enum class State : u8 { Dormant, Ready, Running, Waiting, Suspended, WaitSuspended, Dead } state = State::Dormant;
  WaitKind wait = WaitKind::None;
  u32 wait_object = 0;
  u64 wake_time = 0;     // machine clock at which a timed wait ends; 0 = none
  s32 wait_result = 0;   // value the blocked call returns
  bool wait_cb = false;  // the wait also processes callbacks
  u32 wakeup_count = 0;
  u64 ready_seq = 0;     // ordering among threads of equal priority
  s32 exit_status = 0;
  bool kill = false, terminated = false;
  bool saved_intr_disabled = false;  // CpuSuspendIntr state of this thread while it is not the running one (each thread has its own)
  // Event flag / semaphore request.
  u32 need = 0, mode = 0, out_ptr = 0;
  std::unique_ptr<Cpu> cpu;
  std::thread host;
  std::condition_variable cv;
  bool go = false;
  std::vector<u32> end_waiters;  // threads in sceKernelWaitThreadEnd on this one
  prof::Ctx prof;                // the open profiling stages of this thread (PSPRT_PROFILE)
};

struct Semaphore {
  u32 id = 0;
  std::string name;
  u32 attr = 0;
  s32 init = 0, count = 0, max = 0;
  std::deque<Thread*> waiters;
};

struct EventFlag {
  u32 id = 0;
  std::string name;
  u32 attr = 0;
  u32 init = 0, pattern = 0;
  std::deque<Thread*> waiters;
};

struct Callback {
  u32 id = 0;
  std::string name;
  u32 thread = 0;
  u32 func = 0, arg = 0;
  u32 notify_count = 0, notify_arg = 0;
};

struct MemBlock {
  u32 id = 0;
  std::string name;
  u32 addr = 0, size = 0;
};

struct SubIntr { u32 handler = 0, arg = 0; bool enabled = false; };

struct File {
  std::string path;
  bool disc = false;
  u32 lsn = 0;            // disc file: first sector, size
  u32 size = 0;
  u64 pos = 0;
  std::FILE* host = nullptr;  // host file (memory stick)
  bool dir = false;
  std::vector<std::string> entries;  // directory listing
  size_t dir_pos = 0;
  bool write = false;
  // asynchronous result
  bool async_pending = false;
  s64 async_result = 0;
};

struct Audio {
  struct Channel { bool reserved = false; u32 samples = 0, format = 0; s32 vol_l = 0x8000, vol_r = 0x8000; u64 busy_until = 0; };
  Channel ch[8];
};

struct Press { u64 frame; u32 mask; u64 hold; };
// --poke FRAME:ADDR:HEXBYTES: write bytes into guest memory once, when frame FRAME starts (a test aid: cheats, forced game states).
struct Poke { u64 frame; u32 addr; std::vector<u8> bytes; };

struct Options {
  std::string disc, module_path = "PSP_GAME/SYSDIR/BOOT.BIN", ms_root;
  std::string module_file;       // a host file to load the module from instead of the disc (tests, a decrypted ELF kept outside the image)
  u64 frames = 0;                // stop after this many frames (0: run until the game exits)
  bool realtime = false;
  bool trace = false;
  u32 clock_per_us = 111;        // instructions the machine clock counts per microsecond of guest time
  std::string shot, shot_prefix, dump_ram;
  u64 shot_every = 0, shot_from = 0;  // --shot-every writes pictures only from frame `shot_from` on
  bool hash_log = false;
  int resolution = 1;            // internal render scale 1..4 (a window follows [video] resolution of settings.toml)
  bool interpret = false;        // run everything in the interpreter
  // --alias FROM=TO: a disc file named by the guest with a path ending in FROM is served as the disc file TO (a test aid: reaches a file
  // that the game would only ask for much later, e.g. one movie in place of another).
  std::vector<std::pair<std::string, std::string>> aliases;
  std::vector<Poke> pokes;
  std::vector<Press> presses;    // scripted input: hold `mask` (PSP button bits) for `hold` frames from `frame`
  std::function<void(int ch, const s16* samples, u32 frames, s32 vol_l, s32 vol_r)> audio_sink;  // called for every buffer the game plays
};

struct Frame {
  u32 width = 480, height = 272;
  std::vector<u32> rgba;  // 0xAABBGGRR as bytes R,G,B,A
};

class Ge;

class Machine {
public:
  explicit Machine(const Options& options);
  ~Machine();
  Machine(const Machine&) = delete;
  Machine& operator=(const Machine&) = delete;

  // Loads the module from the disc into RAM, registers it, runs module_start on the main thread and the scheduler until the game ends. Returns
  // the process exit status.
  int run();

  Options opt;
  std::vector<u8> ram, vram, scratch;
  std::unique_ptr<ps2rt::Disc> disc;
  u64 clock = 0, next_event = ~0ull;
  Cpu& any_cpu() { return *boot_cpu; }

  // ---- memory helpers for HLE ------------------------------------------------------------------------------------------------------
  u8* host_ptr(u32 addr, u32 len = 1);  // nullptr when [addr, addr+len) is not main RAM / VRAM
  std::string cstr(u32 addr, u32 max = 512);
  u32 rd32g(u32 a) { u32 v = 0; if (u8* p = host_ptr(a, 4)) std::memcpy(&v, p, 4); return v; }
  void wr32g(u32 a, u32 v) { if (u8* p = host_ptr(a, 4)) std::memcpy(p, &v, 4); }
  u32 alloc(u32 size, u32 align, bool top, const std::string& name, u32* uid = nullptr, u32 fixed = 0);
  void free_block(u32 uid);
  std::map<u32, MemBlock> blocks;
  u32 heap_lo = 0, heap_hi = 0;  // the user partition's range [lo, hi) the allocator starts with
  std::map<u32, u32> free_ranges;  // the allocator's free list: lo -> hi

  // ---- time -------------------------------------------------------------------------------------------------------------------------
  u64 us_to_clock(u64 us) const { return us * opt.clock_per_us; }
  u64 now_us() const { return clock / opt.clock_per_us; }
  static constexpr u64 kVblankUs = 16683;
  u64 vblank_at = 0;      // clock of the next vblank
  u64 vcount = 0;
  void recompute_next_event();
  void process_events();  // timed waits, vblank (handlers, frame capture), alarms; wakes threads
  void on_vblank();

  // ---- threads ----------------------------------------------------------------------------------------------------------------------
  std::map<u32, std::unique_ptr<Thread>> threads;
  Thread* cur = nullptr;
  Thread* create_thread(const std::string& name, u32 entry, s32 prio, u32 stack_size, u32 attr);
  void start_thread(Thread* t, u32 arg_len, const u8* arg);
  void make_ready(Thread* t);
  Thread* pick_next();
  // Blocks the calling guest thread: returns the wait result. `timeout_us < 0`: no timeout.
  s32 block(WaitKind kind, u32 object, s64 timeout_us, bool callbacks = false);
  void wake(Thread* t, s32 result);       // a waiting thread becomes ready; preemption happens at the next safe point
  void preempt_check();                   // switches to a higher priority ready thread
  void yield_to(Thread* next);            // the baton goes to `next`; returns when the caller runs again
  void terminate(Thread* t);
  Thread* idle_until_ready(Thread* waiting);
  void thread_main(Thread* t);
  void finish_thread(Thread* t, s32 status);
  bool need_resched = false;
  bool intr_disabled = false;
  bool quitting = false;
  std::mutex baton;
  u64 seq = 0;
  std::atomic<bool> stop_flag{false};
  int exit_status = 0;
  u32 next_uid = 0x1000;
  u32 new_uid() { return next_uid++; }

  // ---- kernel objects ---------------------------------------------------------------------------------------------------------------
  std::map<u32, Semaphore> semas;
  std::map<u32, EventFlag> evfs;
  std::map<u32, Callback> callbacks;
  std::map<u32, File> files;
  std::map<std::pair<u32, u32>, SubIntr> sub_intr;  // (intno, subno)
  std::vector<u32> pending_callbacks;               // callback ids with a notification
  u32 exit_callback = 0;
  void notify_callback(u32 cbid, u32 arg2);
  void run_callbacks(Thread* t);
  u32 main_module_id = 0x2000;
  u32 module_next = 0x2001;
  std::map<u32, std::string> modules;
  Audio audio;
  void audio_output(Cpu& c, int ch, u32 buf_addr, bool blocking, s32 vl, s32 vr);

  // ---- display ----------------------------------------------------------------------------------------------------------------------
  struct Display {
    u32 fb_addr = 0x04000000, linesize = 512, format = 3;
    u32 width = 480, height = 272;
    u32 mode = 0;
    u32 frame_count = 0;
  } display;
  Frame capture_frame() const;  // the framebuffer the display shows, as RGBA
  std::vector<Thread*> vblank_waiters;
  u64 frames_shown = 0;
  std::atomic<u32> pad_buttons{0};  // the live pad (keyboard, game controller), written by the SDL front end's thread
  std::atomic<u32> pad_script{0};   // the scripted presses (--press, `press` of --control), written on the machine's thread at every vblank; a game sees both
  std::atomic<u32> pad_lx{128}, pad_ly{128};
  std::function<void()> frame_hook;  // called at the end of every vblank, on the machine's thread (the runner's --control session)
  std::function<void(const Frame&)> present;  // called at vblank when set (the SDL front end)
  void write_shot(const std::string& path) const;
  std::vector<std::string> hash_lines;
  u64 frame_hash() const;

  // ---- GE ---------------------------------------------------------------------------------------------------------------------------
  std::unique_ptr<Ge> ge;

  // ---- statistics / diagnostics -----------------------------------------------------------------------------------------------------
  std::map<std::string, u64> hle_calls;
  void unimplemented(const std::string& what);
  std::map<std::string, bool> reported;

  // The CPU used for interrupt handlers and the boot sequence.
  std::unique_ptr<Cpu> boot_cpu;
  std::unique_ptr<Cpu> intr_cpu;
  u32 intr_stack = 0;
  void call_guest(Cpu& c, u32 addr, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0);  // call with arguments, result in c.r[2]
  bool in_interrupt = false;
};

extern Machine* g_machine;

// HLE: every imported function is `void fn(Cpu&)`: arguments in a0..a3, t0..t3 (r4..r11), result in v0 (v1 for the high word of a 64-bit one).
using HleFn = void (*)(Cpu&);
struct HleEntry { const char* library; const char* name; HleFn fn; };
// Registers every HLE table (once).
void hle_init_all();
void hle_register_table(const HleEntry* entries, std::size_t count);
const HleEntry* hle_find(const std::string& library, const std::string& name);
const HleEntry* hle_find_nid(const std::string& library, u32 nid);
void bind_imports(Machine& m, const ModuleDesc& module);
// Called by the generated import stubs: runs the HLE function bound to import `index`.
void import_call(Cpu& c, u32 index);
void print_hle_stats();

#define ARG(n) (c.r[4 + (n)])
#define RETV(v) (c.r[2] = static_cast<u32>(v))

}  // namespace psprt
