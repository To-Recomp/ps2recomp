// SPDX-License-Identifier: GPL-3.0-or-later
// Save states of the PSP machine (see Machine::save_state in psprt/machine.hpp and docs/adr/0013).
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "psprt/dispatch.hpp"
#include "psprt/ge.hpp"
#include "psprt/machine.hpp"

namespace psprt {

namespace {

void sync_strings(Ar& ar, std::vector<std::string>& v) {
  u32 n = static_cast<u32>(v.size());
  ar(n);
  if (!ar.saving()) v.assign(n, std::string());
  for (std::string& s : v) ar(s);
}

void sync_cpu(Ar& ar, Cpu& c) { ar(c.r)(c.hi)(c.lo)(c.f)(c.fcr31)(c.v)(c.vpfx)(c.vpfx_on)(c.vcc)(c.vrnd)(c.xfer)(c.pc); }

}  // namespace

bool Machine::mpeg_active() const { return mpeg_in_use(); }

bool Machine::state_safe(bool idle) const {
  static const bool why = std::getenv("PSPRT_STATE_WHY") != nullptr;  // debugging aid: says why a state cannot be taken
  auto no = [&](const char* reason, const Thread* t = nullptr) {
    if (why) std::fprintf(stderr, "[state] not safe (%s%s%s) idle=%d\n", reason, t ? " " : "", t ? t->name.c_str() : "", idle);
    return false;
  };
  if (guest_nesting != 0) return no("guest code on behalf of the kernel");
  if (in_interrupt || resetting || quitting || !cur) return no("interrupt, reset or quit");
  if (mpeg_in_use()) return no("a movie decoder is in use");
  for (const auto& [id, t] : threads) {
    if (t.get() == cur) continue;
    if (t->state == Thread::State::Dormant || t->state == Thread::State::Dead) continue;
    if (!t->started) continue;  // starts from its entry
    if (t->park == Park::None) return no("thread not parked:", t.get());
    if (t->park == Park::Block && t->cpu->pc == 0) return no("thread parked at no block:", t.get());
  }
  if (!cur->started) return no("running thread not started");
  if (idle) return cur->park == Park::Hle && cur->state == Thread::State::Waiting ? true : no("idle but the thread is not waiting in an HLE call");
  if (cur->state != Thread::State::Running || cur->cpu->pc == 0 || cur->in_hle || cur->park != Park::None) return no("the running thread is not at a block", cur);
  return true;
}

bool Machine::save_state(std::vector<u8>& out, bool idle) {
  if (!state_safe(idle)) return false;
  Ar ar(out);
  // Which kind of stop the running thread is in is part of the state: the service point it was taken at.
  u8 at_idle = idle ? 1 : 0;
  ar(at_idle);
  sync(ar);
  return true;
}

[[noreturn]] void Machine::request_load(std::vector<u8> payload) {
  pending_load = std::move(payload);
  resetting = true;
  load_pending = true;
  {
    std::unique_lock<std::mutex> lk(baton);
    for (auto& [id, t] : threads) {
      t->go = true;
      t->cv.notify_all();
    }
  }
  throw StateReset{};
}

void Machine::sync(Ar& ar) {
  ar.tag(0x50535031);
  const bool saving = ar.saving();
  ar(clock)(vblank_at)(vcount)(frames_shown)(display)(next_uid)(seq)(intr_disabled)(need_resched)(exit_callback)(main_module_id)(module_next)(heap_lo)(heap_hi)(intr_stack);
  ar(audio);
  ar.sparse(ram);
  ar.sparse(vram);
  ar(scratch);
  sync_cpu(ar, *intr_cpu);
  // memory allocator
  {
    u32 n = static_cast<u32>(blocks.size());
    ar(n);
    if (saving) {
      for (auto& [id, b] : blocks) ar(b.id)(b.name)(b.addr)(b.size);
    } else {
      blocks.clear();
      for (u32 i = 0; i < n; ++i) {
        MemBlock b;
        ar(b.id)(b.name)(b.addr)(b.size);
        blocks[b.id] = b;
      }
    }
    std::vector<std::pair<u32, u32>> fr(free_ranges.begin(), free_ranges.end());
    struct Range { u32 lo, hi; };
    std::vector<Range> rs;
    for (const auto& r : fr) rs.push_back({r.first, r.second});
    ar(rs);
    if (!saving) {
      free_ranges.clear();
      for (const Range& r : rs) free_ranges[r.lo] = r.hi;
    }
    u32 nm = static_cast<u32>(modules.size());
    ar(nm);
    if (saving) {
      for (auto& [id, name] : modules) {
        u32 key = id;
        ar(key)(name);
      }
    } else {
      modules.clear();
      for (u32 i = 0; i < nm; ++i) {
        u32 id = 0;
        std::string name;
        ar(id)(name);
        modules[id] = name;
      }
    }
  }
  // threads
  u32 cur_id = cur ? cur->id : 0;
  {
    u32 n = static_cast<u32>(threads.size());
    ar(n)(cur_id);
    if (!saving) threads.clear();
    std::vector<u32> ids;
    if (saving)
      for (auto& [id, t] : threads) ids.push_back(id);
    for (u32 i = 0; i < n; ++i) {
      Thread* t;
      if (saving) {
        t = threads[ids[i]].get();
      } else {
        auto nt = std::make_unique<Thread>();
        t = nt.get();
        t->cpu = std::make_unique<Cpu>(*this);
        t->cpu->th = t;
        // the id is read below: the map is keyed after it
        threads[~i] = std::move(nt);  // a placeholder key, replaced right after the fields are read
      }
      u8 state = static_cast<u8>(t->state), wait = static_cast<u8>(t->wait), park = static_cast<u8>(t->park), cont = static_cast<u8>(t->cont);
      ar(t->id)(t->name)(t->entry)(t->attr)(t->init_prio)(t->prio)(t->stack_addr)(t->stack_size)(t->stack_block)(t->arg_len)(t->arg)(state)(wait)(t->wait_object)(t->wake_time)(t->wait_result)(t->wait_cb);
      ar(t->wakeup_count)(t->ready_seq)(t->exit_status)(t->kill)(t->terminated)(t->saved_intr_disabled)(t->need)(t->mode)(t->out_ptr)(t->end_waiters)(t->started)(t->in_hle)(park)(cont)(t->cont_a)(t->cont_b);
      sync_cpu(ar, *t->cpu);
      if (!saving) {
        t->state = static_cast<Thread::State>(state);
        t->wait = static_cast<WaitKind>(wait);
        t->park = static_cast<Park>(park);
        t->cont = static_cast<Cont>(cont);
        auto node = threads.extract(~i);
        node.key() = t->id;
        threads.insert(std::move(node));
      }
    }
    if (!saving) cur = cur_id ? threads[cur_id].get() : nullptr;
  }
  auto thread_ptr = [&](u32 id) -> Thread* {
    const auto it = threads.find(id);
    return it == threads.end() ? nullptr : it->second.get();
  };
  auto sync_waiters = [&](std::deque<Thread*>& q) {
    std::vector<u32> ids;
    if (saving)
      for (Thread* t : q) ids.push_back(t->id);
    ar(ids);
    if (!saving) {
      q.clear();
      for (u32 id : ids)
        if (Thread* t = thread_ptr(id)) q.push_back(t);
    }
  };
  // kernel objects
  {
    u32 n = static_cast<u32>(semas.size());
    ar(n);
    if (saving) {
      for (auto& [id, s] : semas) {
        ar(s.id)(s.name)(s.attr)(s.init)(s.count)(s.max);
        sync_waiters(s.waiters);
      }
    } else {
      semas.clear();
      for (u32 i = 0; i < n; ++i) {
        Semaphore s;
        ar(s.id)(s.name)(s.attr)(s.init)(s.count)(s.max);
        sync_waiters(s.waiters);
        semas[s.id] = std::move(s);
      }
    }
    n = static_cast<u32>(evfs.size());
    ar(n);
    if (saving) {
      for (auto& [id, e] : evfs) {
        ar(e.id)(e.name)(e.attr)(e.init)(e.pattern);
        sync_waiters(e.waiters);
      }
    } else {
      evfs.clear();
      for (u32 i = 0; i < n; ++i) {
        EventFlag e;
        ar(e.id)(e.name)(e.attr)(e.init)(e.pattern);
        sync_waiters(e.waiters);
        evfs[e.id] = std::move(e);
      }
    }
    n = static_cast<u32>(callbacks.size());
    ar(n);
    if (saving) {
      for (auto& [id, c] : callbacks) ar(c.id)(c.name)(c.thread)(c.func)(c.arg)(c.notify_count)(c.notify_arg);
    } else {
      callbacks.clear();
      for (u32 i = 0; i < n; ++i) {
        Callback c;
        ar(c.id)(c.name)(c.thread)(c.func)(c.arg)(c.notify_count)(c.notify_arg);
        callbacks[c.id] = std::move(c);
      }
    }
    ar(pending_callbacks);
    n = static_cast<u32>(sub_intr.size());
    ar(n);
    if (saving) {
      for (auto& [key, s] : sub_intr) {
        u32 a = key.first, b = key.second;
        ar(a)(b)(s);
      }
    } else {
      sub_intr.clear();
      for (u32 i = 0; i < n; ++i) {
        u32 a = 0, b = 0;
        SubIntr s;
        ar(a)(b)(s);
        sub_intr[{a, b}] = s;
      }
    }
    // files: the host file is opened again where it was (the memory stick's files are the game's own: only opened, never written by loading)
    n = static_cast<u32>(files.size());
    ar(n);
    if (saving) {
      for (auto& [fd, f] : files) {
        u32 k = fd;
        ar(k)(f.path)(f.disc)(f.lsn)(f.size)(f.pos)(f.dir);
        sync_strings(ar, f.entries);
        ar(f.dir_pos)(f.write)(f.async_pending)(f.async_result);
      }
    } else {
      for (auto& [fd, f] : files)
        if (f.host) std::fclose(f.host);
      files.clear();
      for (u32 i = 0; i < n; ++i) {
        u32 k = 0;
        File f;
        ar(k)(f.path)(f.disc)(f.lsn)(f.size)(f.pos)(f.dir);
        sync_strings(ar, f.entries);
        ar(f.dir_pos)(f.write)(f.async_pending)(f.async_result);
        if (!f.disc && !f.dir && !f.path.empty()) {
          f.host = std::fopen(f.path.c_str(), f.write ? "r+b" : "rb");
          if (f.host) std::fseek(f.host, static_cast<long>(f.pos), SEEK_SET);
        }
        files[k] = std::move(f);
      }
    }
  }
  if (!saving) mpeg_reset();  // a state holds no movie: what the machine was decoding when it was loaded is gone
  ge->sync(ar);
  hle_sdk_sync(*this, ar);
  hle_atrac_sync(*this, ar);
  hle_sas_sync(ar);
  hle_misc_sync(ar);
  if (sync_extra) sync_extra(ar);
  ar.tag(0x50535032);
  if (!saving) {
    vblank_waiters.clear();
    in_interrupt = false;
    guest_nesting = 0;
    recompute_next_event();
  }
}

void Machine::reload_from_pending() {
  for (auto& [id, t] : threads)
    if (t->host.joinable()) t->host.join();
  const std::vector<u8> payload = std::move(pending_load);
  pending_load.clear();
  load_pending = false;
  Ar ar(payload.data(), payload.size());
  u8 at_idle = 0;
  ar(at_idle);
  sync(ar);
  if (!ar.ok() || ar.left() != 0 || !cur) {
    std::fprintf(stderr, "psprt: a state that passed its checks does not fit this machine\n");
    std::abort();
  }
  resetting = false;
  start_resumed_threads();
  {
    std::unique_lock<std::mutex> lk(baton);
    cur->go = true;
    cur->cv.notify_one();
  }
  recompute_next_event();
}

// A thread of a loaded state, on a new host thread: it waits for the baton and then continues where it stopped.
void Machine::thread_resume_main(Thread* t, bool service_first, bool idle_first) {
  {
    std::unique_lock<std::mutex> lk(baton);
    t->cv.wait(lk, [&] { return t->go; });
    t->go = false;
  }
  s32 status = 0;
  try {
    if (quitting) throw GameQuit{};
    if (resetting) throw StateReset{};
    Cpu& c = *t->cpu;
    if (t->park == Park::Block || (service_first && t->park == Park::None)) {
      // Stopped at a block (or running one when the state was taken): the machine is serviced as it was about to be, then the block goes on.
      const u32 pc = c.pc;
      if (service_first) service(c);
      c.pc = pc;
      interpret_resume(c, pc, 0x08000000u, false);
    } else {
      // Inside an HLE call that blocked: the rest of block(), then the rest of the call, then the program goes on after the call.
      if (idle_first) {
        Thread* next = idle_until_ready(t);
        if (!next) {
          stop_flag = true;
          quitting = true;
          throw GameQuit{};
        }
        yield_to(next);
      }
      t->park = Park::None;
      if (t->kill) {
        t->kill = false;
        throw ThreadExit{0};
      }
      const s32 result = t->wait_result;
      if (t->wait_cb && !pending_callbacks.empty()) run_callbacks(t);
      finish_cont(t, c, result);
      if (PSPRT_UNLIKELY(need_resched)) preempt_check();
      c.pc = 0;
      if (*c.clock >= *c.next_event) service(c);
      t->in_hle = false;
      interpret_resume(c, c.r[31], 0x08000000u, true);
    }
    status = static_cast<s32>(t->cpu->r[2]);
  } catch (const ThreadExit& e) {
    if (t->terminated) {
      t->terminated = false;
      return;
    }
    status = e.status;
  } catch (const GameQuit&) {
    if (!quitting) quitting = true;
    return;
  } catch (const StateReset&) {
    return;
  }
  finish_thread(t, status);
}

// What each blocking HLE function does after its wait (see Cont).
void Machine::finish_cont(Thread* t, Cpu& c, s32 result) {
  switch (t->cont) {
    case Cont::Keep: break;
    case Cont::RetResult: c.r[2] = static_cast<u32>(result); break;
    case Cont::RetZero: c.r[2] = 0; break;
    case Cont::Audio: {
      Audio::Channel& ch = audio.ch[t->cont_a & 7];
      ch.busy_until = std::max(ch.busy_until, clock) + t->cont_b;
      c.r[2] = 0;
      break;
    }
    case Cont::Mutex:
      mutex_wait_ended(*this, t->cont_a, t->cont_b != 0, t, result);
      c.r[2] = static_cast<u32>(result);
      break;
  }
}

// The host threads of a loaded state: the ones that have run get a thread that resumes them, the ones that have not start from their entry.
void Machine::start_resumed_threads() {
  for (auto& [id, t] : threads) {
    if (t->state == Thread::State::Dormant || t->state == Thread::State::Dead) continue;
    Thread* raw = t.get();
    raw->go = false;
    if (!raw->started) {
      raw->host = std::thread([this, raw] { thread_main(raw); });
      continue;
    }
    const bool is_cur = raw == cur;
    const bool service_first = is_cur && raw->park == Park::None;
    const bool idle_first = is_cur && raw->park == Park::Hle;
    raw->host = std::thread([this, raw, service_first, idle_first] { thread_resume_main(raw, service_first, idle_first); });
  }
}

}  // namespace psprt
