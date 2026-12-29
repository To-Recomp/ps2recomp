// SPDX-License-Identifier: GPL-3.0-or-later
// EE kernel core: the thread table, the scheduler with its baton, interrupt delivery and the clock.
#include "kernel_impl.hpp"

#include "ps2rt/thread_name.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <limits>

namespace ps2rt {

namespace {

class HostClock : public Clock {
public:
  u64 now_ns() override {
    using namespace std::chrono;
    return static_cast<u64>(duration_cast<nanoseconds>(steady_clock::now() - start_).count());
  }
  void wait_until(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, u64 until_ns) override {
    cv.wait_until(lock, start_ + std::chrono::nanoseconds(until_ns));
  }

private:
  std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();
};

constexpr u64 kNever = std::numeric_limits<u64>::max();

}  // namespace

thread_local void* tl_self = nullptr;

Kernel::Kernel(Memory& mem, KernelConfig config) : mem_(mem), cfg_(config) {
  if (cfg_.clock) {
    clock_ = cfg_.clock;
  } else {
    owned_clock_ = std::make_unique<HostClock>();
    clock_ = owned_clock_.get();
  }
  idle_cpu_.mem = &mem_;
  idle_cpu_.user = this;
  if (cfg_.vblank_hz > 0) next_vblank_ns_ = clock_->now_ns() + static_cast<u64>(1e9 / cfg_.vblank_hz);
}

Kernel::~Kernel() {
  {
    std::lock_guard<std::mutex> g(mu_);
    shutdown_ = true;
    wake_all();
  }
  for (auto& t : threads_) {
    if (t.second->host.joinable()) t.second->host.join();
  }
}

void Kernel::on_syscall(int number, std::function<void(Cpu&)> handler) { overrides_[number] = std::move(handler); }

void Kernel::raise_intc(unsigned cause) {
  {
    std::lock_guard<std::mutex> g(mu_);
    raised_.push_back({0, cause});
  }
  cv_.notify_all();
}

void Kernel::raise_dmac(unsigned channel) {
  {
    std::lock_guard<std::mutex> g(mu_);
    raised_.push_back({1, channel});
  }
  cv_.notify_all();
}

void Kernel::dmac_acknowledge(u32 channels) {
  std::lock_guard<std::mutex> g(mu_);
  dmac_deferred_ &= ~channels;
}

u32 Kernel::thread_pc(s32 id) {
  std::lock_guard<std::mutex> g(mu_);
  Thread* t = find(id);
  return t ? t->cpu.pc_hint : 0;
}

bool Kernel::thread_info(s32 id, ThreadState& state, s32& priority, s32& wakeups) {
  std::lock_guard<std::mutex> g(mu_);
  Thread* t = find(id);
  if (!t) return false;
  state = t->state;
  priority = t->priority;
  wakeups = t->wakeups;
  return true;
}

std::string Kernel::describe_threads() {
  std::lock_guard<std::mutex> g(mu_);
  std::string out;
  for (const auto& t : threads_) {
    const Thread& th = *t.second;
    if (th.deleted) continue;
    char line[160];
    std::snprintf(line, sizeof line, "thread %d: state %u priority %d wait %u(%d) last function entered 0x%08x, ra 0x%08x, wakeups %d, status 0x%x%s\n", th.id,
                  static_cast<unsigned>(th.state), th.priority, static_cast<unsigned>(th.wait), th.wait_id, th.cpu.pc_hint, th.cpu.r[31].w[0], th.wakeups, th.cpu.cop0[12],
                  th.id == current_ ? " [running]" : "");
    out += line;
    std::snprintf(line, sizeof line, "  regs: v0 %08x v1 %08x a0 %08x a1 %08x a2 %08x a3 %08x t0 %08x t1 %08x t2 %08x t3 %08x\n", th.cpu.r[2].w[0], th.cpu.r[3].w[0], th.cpu.r[4].w[0],
                  th.cpu.r[5].w[0], th.cpu.r[6].w[0], th.cpu.r[7].w[0], th.cpu.r[8].w[0], th.cpu.r[9].w[0], th.cpu.r[10].w[0], th.cpu.r[11].w[0]);
    out += line;
    std::snprintf(line, sizeof line, "        s0 %08x s1 %08x s2 %08x s3 %08x s4 %08x s5 %08x sp %08x gp %08x\n", th.cpu.r[16].w[0], th.cpu.r[17].w[0], th.cpu.r[18].w[0], th.cpu.r[19].w[0],
                  th.cpu.r[20].w[0], th.cpu.r[21].w[0], th.cpu.r[29].w[0], th.cpu.r[28].w[0]);
    out += line;
    // Return addresses found near the top of the stack: where the thread came from.
    const u32 sp = th.cpu.r[29].w[0];
    std::string chain = "  stack:";
    for (u32 k = 0; k < 96 && chain.size() < 300; ++k) {
      const u32 w = mem_.rd<u32>(sp + 4 * k);
      if (w >= 0x100000 && w < 0x2d0000 && (w & 3) == 0) {
        char b[16];
        std::snprintf(b, sizeof b, " %x", w);
        chain += b;
      }
    }
    out += chain + "\n";
  }
  {
    std::string c = "dmac raised:";
    for (int i = 0; i < 16; ++i) if (dmac_raised_[i]) c += " " + std::to_string(i) + "=" + std::to_string(dmac_raised_[i]);
    out += c + "\n";
    c = "intc raised:";
    for (int i = 0; i < 16; ++i) if (intc_raised_[i]) c += " " + std::to_string(i) + "=" + std::to_string(intc_raised_[i]);
    out += c + "\n";
  }
  char line[200];
  std::snprintf(line, sizeof line, "intc mask 0x%x stat 0x%x, dmac mask 0x%x deferred 0x%x\n", intc_mask_, intc_stat_.load(), dmac_mask_, dmac_deferred_);
  out += line;
  for (const auto& h : handlers_) {
    std::snprintf(line, sizeof line, "handler %s cause %u func 0x%08x arg 0x%08x %s\n", h->kind == 0 ? "intc" : h->kind == 1 ? "dmac" : "sbus", h->cause, h->func, h->arg,
                  h->enabled ? "enabled" : "disabled");
    out += line;
  }
  return out;
}

u32 Kernel::sample_pc() {
  std::lock_guard<std::mutex> g(mu_);
  const auto it = threads_.find(current_);
  return it == threads_.end() ? 0 : it->second->cpu.pc_hint;
}

Kernel::Thread* Kernel::find(s32 id) {
  const auto it = threads_.find(id);
  return it == threads_.end() || it->second->deleted ? nullptr : it->second.get();
}

Kernel::Thread& Kernel::self() {
  if (!tl_self) throw Fault("kernel call from a host thread that is not an EE thread");
  return *static_cast<Thread*>(tl_self);
}

void Kernel::fail(const std::string& why) {
  if (fault_.empty()) fault_ = why;
  shutdown_ = true;
  wake_all();
}

void Kernel::wake_all() {
  cv_.notify_all();
  done_cv_.notify_all();
  for (auto& t : threads_) t.second->cv.notify_all();
}

// ---- ready queues -----------------------------------------------------------------------------------------------------

void Kernel::make_ready(Thread& t, bool front) {
  t.state = ThreadState::Ready;
  t.wait = WaitKind::None;
  auto& q = ready_[t.priority];
  if (front) q.push_front(&t);
  else q.push_back(&t);
}

void Kernel::unready(Thread& t) {
  const auto it = ready_.find(t.priority);
  if (it == ready_.end()) return;
  auto& q = it->second;
  q.erase(std::remove(q.begin(), q.end(), &t), q.end());
  if (q.empty()) ready_.erase(it);
}

Kernel::Thread* Kernel::pick_ready() {
  for (auto& p : ready_) {
    if (!p.second.empty()) return p.second.front();
  }
  return nullptr;
}

// ---- baton ------------------------------------------------------------------------------------------------------------

void Kernel::hand_over(std::unique_lock<std::mutex>& lk) {
  for (;;) {
    if (shutdown_) {
      current_ = 0;
      wake_all();
      return;
    }
    pump();
    if (!timeline_due_.empty()) {
      current_ = -1;
      run_timeline(lk);
      continue;
    }
    if (!pending_.empty()) {
      current_ = -1;
      run_pending(idle_cpu_, lk);  // handlers fired while nobody runs; they may make threads ready
      continue;
    }
    if (Thread* t = pick_ready()) {
      unready(*t);
      t->state = ThreadState::Running;
      current_ = t->id;
      t->cv.notify_one();  // only the thread that gets the baton wakes: the others stay parked on their own variables
      return;
    }
    if (!idle_devices_.empty()) {
      for (auto& f : idle_devices_) f(clock_->now_ns(), raised_);
      if (!raised_.empty()) continue;  // pump() turns them into handler calls
    }
    bool alive = false;
    for (auto& t : threads_) alive = alive || (!t.second->deleted && t.second->state != ThreadState::Dormant);
    if (!alive) {
      current_ = 0;
      done_ = true;
      done_cv_.notify_all();
      return;
    }
    const u64 deadline = next_deadline();
    if (deadline == kNever) {
      fail("deadlock: every thread is waiting and nothing is due to wake one");
      continue;
    }
    current_ = -1;
    clock_->wait_until(lk, cv_, deadline);
  }
}

void Kernel::block(std::unique_lock<std::mutex>& lk, Thread& me) {
  hand_over(lk);
  me.cv.wait(lk, [&] { return current_ == me.id || me.terminated || shutdown_; });
  if (me.terminated || shutdown_) throw ThreadExit{};
}

void Kernel::yield_if_urgent(std::unique_lock<std::mutex>& lk, Thread& me) {
  if (dispatch_disabled_ || in_interrupt_ || me.state != ThreadState::Running) return;
  Thread* best = pick_ready();
  if (best && best->priority < me.priority) {
    make_ready(me, true);  // a preempted thread keeps its place at the head of its queue
    block(lk, me);
  }
}

void Kernel::thread_main(Thread* t) {
  name_this_thread("ps2-ee");
  tl_self = t;
  std::unique_lock<std::mutex> lk(mu_);
  t->cv.wait(lk, [&] { return current_ == t->id || t->terminated || shutdown_; });
  if (t->terminated || shutdown_) return;
  lk.unlock();
  bool faulted = false;
  std::string why;
  try {
    t->body(t->cpu);
  } catch (const ThreadExit&) {
  } catch (const Fault& f) {
    faulted = true;
    char where[64];
    std::snprintf(where, sizeof where, " (last function entered: 0x%08x)", t->cpu.pc_hint);
    why = std::string(f.what()) + where;
  } catch (const std::exception& e) {
    faulted = true;
    why = e.what();
  }
  lk.lock();
  if (faulted) {
    fail(why);
    return;
  }
  if (shutdown_ || t->terminated) return;
  t->state = ThreadState::Dormant;
  t->wait = WaitKind::None;
  if (t->delete_on_exit) t->deleted = true;
  hand_over(lk);
}

void Kernel::run(const std::function<void(Cpu&)>& main) {
  hooks().syscall = [](Cpu& c, u32 pc) { static_cast<Kernel*>(c.user)->syscall(c, pc); };
  hooks().preempt = [](Cpu& c) { static_cast<Kernel*>(c.user)->preempt(c); };
  hooks().now_ns = [](Cpu& c) { return static_cast<Kernel*>(c.user)->now_ns(); };
  {
    std::unique_lock<std::mutex> lk(mu_);
    shutdown_ = false;
    done_ = false;
    fault_.clear();
    auto t = std::make_unique<Thread>();
    t->id = next_thread_++;
    t->priority = t->init_priority = 1;
    t->body = main;
    t->cpu.mem = &mem_;
    t->cpu.user = this;
    t->cpu.cop0[12] = cfg_.initial_status;
    t->cpu.r[29].d[0] = cfg_.main_stack_top;
    Thread* tp = t.get();
    threads_[tp->id] = std::move(t);
    tp->host = std::thread(&Kernel::thread_main, this, tp);
    make_ready(*tp);
    hand_over(lk);
    done_cv_.wait(lk, [&] { return done_ || shutdown_; });
    shutdown_ = true;
    wake_all();
  }
  for (auto& t : threads_) {
    if (t.second->host.joinable()) t.second->host.join();
  }
  std::lock_guard<std::mutex> g(mu_);
  if (!fault_.empty()) {
    const std::string f = fault_;
    fault_.clear();
    throw Fault(f);
  }
}

// ---- time and interrupts ------------------------------------------------------------------------------------------------

void Kernel::pump() {
  const u64 now = clock_->now_ns();
  if (cfg_.vblank_hz > 0) {
    const u64 period = static_cast<u64>(1e9 / cfg_.vblank_hz);
    while (now >= next_vblank_ns_) {
      if (!vblank_end_next_) {
        raised_.push_back({0, 2});
        vblank_count_.fetch_add(1, std::memory_order_relaxed);
        if (vsync_flag1_) mem_.wr<u32>(vsync_flag1_, 1);
        if (vsync_flag2_) mem_.wr<u32>(vsync_flag2_, 1);
        vblank_end_next_ = true;
        next_vblank_ns_ += period / 2;
      } else {
        raised_.push_back({0, 3});
        vblank_end_next_ = false;
        next_vblank_ns_ += period - period / 2;
      }
    }
  }
  for (auto it = alarms_.begin(); it != alarms_.end();) {
    if (it->second->due_ns <= now) {
      pending_.push_back({it->second->func, static_cast<u32>(it->second->id), it->second->ticks, it->second->arg, 0});
      it = alarms_.erase(it);
    } else {
      ++it;
    }
  }
  for (auto it = timeline_.begin(); it != timeline_.end();) {
    if (it->at <= now) {
      timeline_due_.push_back(std::move(*it));
      it = timeline_.erase(it);
    } else {
      ++it;
    }
  }
  for (auto& d : devices_) d.due = d.tick(now, raised_);
  for (const auto& r : raised_) {
    if (r.first == 0) {
      intc_stat_ |= 1u << r.second;
      ++intc_raised_[r.second & 15];
      if (r.second == 2) gs_csr_ ^= (1u << 13);  // the field flag alternates at every vertical blank
      if (r.second == 2) gs_csr_ |= 8;           // VSINT
    }
  }
  for (const auto& r : raised_) {
    if (r.first == 1) ++dmac_raised_[r.second & 15];
    const u32 mask = r.first == 0 ? intc_mask_ : dmac_mask_;
    if (!((mask >> r.second) & 1u)) {
      if (r.first == 1) dmac_deferred_ |= 1u << r.second;  // a DMA completion waits for its channel to be enabled
      continue;
    }
    for (const auto& h : handlers_) {
      if (h->kind == static_cast<u32>(r.first) && h->cause == r.second && h->enabled) pending_.push_back({h->func, r.second, h->arg, 0, 0});
    }
  }
  raised_.clear();
}

u64 Kernel::next_deadline() {
  u64 d = kNever;
  for (const auto& a : alarms_) d = std::min(d, a.second->due_ns);
  if (cfg_.vblank_hz > 0) d = std::min(d, next_vblank_ns_);
  for (const auto& dev : devices_) d = std::min(d, dev.due);
  for (const auto& t : timeline_) d = std::min(d, t.at);
  return d;
}

void Kernel::run_handler(Cpu& base, const Pending& p) {
  if (cfg_.trace_syscalls) std::fprintf(stderr, "  [handler 0x%08x cause %u arg 0x%08x]\n", p.func, p.a0, p.a1);
  Cpu h = base;
  h.r[29].d[0] = cfg_.interrupt_stack_top;
  h.r[4].d[0] = static_cast<u64>(static_cast<s64>(static_cast<s32>(p.a0)));
  h.r[5].d[0] = p.a1;
  h.r[6].d[0] = p.a2;
  h.r[7].d[0] = p.a3;
  h.budget = 4096;  // a handler runs in slices like a thread: at the end of one the kernel advances the devices (a handler that waits for a DMA channel needs that), it never switches threads or nests interrupts
  struct Charge {  // the handler's own instructions take guest time too
    Kernel* k;
    Cpu& h;
    int* saved;  // device reads spend the budget of what runs: the handler's, not the interrupted thread's (which nothing checks until the handler ends)
    ~Charge() {
      running_budget = saved;
      k->charge(static_cast<u64>(4096 - h.budget));
    }
  } charge{this, h, running_budget};
  running_budget = &h.budget;
  call(h, p.func);
}

void Kernel::charge(u64 polls) {
  if (cfg_.ns_per_poll) clock_->advance(polls * cfg_.ns_per_poll);
}

void Kernel::at(u64 at_ns, std::function<void()> fn) {
  {
    std::lock_guard<std::mutex> g(mu_);
    timeline_.push_back({at_ns, std::move(fn)});
  }
  cv_.notify_all();
}

void Kernel::run_timeline(std::unique_lock<std::mutex>& lk) {
  std::vector<Timed> work;
  work.swap(timeline_due_);
  lk.unlock();
  try {
    for (auto& t : work) t.fn();
  } catch (...) {
    lk.lock();
    throw;
  }
  lk.lock();
}

void Kernel::run_pending(Cpu& base, std::unique_lock<std::mutex>& lk) {
  in_interrupt_ = true;
  std::vector<Pending> work;
  work.swap(pending_);
  lk.unlock();
  try {
    for (const Pending& p : work) run_handler(base, p);
  } catch (...) {
    lk.lock();
    in_interrupt_ = false;
    throw;
  }
  lk.lock();
  in_interrupt_ = false;
}

void Kernel::deliver(Cpu& base, std::unique_lock<std::mutex>& lk) {
  if (in_interrupt_ || pending_.empty()) return;
  run_pending(base, lk);
}

void Kernel::preempt(Cpu& c) {
  std::unique_lock<std::mutex> lk(mu_);
  if (shutdown_) throw ThreadExit{};
  Thread& me = self();
  charge(static_cast<u64>(slice_polls));
  pump();
  if (!timeline_due_.empty()) run_timeline(lk);
  if (!pending_.empty() && (c.cop0[12] & 0x10000)) deliver(c, lk);
  yield_if_urgent(lk, me);
}

}  // namespace ps2rt
