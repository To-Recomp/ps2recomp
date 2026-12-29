// SPDX-License-Identifier: GPL-3.0-or-later
// The rules that keep a paused game still while a save state action waits (a refused action must not leave the machine running).
#include <chrono>
#include <cstdio>
#include <thread>

#include "ps2rt/state_jobs.hpp"

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

int main() {
  using namespace ps2rt;
  using namespace std::chrono;
  steady_clock::time_point now{};
  now += hours(1);
  StateJobs jobs(milliseconds(1000), [&] { return now; });

  // A save that can never be taken (a movie decoder is set up): refused at once, the paused machine never runs on, and the window thread gets its answer.
  StateJobs::Answer got;
  std::thread w([&] { got = jobs.request(true, 1, seconds(5)); });
  while (!jobs.pending()) std::this_thread::sleep_for(milliseconds(1));
  CHECK(!jobs.run_on(true));
  w.join();
  CHECK(!got.ok && got.msg == StateMessage::NotNow);
  CHECK(!jobs.pending() && !jobs.run_on(true) && !jobs.run_on(false));

  // A save that may still succeed runs the machine on, for a bounded time; then it is refused and the pause holds again.
  std::thread w2([&] { got = jobs.request(true, 2, seconds(5)); });
  while (!jobs.pending()) std::this_thread::sleep_for(milliseconds(1));
  CHECK(jobs.run_on(false));
  now += milliseconds(900);
  CHECK(jobs.run_on(false));
  now += milliseconds(200);
  CHECK(!jobs.run_on(false));
  w2.join();
  CHECK(!got.ok && !jobs.pending());

  // A load is never hopeless: it runs on like any action until the budget ends; when the machine is ready it is taken and answered.
  std::thread w3([&] { got = jobs.request(false, 3, seconds(5)); });
  while (!jobs.pending()) std::this_thread::sleep_for(milliseconds(1));
  CHECK(jobs.run_on(true));
  StateJobs::Job j;
  CHECK(!jobs.take([](const StateJobs::Job&) { return false; }, j));  // not ready yet
  CHECK(jobs.take([](const StateJobs::Job& x) { return !x.save; }, j) && !j.save && j.slot == 3);
  jobs.answer(true, StateMessage::Loaded);
  w3.join();
  CHECK(got.ok && got.msg == StateMessage::Loaded && !jobs.pending());

  // No window waiting (scripted): taken and answered without anyone listening.
  jobs.post_scripted(true, 4);
  CHECK(!jobs.take([](const StateJobs::Job& x) { return !x.save; }, j));  // a save waits for a safe point
  CHECK(jobs.take([](const StateJobs::Job&) { return true; }, j) && j.scripted && j.slot == 4);
  jobs.answer(true, StateMessage::Saved);

  // The window gives up waiting: the action is withdrawn.
  CHECK(!jobs.request(true, 1, milliseconds(20)).ok && !jobs.pending());
  if (g_failures) return 1;
  std::puts("state jobs tests passed");
  return 0;
}
