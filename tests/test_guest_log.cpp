// SPDX-License-Identifier: GPL-3.0-or-later
// The guest log behind the control command `waitlog`: matching from a cursor, no match for lines before it, timeout, a waiter woken by a
// writer on another thread. No game data.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <regex>
#include <thread>

#include "ps2rt/guest_log.hpp"

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

using ps2rt::GuestLog;

static void test_cursor() {
  GuestLog log;
  log.add("setup mapfile name -----> [map/gle_d00.pkb]");
  const std::uint64_t after_first = log.count();
  log.add("something else");
  log.add("setup mapfile name -----> [map/gle_d01e.pkb]");
  const std::regex re(R"(mapfile.*map/gle_d01e\.pkb)");
  std::string line;
  // from the start, the first map is not the one asked for, the third line is
  std::uint64_t c = 0;
  CHECK(log.wait(re, c, [] { return true; }, line));
  CHECK(line.find("gle_d01e") != std::string::npos);
  CHECK(c == 3);
  // a cursor past the match does not see it again
  CHECK(!log.wait(re, c, [] { return true; }, line));
  // a cursor taken before it does
  c = after_first;
  CHECK(log.wait(re, c, [] { return true; }, line));
  // a cursor taken now skips everything printed before
  c = log.count();
  CHECK(!log.wait(std::regex("mapfile"), c, [] { return true; }, line));
}

static void test_timeout_and_wake() {
  GuestLog log;
  std::uint64_t c = log.count();
  std::string line;
  int polls = 0;
  CHECK(!log.wait(std::regex("never"), c, [&] { return ++polls > 3; }, line));
  CHECK(polls > 3);
  std::atomic<bool> got{false};
  std::thread waiter([&] {
    std::uint64_t cur = 0;
    std::string l;
    got = log.wait(std::regex("^go$"), cur, [] { return false; }, l);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  log.add("not yet");
  log.add("go");
  waiter.join();
  CHECK(got);
}

static void test_overflow_keeps_the_newest() {
  GuestLog log;
  for (int i = 0; i < 6000; ++i) log.add("line " + std::to_string(i));
  std::uint64_t c = 0;  // far behind: lines lost, the oldest kept one is next
  std::string line;
  CHECK(log.wait(std::regex("^line"), c, [] { return true; }, line));
  CHECK(line == "line " + std::to_string(6000 - 4096));
  c = 0;
  CHECK(log.wait(std::regex("^line 5999$"), c, [] { return true; }, line));
}

int main() {
  test_cursor();
  test_timeout_and_wake();
  test_overflow_keeps_the_newest();
  if (g_failures) return 1;
  std::puts("guest log: ok");
  return 0;
}
