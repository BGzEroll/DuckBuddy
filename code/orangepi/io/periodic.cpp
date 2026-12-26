#include "periodic.h"
#include <cerrno>
#include <ctime>
namespace direct {
void Periodic::start(Plan plan) {
  stop_requested = false;
  worker = std::thread(&Periodic::run, this, plan);
}
void Periodic::stop() {
  stop_requested = true;
  if (worker.joinable())
    worker.join();
}
bool Periodic::latest(Observation &out) {
  std::unique_lock<std::mutex> lock(guard, std::try_to_lock);
  if (!lock || !shared.tick || out.tick == shared.tick)
    return false;
  out = shared;
  return true;
}
bool Periodic::wait(Observation &out, unsigned stride) {
  std::unique_lock<std::mutex> lock(guard);
  if (!ready.wait_for(lock, std::chrono::milliseconds(180), [&] {
        return (shared.tick &&
                (!out.tick || uint32_t(shared.tick - out.tick) >= stride)) ||
               stop_requested.load();
      }))
    return false;
  out = shared;
  return out.valid;
}
bool Periodic::submit(const Target &command) {
  std::lock_guard<std::mutex> lock(guard);
  if (stop_requested || command.tick != started + 1 ||
      command.until_ns <= now())
    return false;
  pending = command;
  return true;
}
void Periodic::run(Plan plan) {
  pthread_setname_np(pthread_self(), "duck-io");
  if (plan.cpu >= 0) {
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    CPU_SET(plan.cpu, &cpus);
    pthread_setaffinity_np(pthread_self(), sizeof cpus, &cpus);
  }
  const uint64_t step = 1000000000 / plan.hz;
  Observation next{};
  uint64_t due = now();
  for (; !stop_requested; due += step) {
    timespec ts{long(due / 1000000000), long(due % 1000000000)};
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) ==
           EINTR) {
    }
    if (stop_requested)
      break;
    Target cmd{};
    {
      std::lock_guard<std::mutex> lock(guard);
      next.scheduled = due;
      next.tick = ++started;
      cmd = pending;
      pending.tick = 0;
    }
    Plan cycle = plan;
    if (next.tick == 1 && cycle.slow) {
      cycle.width = 15; // acquire all slow fields once, before the timed run
      due = now();
    }
    bool failed = !hw.sample(next, cycle, cmd);
    if (failed)
      hw.bus.recover_read();
    {
      std::lock_guard<std::mutex> lock(guard);
      uint64_t record[] = {next.scheduled, next.start,    next.servo_done,
                           next.finish,    next.tick,     next.skipped,
                           next.updated,   next.slow_mask};
      if (!hw.bus.audit('C', record, sizeof record)) {
        next.valid = false;
        stop_requested = true;
      }
      shared = next;
      if (failed)
        stop_requested = true;
    }
    ready.notify_all();
    if (next.tick == 1 && plan.slow)
      due = next.finish;
    auto end = now();
    if (end >= due + 2 * step) {
      auto skipped = (end - due) / step - 1;
      due += skipped * step;
      next.skipped += skipped;
    }
  }
}
} // namespace direct
