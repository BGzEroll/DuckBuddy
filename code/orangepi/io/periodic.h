#pragma once
#include "hardware.h"
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace direct {
class Periodic {
  Hardware &hw;
  std::mutex guard;
  std::condition_variable ready;
  std::thread worker;
  std::atomic<bool> stop_requested{false};
  Observation shared{};
  Target pending{};
  uint32_t started = 0;
  void run(Plan plan);

public:
  explicit Periodic(Hardware &h) : hw(h) {}
  ~Periodic() { stop(); }
  void start(Plan plan);
  void stop();
  bool latest(Observation &out);
  bool wait(Observation &out, unsigned stride = 1);
  bool submit(const Target &command);
};
} // namespace direct
