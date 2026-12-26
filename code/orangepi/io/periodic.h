#pragma once
#include "hardware.h"
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace direct {
class periodic {
  hardware &hw;
  std::mutex guard;
  std::condition_variable ready;
  std::thread worker;
  std::atomic<bool> stop_requested{false};
  observation shared{};
  control_target pending{};
  uint32_t started = 0;
  void run(cycle_plan plan);

public:
  explicit periodic(hardware &h) : hw(h) {}
  ~periodic() { stop(); }
  void start(cycle_plan plan);
  void stop();
  bool latest(observation &out);
  bool wait(observation &out);
  bool submit(const control_target &command);
};
} // namespace direct
