#pragma once
#include "direct.h"
#include <array>

namespace direct {
using Ids = std::array<uint8_t, count>;
struct Observation {
  Sample imu;
  std::array<servo::Feedback, count> joints;
  uint64_t scheduled, start, servo_done, finish;
  uint32_t tick, skipped;
  uint16_t sequence, updated, slow_mask;
  bool valid, transmitted;
};
struct Plan {
  unsigned hz = 50, width = 15, slow = 0, group = count;
  bool imu_first = false;
  int cpu = -1;
};
struct Target {
  uint32_t tick;
  uint64_t until_ns;
  std::array<servo::Goal, count> goals;
  bool positions_only;
};
struct Hardware {
  Bus bus;
  Ids ids;
  bool open(const Ids &list, uint8_t *registers);
  bool sample(Observation &o, const Plan &plan, const Target &target = {});
  bool finish();

private:
  unsigned cursor = 0;
  Sample previous{};
};
} // namespace direct
