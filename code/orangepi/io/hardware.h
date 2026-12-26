#pragma once
#include "direct.h"
#include <array>

namespace direct {
using servo_ids = std::array<uint8_t, count>;
struct observation {
  imu_sample imu;
  std::array<servo::feedback, count> joints;
  uint64_t scheduled, start, servo_done, finish;
  uint32_t tick, skipped;
  uint16_t sequence, updated, slow_mask;
  bool valid, transmitted;
};
struct cycle_plan {
  unsigned hz = 50, width = 15, slow = 0, group = count;
  bool imu_first = false;
};
struct control_target {
  uint32_t tick;
  uint64_t until_ns;
  std::array<servo::goal, count> goals;
  bool positions_only;
};
struct hardware {
  serial_bus bus;
  servo_ids ids;
  bool open(const servo_ids &list, uint8_t *registers);
  bool sample(observation &o, const cycle_plan &plan,
              const control_target &target = {});
  bool finish();

private:
  unsigned cursor = 0;
  imu_sample previous{};
};
} // namespace direct
