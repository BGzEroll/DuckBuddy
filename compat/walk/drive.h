#pragma once
#include "../../code/orangepi/driver/allow.h"
#include "../../code/orangepi/io/hardware.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace direct {
// Joint bits follow the supplied ID list, never the numerical value of an ID.
struct drive {
  static constexpr int max_error = 320;
  hardware &hw;
  uint16_t active = 0;
  std::array<servo::goal, count> last{};
  uint16_t limit = 0, speed = 0;

  // RAM changes are infrequent. Confirm every ID before proceeding.
  bool ram(uint16_t mask, unsigned addr, unsigned width,
           const uint8_t *values) {
    if (!mask)
      return true;
    uint8_t ids[count], data[2 * count], check[2 * count];
    unsigned n = 0;
    for (unsigned j = 0; j < count; ++j) {
      if (!(mask & (1u << j)))
        continue;
      ids[n] = hw.ids[j];
      memcpy(data + n * width, values + j * width, width);
      ++n;
    }
    servo::frame f;
    if (!(n == 1 ? f.write(ids[0], addr, data, width)
                 : f.sync_write(ids, n, addr, width, data)) ||
        !hw.bus.send(f) || !hw.bus.read(ids, n, addr, width, check) ||
        memcmp(data, check, n * width)) {
      fprintf(stderr, "RAM %u verification failed mask=%04x\n", addr, mask);
      return false;
    }
    return true;
  }
  bool gain(uint16_t mask, const uint8_t *kp) {
    uint8_t data[count * 2]{};
    for (unsigned j = 0; j < count; j++)
      data[j * 2] = kp[j];
    return ram(mask, 50, 2, data);
  }
  bool release(uint16_t mask) {
    uint8_t off[count]{};
    if (!ram(mask, 40, 1, off))
      return false;
    active &= ~mask;
    return true;
  }
  bool goals(uint16_t mask) {
    uint8_t ids[count];
    servo::goal g[count];
    unsigned n = 0;
    for (unsigned j = 0; j < count; j++) {
      if (!(mask & (1u << j)))
        continue;
      ids[n] = hw.ids[j];
      g[n++] = last[j];
    }
    servo::frame f;
    return f.goals(ids, n, g) && hw.bus.send(f);
  }
  bool arm(uint16_t mask, const uint8_t *kp) {
    if (!mask || (active & mask) || !gain(mask, kp))
      return false;
    observation o{};
    if (!hw.sample(o, {}) || now() - o.start > 16000000)
      return false;
    uint8_t on[count]{};
    for (unsigned j = 0; j < count; j++) {
      if (!(mask & (1u << j)))
        continue;
      auto &r = o.joints[j];
      if (r.moving || r.voltage < 64 || r.voltage > 84 || r.temperature >= 70)
        return false;
      last[j] = {uint16_t(r.position), limit, speed};
      on[j] = 1;
    }
    // Even a goal write may enable torque. Mark it before touching register 42.
    active |= mask;
    return goals(mask) && ram(mask, 40, 1, on);
  }
  bool feedback(const observation &o) const {
    for (unsigned j = 0; j < count; j++) {
      if (!(active & (1u << j)))
        continue;
      const auto &r = o.joints[j];
      // 67 can still be approaching the goal. Verify the actual command at
      // 42, including current and speed, when the two differ.
      const auto &goal = last[j];
      if (r.target != goal.position) {
        uint8_t block[6];
        if (!hw.bus.read(&hw.ids[j], 1, 42, 6, block) ||
            servo::value(block) != goal.position ||
            servo::value(block + 2) != goal.limit ||
            servo::value(block + 4) != goal.speed) {
          fprintf(stderr, "unconfirmed goal id=%u local=%d sent=%u\n",
                  hw.ids[j], r.target, goal.position);
          return false;
        }
      }
      if (std::abs(r.position - goal.position) > max_error ||
          std::abs(r.position - r.target) > max_error ||
          std::abs(r.current) > limit + limit / 2 || r.voltage < 60 ||
          r.voltage > 84 || r.temperature >= 70) {
        fprintf(stderr,
                "stop id=%u pos=%d target=%d sent=%u current=%d voltage=%u "
                "temp=%u\n",
                hw.ids[j], r.position, r.target, last[j].position, r.current,
                r.voltage, r.temperature);
        return false;
      }
    }
    return true;
  }
};
} // namespace direct
