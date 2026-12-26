#include "hardware.h"
#include <algorithm>
namespace direct {
bool hardware::open(const servo_ids &list, uint8_t *r) {
  ids = list;
  uint32_t info[9];
  return bus.open_port() && bus.call(pdb_device, info, sizeof info) &&
         info[0] == 1 && info[1] == 1 && info[6] == PDB_MARK &&
         info[7] == PDB_APP && bus.inventory(ids.data(), r);
}
bool hardware::finish() {
  uint8_t r[71 * count];
  return !bus.blocked && bus.inventory(ids.data(), r);
}
bool hardware::sample(observation &o, const cycle_plan &plan,
                      const control_target &target) {
  o.start = now();
  o.valid = o.transmitted = false;
  o.updated = o.slow_mask = 0;
  if (target.tick && target.tick == o.tick && o.start < target.until_ns) {
    servo::frame frame;
    if (!frame.goals(ids.data(), count, target.goals.data(),
                     target.positions_only) ||
        !bus.send(frame))
      return false;
    o.transmitted = true;
  }
  if (plan.imu_first && !bus.snapshot(o.imu))
    return false;
  uint8_t raw[count * 15];
  bool full = plan.width == 15;
  if (!plan.group || (!full && plan.width != 4) || plan.slow > count)
    return false;
  for (unsigned i = 0; i < count;) {
    unsigned n = std::min(plan.group, count - i);
    bool ok = bus.read(ids.data() + i, n, 56, plan.width, raw);
    uint32_t t = now() / 1000;
    for (unsigned j = 0; j < n; ++j) {
      if (bus.missing & (1u << j))
        continue;
      if (!o.joints[i + j].fast(raw + plan.width * j, t, full))
        return false;
      o.updated |= 1u << (i + j);
    }
    if (!ok)
      return false;
    i += n;
  }
  o.servo_done = now();
  if (full)
    o.slow_mask = o.updated;
  else if (plan.slow) {
    uint8_t list[count];
    for (unsigned i = 0; i < plan.slow; ++i)
      list[i] = ids[(cursor + i) % count];
    if (!bus.read(list, plan.slow, 62, 9, raw))
      return false;
    uint32_t t = now() / 1000;
    for (unsigned i = 0; i < plan.slow; ++i) {
      if (!o.joints[cursor].slow(raw + 9 * i, t))
        return false;
      o.slow_mask |= 1u << cursor;
      cursor = (cursor + 1) % count;
    }
  }
  if (!plan.imu_first && !bus.snapshot(o.imu))
    return false;
  o.finish = now();
  o.sequence = bus.sequence;
  auto &s = o.imu;
  if (previous.tick_us &&
      (s.a.ticks <= previous.a.ticks || s.f.ticks <= previous.f.ticks ||
       int32_t(s.a.sequence - previous.a.sequence) <= 0 ||
       int32_t(s.f.sequence - previous.f.sequence) <= 0 ||
       int32_t(s.snapshot_us - previous.snapshot_us) <= 0))
    return false;
  previous = s;
  o.valid = true;
  return true;
}
} // namespace direct
