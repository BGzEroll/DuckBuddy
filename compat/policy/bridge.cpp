#include "../../code/orangepi/io/periodic.h"
#include "../walk/drive.h"
#include <cerrno>
#include <cstdlib>
#include <memory>
namespace shadow {
constexpr unsigned maximum = direct::count;
// ABI v1, Linux little-endian. All timestamps ending in _ns are
// CLOCK_MONOTONIC. Device clocks are independent, wrapping 32-bit microseconds
// and 64-bit IMU ticks.
struct Sample {
  uint64_t start_ns, finish_ns, ticks[2];
  uint32_t seq, granted, published[2], imu_seq[2], tick, ticket, late_ns;
  float tick_us, dt[2], accel[3], gyro[3], q[4], gravity[3], bias[3];
  uint32_t fast[maximum], slow[maximum];
  int16_t pos[maximum], speed[maximum], load[maximum], current[maximum],
      target[maximum];
  uint16_t request, written, updated, slow_mask;
  uint8_t voltage[maximum], temp[maximum], status[maximum], queued[maximum],
      moving[maximum];
  bool direct;
  uint64_t servo_done_ns;
};

struct Reader {
  direct::hardware hw;
  direct::periodic periodic{hw};
  direct::drive motors{hw};
  bool ground = false;
  bool just_armed = false;
  bool synchronous = false;
  bool finish() {
    periodic.stop();
    if (motors.active && ground) {
      fprintf(stderr, "ground hold: support robot before explicit release!\n");
      return false;
    }
    return motors.release(motors.active) && hw.finish();
  }
  direct::observation observation{};
  unsigned delivered = 0;
  direct::cycle_plan plan{};
  int start(const uint8_t *list, uint8_t *regs) {
    direct::servo_ids ids;
    memcpy(ids.data(), list, maximum);
    const char *hz = getenv("DUCK_IO_HZ");
    if (hz && !strcmp(hz, "100"))
      plan = {100, 4, 2};
    return hw.open(ids, regs) ? 0 : -EIO;
  }
  int next(Sample &v) {
    // At 50 Hz robotd owns the entire 20 ms transaction.
    if (synchronous) {
      ++observation.tick;
      if (!hw.sample(observation, {}) || !motors.feedback(observation))
        return -EIO;
      observation.scheduled = observation.start;
      just_armed = false;
    } else {
      if (!delivered)
        periodic.start(plan);
      if (!periodic.wait(observation))
        return -EIO;
    }
    auto &o = observation;
    auto &s = o.imu;
    if (o.transmitted || direct::now() - o.finish > 20000000)
      return -EIO;
    v = {};
    v.start_ns = o.start;
    v.finish_ns = o.finish;
    v.servo_done_ns = o.servo_done;
    v.tick = o.tick;
    v.seq = ++delivered;
    v.request = o.sequence;
    v.late_ns = o.start - o.scheduled;
    v.granted = s.snapshot_us;
    v.updated = o.updated;
    v.slow_mask = o.slow_mask;
    v.tick_us = s.tick_us;
    auto &a = s.a;
    auto &f = s.f;
    v.ticks[0] = a.ticks;
    v.ticks[1] = f.ticks;
    v.published[0] = a.published_us;
    v.published[1] = f.published_us;
    v.imu_seq[0] = a.sequence;
    v.imu_seq[1] = f.sequence;
    v.dt[0] = a.dt_s;
    v.dt[1] = f.dt_s;
    memcpy(v.accel, &a.accel, 12);
    memcpy(v.gyro, &a.gyro, 12);
    memcpy(v.q, &f.q, 16);
    memcpy(v.gravity, &f.gravity, 12);
    memcpy(v.bias, &f.bias, 12);

    for (unsigned i = 0; i < maximum; i++) {
      auto &r = o.joints[i];
      v.fast[i] = r.fast_us;
      v.slow[i] = r.slow_us;
      v.pos[i] = r.position;
      v.speed[i] = r.speed;
      v.load[i] = r.load;
      v.voltage[i] = r.voltage;
      v.temp[i] = r.temperature;
      v.queued[i] = r.queued;
      v.status[i] = r.status;
      v.moving[i] = r.moving;
      v.target[i] = r.target;
      v.current[i] = r.current;
    }
    v.direct = true;
    return 0;
  }
};
} // namespace shadow
using shadow::Reader;
using shadow::Sample;
extern "C" {
int ro_open_v1(Reader **out, const uint8_t *ids, uint8_t *regs, unsigned size) {
  if (size != sizeof(Sample))
    return -EINVAL;
  auto p = std::make_unique<Reader>();
  if (auto rc = p->start(ids, regs))
    return rc;
  *out = p.release();
  return 0;
}

void sample_on_tick(Reader *r) { r->synchronous = r->plan.hz == 50; }
int ro_seed_v1(Reader *r, Sample *v) { return r->next(*v); }
int ro_next_v1(Reader *r, Sample *v, int) { return r->next(*v); }
int ro_finish_v1(Reader *r) { return r->finish() ? 0 : -EIO; }
int live_mode(Reader *r, uint16_t limit, bool ground) {
  if (r->delivered || !limit || limit > hd1910_max_current_counts ||
      !r->hw.bus.enable_motion())
    return -EINVAL;
  r->synchronous = true;
  r->ground = ground;
  r->motors.limit = limit;
  r->motors.speed = 250;
  return 0;
}
int live_power(Reader *r, uint16_t mask, const uint8_t *kp) {
  auto &m = r->motors;
  if (!r->synchronous || !m.release(m.active & ~mask))
    return -EIO;
  auto added = mask & ~m.active;
  if (added) {
    if (!m.arm(added, kp))
      return -EIO;
    r->just_armed = true;
  }
  return 0;
}
int live_gain(Reader *r, const uint8_t *kp) {
  return r->motors.gain(r->motors.active, kp) ? 0 : -EIO;
}
void slew_counts(uint16_t *pos, const uint16_t *previous, uint16_t mask) {
  // Interpolate along the line between two admissible poses of a chain.
  // Independent per-axis slew limits can violate the coupled constraints.
  for (unsigned first = 0; first < direct::count; first += 5) {
    int span = 80;
    for (unsigned j = first; j < first + 5; ++j)
      if (mask & (1u << j))
        span = std::max(span, std::abs(int(pos[j]) - previous[j]));
    for (unsigned j = first; j < first + 5; ++j) {
      if (!(mask & (1u << j)))
        continue;
      auto prev = previous[j];
      pos[j] = prev + std::lround((int(pos[j]) - prev) * 80.0 / span);
    }
  }
}
int live_goals(Reader *r, const uint16_t *pos) {
  auto &m = r->motors;
  if (!m.active || r->just_armed)
    return 0;
  uint16_t next[direct::count], previous[direct::count];
  for (unsigned j = 0; j < direct::count; ++j) {
    next[j] = pos[j];
    previous[j] = m.last[j].position;
  }
  slew_counts(next, previous, m.active);
  bool changed = false;
  // Don't latch a target that already fails the next feedback check.
  for (unsigned j = 0; j < direct::count; ++j) {
    if (!(m.active & (1u << j)))
      continue;
    changed |= next[j] != previous[j];
    const auto measured = r->observation.joints[j].position;
    if (std::abs(int(next[j]) - measured) > direct::drive::max_error) {
      fprintf(stderr, "reject id=%u pos=%d next=%u before write\n",
              r->hw.ids[j], measured, next[j]);
      return -ERANGE;
    }
  }
  // feedback() already confirmed the goal register for each powered ID.
  if (!changed)
    return 0;
  if (direct::now() - r->observation.start > 17000000)
    return -ETIMEDOUT;
  for (unsigned j = 0; j < direct::count; ++j)
    if (m.active & (1u << j))
      m.last[j].position = next[j];
  return m.goals(m.active) ? 0 : -EIO;
}
void ro_close_v1(Reader *r) { delete r; }
}
