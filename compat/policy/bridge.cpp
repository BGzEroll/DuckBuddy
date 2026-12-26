#include "../../code/orangepi/io/periodic.h"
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
};

struct Reader {
  direct::Hardware hw;
  direct::Periodic periodic{hw};
  direct::Observation observation{};
  unsigned delivered = 0;
  unsigned stride = 1;
  int start(const uint8_t *list, uint8_t *regs) {
    direct::Ids ids;
    memcpy(ids.data(), list, maximum);
    const char *hz = getenv("DUCK_IO_HZ");
    if (hz && !strcmp(hz, "100"))
      stride = 2;
    return hw.open(ids, regs) ? 0 : -EIO;
  }
  int next(Sample &v) {
    if (!delivered)
      periodic.start(stride == 1 ? direct::Plan{}
                                 : direct::Plan{100, 4, 2, 15, false, 7});
    if (!periodic.wait(observation))
      return -EIO;
    auto &o = observation;
    auto &s = o.imu;
    if (o.transmitted || direct::now() - o.finish > 20000000)
      return -EIO;
    v = {};
    v.start_ns = o.start;
    v.finish_ns = o.finish;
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

int ro_seed_v1(Reader *r, Sample *v) { return r->next(*v); }
int ro_next_v1(Reader *r, Sample *v, int) { return r->next(*v); }
int ro_finish_v1(Reader *r) {
  r->periodic.stop();
  return r->hw.finish() ? 0 : -EIO;
}
void ro_close_v1(Reader *r) { delete r; }
}
