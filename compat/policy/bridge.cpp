#include "../../code/orangepi/io/direct.h"
#include <cerrno>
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

int sign(unsigned v, unsigned bit = 32768) {
  return (v & bit) ? -int(v & (bit - 1)) : int(v & (bit - 1));
}
struct Reader {
  direct::Bus bus;
  uint8_t ids[maximum];
  unsigned tick = 0;
  int start(const uint8_t *list, uint8_t *regs) {
    memcpy(ids, list, maximum);
    uint32_t info[9];
    if (!bus.open_port() || !bus.call(direct::Info, info, sizeof info) ||
        info[0] != 1 || !bus.inventory(ids, regs))
      return -EIO;
    return 0;
  }
  int next(Sample &v) {
    uint8_t data[maximum * 15];
    direct::Sample s;
    v = {};
    v.start_ns = direct::now();
    if (!bus.read(ids, maximum, 56, 15, data))
      return -EIO;
    uint32_t received = direct::now() / 1000;
    if (!bus.snapshot(s))
      return -EIO;
    v.finish_ns = direct::now();
    v.tick = v.seq = ++tick;
    v.request = bus.sequence;
    v.granted = s.snapshot_us;
    v.updated = v.slow_mask = 0x7fff;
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
      auto r = data + i * 15;
      auto word = [&](int j) { return r[j] | (r[j + 1] << 8); };
      v.fast[i] = v.slow[i] =
          received; // Linux group completion, not sample times
      v.pos[i] = sign(word(0));
      v.speed[i] = sign(word(2));
      v.load[i] = sign(word(4), 1024);
      v.voltage[i] = r[6];
      v.temp[i] = r[7];
      v.queued[i] = r[8];
      v.status[i] = r[9];
      v.moving[i] = r[10];
      v.target[i] = sign(word(11));
      v.current[i] = sign(word(13));
      if (v.pos[i] < 0 || v.pos[i] > 4095 || (word(4) & ~2047) || v.status[i] ||
          v.queued[i])
        return -EPROTO;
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
  uint8_t regs[direct::count * 71];
  return r->bus.inventory(r->ids, regs) ? 0 : -EIO;
}
void ro_close_v1(Reader *r) { delete r; }
}
