#include "../../code/orangepi/io/periodic.h"
#include "guard.hpp"
#include <cmath>
#include <ctime>
#include <memory>

namespace shadow {
// ABI v1, Linux little-endian. All timestamps ending in _ns are CLOCK_MONOTONIC.
// Device clocks are independent, wrapping 32-bit microseconds and 64-bit IMU ticks.
struct Sample {
    uint64_t start_ns, finish_ns, ticks[2];
    uint32_t seq, granted, published[2], imu_seq[2], tick, ticket, late_ns;
    float tick_us, dt[2], accel[3], gyro[3], q[4], gravity[3], bias[3];
    uint32_t fast[maximum], slow[maximum];
    int16_t pos[maximum], speed[maximum], load[maximum], current[maximum], target[maximum];
    uint16_t request, written, updated, slow_mask;
    uint8_t voltage[maximum], temp[maximum], status[maximum], queued[maximum], moving[maximum];
};
uint64_t now_ns() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000ull + t.tv_nsec;
}
struct Reader : Session {
    Periodic periodic{hw};
    unsigned tick = 0, ticket = 0, mask = 0;
    bool fast = false;
    int start(const uint8_t *ids, uint8_t *regs) {
        if (auto rc = open_board())
            return rc;
        if (auto rc = discover())
            return rc;
        uint8_t found[maximum];
        memcpy(found, guard.ids, maximum);
        for (unsigned i = 0; i < maximum; i++) {
            if (!memchr(found, ids[i], maximum) || memchr(ids, ids[i], i))
                return -EINVAL;
            auto row = regs + 71 * i;
            if (auto rc = read(ids[i], 71, row))
                return rc;
            if (row[5] != ids[i] || row[40] || row[64])
                return -EPROTO;
        }
        memcpy(guard.ids, ids, maximum);
        if (!hw.init(ids, maximum))
            return hw.result ? hw.result : -EINVAL;
        return 0;
    }
    int next(Sample &v) {
        if (!fast) {
            Cycle c;
            c.range = Range::full;
            v.start_ns = now_ns();
            if (!hw.exchange(c))
                return hw.result ? hw.result : -EPROTO;
            v.finish_ns = now_ns();
            v.tick = ++tick;
        } else {
            if (!periodic.wait(80)) {
                periodic.stop();
                return guard.blocked ? 255 : -ETIMEDOUT;
            }
            auto t = periodic.timing;
            if (!hw.outcome.returned || hw.result)
                return hw.result ? hw.result : 255;
            if (t.ticket != ticket || t.tick != tick + 1 || hw.outcome.sequence != uint16_t(t.tick) ||
                hw.latest().slow_updated != mask) {
                fprintf(
                    stderr,
                    "period missed: got tick=%u ticket=%u mask=%x expected tick=%u ticket=%u mask=%x\n",
                    t.tick, t.ticket, hw.latest().slow_updated, tick + 1, ticket, mask);
                return -EPIPE;
            }
            ++tick;
            auto ns = now_ns();
            v.finish_ns = ns - uint32_t(ns * 26 / 1000 - t.finished) * 1000ull / 26;
            v.start_ns = v.finish_ns - uint32_t(t.finished - t.started) * 1000ull / 26;
            v.late_ns = uint32_t(t.started - t.scheduled) * 1000ull / 26;
            v.tick = t.tick;
            v.ticket = t.ticket;
        }
        auto &s = hw.latest();
        if (!hw.outcome.returned || hw.outcome.transmitted || s.written || s.updated != all)
            return -EPROTO;
        v.seq = s.sequence;
        v.granted = s.granted_us;
        v.request = hw.outcome.sequence;
        v.written = s.written;
        v.updated = s.updated;
        v.slow_mask = s.slow_updated;
        v.tick_us = s.tick_us;
        auto &a = s.axes;
        auto &f = s.fusion;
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
            auto &m = s.items[i];
            v.fast[i] = m.fast.received_us;
            v.slow[i] = m.slow.received_us;
            v.pos[i] = m.position_raw;
            v.speed[i] = m.speed_raw;
            v.load[i] = m.load;
            v.current[i] = m.current_raw;
            v.target[i] = m.target_raw;
            v.voltage[i] = std::lround(m.voltage * 10);
            v.temp[i] = m.temperature;
            v.status[i] = m.status;
            v.queued[i] = m.queued;
            v.moving[i] = m.movement;
        }
        return 0;
    }
    int schedule() {
        Cycle c;
        auto i = (2 * tick) % maximum;
        mask = c.slow_mask = (1u << i) | (1u << ((i + 1) % maximum));
        ticket = periodic.submit(c);
        return ticket ? 0 : -EPIPE;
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
int ro_seed_v1(Reader *r, Sample *v) {
    if (auto rc = r->next(*v))
        return rc;
    r->tick = 0;
    if (!r->periodic.start())
        return -EIO;
    r->fast = true;
    return r->schedule();
}
int ro_next_v1(Reader *r, Sample *v, int last) {
    if (auto rc = r->next(*v))
        return rc;
    return r->fast && !last ? r->schedule() : 0;
}
int ro_finish_v1(Reader *r) {
    if (!r->periodic.stop() || r->guard.blocked)
        return 255;
    for (auto id : r->guard.ids) {
        uint8_t torque = 255;
        if (auto rc = r->read(id, 1, &torque))
            return rc;
        if (torque)
            return pdb::result::powered;
    }
    return 0;
}
void ro_close_v1(Reader *r) { delete r; }
}
