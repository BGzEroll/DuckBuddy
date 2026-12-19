#include "pdb.h"
#include <cstring>
#include <cmath>

namespace pdb {
namespace {
template <class T> T load(const uint8_t *p) {
    T v;
    memcpy(&v, p, sizeof v);
    return v;
}
uint16_t word(const uint8_t *p) { return load<uint16_t>(p); }
int sign(uint16_t v, unsigned bit = 32768) { return v & bit ? -int(v & (bit - 1)) : int(v & (bit - 1)); }
void imu_data(State &s, const uint8_t *p) {
    s.tick_us = load<float>(p);
    memcpy(&s.axes, p + 4, 44);
    memcpy(&s.fusion, p + 48, 60);
}
void auxiliary(Feedback &f, const uint8_t *p, Stamp stamp, bool current_only) {
    if (!current_only) {
        f.voltage = *p * .1f;
        f.temperature = p[1];
        f.queued = p[2];
        f.status = p[3];
        f.movement = p[4];
        f.target_raw = sign(word(p + 5));
        f.target = f.target_raw * rad_per_count;
        f.slow = stamp;
        p += 7;
    }
    f.current_raw = sign(word(p));
    f.current = stamp;
}
} // namespace
unsigned Hardware::request(Command op, const uint8_t *p, unsigned n) {
    if (periodic || result == 255) return 0; // 未取得完成帧，禁止再次授权
    unsigned len = encode(tx, op, ++seq, p, n);
    if (!len) {
        result = 1;
        return 0;
    }
    unsigned used = link.transfer(link.context, tx, len, op, seq, rx);
    result = used ? rx[4] : 255;
    device_error = used ? rx[5] : 0;
    outcome = {seq, uint16_t(op == Exchange && used >= 24 ? word(rx + 19) : 0), result, device_error,
               used != 0};
    return result ? 0 : used;
}
bool Hardware::info(InfoData &v) {
    if (request(Info, nullptr, 0) != 27) return false;
    v = load<InfoData>(rx + 19);
    return true;
}
bool Hardware::health(Diagnostics &v) {
    if (request(Health, nullptr, 0) != 39) return false;
    v = load<Diagnostics>(rx + 19);
    return true;
}
bool Hardware::init(const uint8_t *ids, unsigned n) {
    InfoData v;
    if (!n || n > maximum || !info(v) || v.version != 2 || v.capacity < n) return false;
    for (unsigned i = 0; i < n; i++)
        if (ids[i] >= 254 || memchr(ids, ids[i], i)) return false;
    count = n;
    state_ = {};
    for (unsigned i = 0; i < n; i++) state_.items[i].id = ids[i];
    return true;
}
bool Hardware::read_imu() {
    if (request(Imu, nullptr, 0) != 127) return false;
    imu_data(state_, rx + 19);
    return true;
}
bool Hardware::mode(uint8_t id, uint8_t value) {
    uint8_t p[] = {id, 33, value};
    return request(Configure, p, sizeof p) == 19;
}
bool Hardware::limits(uint16_t mask, uint16_t limit_raw, float speed) {
    float value = speed / speed_unit;
    if (!mask || mask >> count || !(value >= 0 && value < 32767.5f) || limit_raw > 2047) return false;
    uint16_t units = uint16_t(value + .5f);
    uint8_t p[3 + 5 * maximum] = {44, 4, 0};
    auto out = p + 3;
    for (unsigned i = 0; i < count; ++i)
        if (mask >> i & 1) {
            *out++ = state_.items[i].id;
            memcpy(out, &limit_raw, 2);
            memcpy(out + 2, &units, 2);
            out += 4;
            ++p[2];
        }
    return request(SyncWrite, p, out - p) == 19;
}
bool Hardware::torque(uint16_t mask, bool enable) {
    uint8_t p[3 + 2 * maximum] = {40, 1, 0};
    if (!mask || mask >> count) return false;
    for (unsigned i = 0; i < count; i++)
        if (mask >> i & 1) {
            p[3 + 2 * p[2]] = state_.items[i].id;
            p[4 + 2 * p[2]] = enable;
            ++p[2];
        }
    return request(SyncWrite, p, 3 + 2 * p[2]) == 19;
}
const uint8_t *Hardware::access(Command op, const uint8_t *p, unsigned n, unsigned &size) {
    size = request(op, p, n);
    return size ? rx : nullptr;
}
unsigned Hardware::prepare(const Cycle &c, uint8_t *p) const {
    unsigned w = unsigned(c.update), fast = unsigned(c.range);
    if (!count || (c.write_mask | c.slow_mask) >> count || (c.write_mask && !w) ||
        (fast == 15 && c.slow_mask))
        return false;

    p[0] = fast | (c.current_only ? 16 : 0);
    p[1] = w;
    memcpy(p + 2, &c.write_mask, 2);
    memcpy(p + 4, &c.slow_mask, 2);
    p[6] = count;
    auto out = p + 7 + count;
    auto put = [&](uint16_t x) {
        memcpy(out, &x, 2);
        out += 2;
    };
    for (unsigned i = 0; i < count; ++i) {
        p[7 + i] = state_.items[i].id;
        if (!(c.write_mask >> i & 1)) continue;
        if (w == 1) {
            *out++ = (c.torque_mask >> i) & 1;
            continue;
        }
        auto &g = c.goals[i];
        float pos = g.position / rad_per_count;
        if (!(pos >= 0 && pos < 4095.5f)) return false;
        if (w == 7) *out++ = g.acceleration;
        put(uint16_t(pos + .5f));
        if (w >= 6) {
            float speed = g.speed / speed_unit;
            if (!(speed >= 0 && speed < 32767.5f) || g.limit_raw > 2047) return false;
            put(g.limit_raw);
            put(uint16_t(speed + .5f));
        }
    }
    return out - p;
}
bool Hardware::exchange(const Cycle &c) {
    uint8_t p[7 + 8 * maximum];
    unsigned size = prepare(c, p);
    if (!size || periodic) return false;
    unsigned n = request(Exchange, p, size);
    if (!n || word(rx + 19) != c.write_mask || word(rx + 21) != c.slow_mask ||
        rx[17] != unsigned(c.range))
        return false;
    return publish(rx, n);
}
bool Hardware::publish(const uint8_t *rx, unsigned n) {
    if (n < 24) return false;
    unsigned fast = rx[17], extra = rx[23], slow = word(rx + 21);
    if ((fast != 2 && fast != 4 && fast != 6 && fast != 15) ||
        (extra != 0 && extra != 2 && extra != 9) || slow >> count || bool(slow) != bool(extra) ||
        n != 24 + count * (4 + fast) + __builtin_popcount(slow) * (4 + extra) + 108 || rx[16] != count ||
        rx[18] != 1 || word(rx + 14) != (1u << count) - 1)
        return false;
    auto &s = state_;
    s.sequence = load<uint32_t>(rx + 10);
    s.granted_us = load<uint32_t>(rx + 6);
    s.updated = word(rx + 14);
    s.written = word(rx + 19);
    s.current_updated = fast == 15 ? s.updated : slow;
    s.slow_updated = fast == 15 ? s.updated : (extra == 2) ? 0 : slow;
    auto v = rx + 24;
    for (unsigned i = 0; i < count; ++i) {
        auto &f = s.items[i];
        f.fast = {load<uint32_t>(v), s.sequence};
        v += 4;
        f.position_raw = sign(word(v));
        f.position = f.position_raw * rad_per_count;
        if (fast >= 4) {
            f.speed_raw = sign(word(v + 2));
            f.velocity = f.speed_raw * speed_unit;
            f.speed_stamp = f.fast;
        }
        if (fast >= 6) {
            f.load = sign(word(v + 4), 1024);
            f.load_stamp = f.fast;
        }
        if (fast == 15) auxiliary(f, v + 6, f.fast, false);
        v += fast;
    }
    for (unsigned i = 0; i < count; i++)
        if (slow >> i & 1) {
            auxiliary(s.items[i], v + 4, {load<uint32_t>(v), s.sequence}, extra == 2);
            v += 4 + extra;
        }
    imu_data(s, v);
    return true;
}
} // namespace pdb
