#pragma once
#include <cstdint>
#include <cstring>
namespace direct {
constexpr unsigned count = 15;
namespace servo {
enum instruction : uint8_t {
  ping_op = 1,
  read_op = 2,
  write_op = 3,
  reg_write_op = 4,
  action_op = 5,
  center_op = 0x0b,
  sync_read_op = 0x82,
  sync_write_op = 0x83
};
inline bool unicast(unsigned id) { return id < 254 && id != 200; }
inline int magnitude(unsigned value, unsigned bit = 32768) {
  return value & bit ? -int(value & (bit - 1)) : int(value & (bit - 1));
}
inline unsigned value(const uint8_t *p) { return p[0] | p[1] << 8; }
inline uint8_t checksum(const uint8_t *p, unsigned n) {
  unsigned sum = 0;
  while (n--)
    sum += *p++;
  return ~sum;
}
struct goal {
  uint16_t position, limit, speed;
};
struct frame {
  uint8_t bytes[260]{0, 255, 255};
  unsigned size = 0;
  bool ping(uint8_t id) { return build(id, ping_op, 0); }
  bool read(uint8_t id, uint8_t address, uint8_t n) {
    size = 0;
    if (!n || n > 253 || n + address > 256)
      return false;
    bytes[6] = address;
    bytes[7] = n;
    return build(id, read_op, 2);
  }
  bool write(uint8_t id, uint8_t address, const uint8_t *data, unsigned n,
             bool deferred = false) {
    size = 0;
    if (!n || n > 252 || n + address > 256)
      return false;
    bytes[6] = address;
    memcpy(bytes + 7, data, n);
    return build(id, deferred ? reg_write_op : write_op, n + 1);
  }
  bool center(uint8_t id) {
    bytes[6] = 0;
    bytes[7] = 8;
    return build(id, center_op, 2);
  }
  bool action(uint8_t id) { return build(id, action_op, 0); }
  bool sync_read(const uint8_t *ids, unsigned n, unsigned address,
                 unsigned width) {
    size = 0;
    if (!list(ids, n) || !width || width > 253 || address > 256 - width)
      return false;
    bytes[6] = address;
    bytes[7] = width;
    memcpy(bytes + 8, ids, n);
    return build(254, sync_read_op, n + 2);
  }
  bool sync_write(const uint8_t *ids, unsigned n, unsigned address,
                  unsigned width, const uint8_t *data) {
    size = 0;
    if (!list(ids, n) || !width || width > 250 || address > 256 - width ||
        n * (width + 1) > 251)
      return false;
    bytes[6] = address;
    bytes[7] = width;
    unsigned pos = 8;
    for (unsigned i = 0; i < n; i++) {
      bytes[pos++] = ids[i];
      memcpy(bytes + pos, data + i * width, width);
      pos += width;
    }
    return build(254, sync_write_op, pos - 6);
  }
  bool goals(const uint8_t *ids, unsigned n, const goal *targets,
             bool positions_only = false) {
    uint8_t data[count * 6];
    size = 0;
    if (!n || n > count)
      return false;
    unsigned width = positions_only ? 2 : 6;
    for (unsigned i = 0; i < n; i++) {
      auto g = targets[i];
      if (g.position > 4095 ||
          (!positions_only && (g.limit > 2047 || g.speed > 32767)))
        return false;
      auto p = data + i * width;
      p[0] = g.position;
      p[1] = g.position >> 8;
      if (!positions_only) {
        p[2] = g.limit;
        p[3] = g.limit >> 8;
        p[4] = g.speed;
        p[5] = g.speed >> 8;
      }
    }
    return sync_write(ids, n, 42, width, data);
  }

private:
  static bool list(const uint8_t *ids, unsigned n) {
    if (!n || n > count)
      return false;
    for (unsigned i = 0; i < n; i++)
      if (!unicast(ids[i]) || memchr(ids, ids[i], i))
        return false;
    return true;
  }
  bool build(uint8_t id, instruction op, unsigned n) {
    size = 0;
    if (n > 253 ||
        (id == 254 ? op != sync_read_op && op != sync_write_op : !unicast(id)))
      return false;
    bytes[3] = id;
    bytes[4] = n + 2;
    bytes[5] = op;
    bytes[6 + n] = checksum(bytes + 3, n + 3);
    size = n + 7;
    return true;
  }
};
struct feedback {
  uint32_t fast_us, slow_us;
  int16_t position, speed, load, target, current;
  uint8_t voltage, temperature, queued, status, moving;
  bool slow(const uint8_t *r, uint32_t stamp) {
    voltage = r[0];
    temperature = r[1];
    queued = r[2];
    status = r[3];
    moving = r[4];
    target = magnitude(value(r + 5));
    current = magnitude(value(r + 7));
    slow_us = stamp;
    return !status && !queued && voltage;
  }
  bool fast(const uint8_t *r, uint32_t stamp, bool full) {
    position = magnitude(value(r));
    speed = magnitude(value(r + 2));
    fast_us = stamp;
    if (position < 0 || position > 4095)
      return false;
    if (!full)
      return true;
    load = magnitude(value(r + 4), 1024);
    return !(value(r + 4) & ~2047) && slow(r + 6, stamp);
  }
};
constexpr int bad_frame = -1, bad_checksum = -2;
inline int parse(const uint8_t *r, unsigned n, unsigned id, unsigned width) {
  if (n != 6 + width || r[0] != 255 || r[1] != 255 || r[2] != id ||
      r[3] != width + 2)
    return bad_frame;
  if (r[n - 1] != checksum(r + 2, n - 3))
    return bad_checksum;
  return r[4];
}
} // namespace servo
} // namespace direct
