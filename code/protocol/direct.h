#pragma once
#include "layout.h"
#include <stdint.h>
#include <string.h>

namespace direct {
enum Op : uint8_t {
  Device = 0x21,
  Health = 0x22,
  Snapshot = 0x23,
  Config = 0x24,
  Enter = 0x70,
  Info,
  Begin,
  Write,
  Finish,
  Run
};
constexpr unsigned max_wire = 272, max_data = 260;
constexpr uint8_t request = 0x51, reply = 0x52;
inline uint16_t crc16(uint16_t crc, uint8_t x) {
  uint16_t v = (crc >> 8) ^ x;
  v ^= v >> 4;
  return (crc << 8) ^ (v << 12) ^ (v << 5) ^ v;
}
inline uint32_t crc32(const void *data, unsigned n) {
  auto p = static_cast<const uint8_t *>(data);
  uint32_t c = ~0u;
  while (n--) {
    c ^= *p++;
    for (unsigned i = 0; i < 8; ++i)
      c = (c >> 1) ^ ((0u - (c & 1)) & 0xedb88320);
  }
  return ~c;
}
inline uint32_t word(const uint8_t *p) {
  uint32_t v;
  memcpy(&v, p, 4);
  return v;
}
struct Packet {
  uint8_t body[4 + max_data + 2];
  uint8_t op() const { return body[1]; }
  unsigned seq() const { return body[2] | body[3] << 8; }
  uint8_t *data() { return body + 4; }
  void header(unsigned op, unsigned seq) {
    body[0] = 200;
    body[1] = op;
    body[2] = seq;
    body[3] = seq >> 8;
  }
  unsigned encode(uint8_t *dst, uint8_t tag, unsigned size) {
    if (size > max_data)
      return 0;
    uint16_t c = 0xffff;
    for (unsigned i = 0; i < size + 4; ++i)
      c = crc16(c, body[i]);
    body[size + 4] = c >> 8;
    body[size + 5] = c;
    dst[0] = 0xd5;
    dst[1] = tag;
    unsigned code = 4, n = 5;
    for (unsigned i = 0; i < size + 6; ++i) {
      if (body[i] != 255)
        dst[n++] = body[i];
      if (body[i] == 255 || n - code == 255) {
        dst[code] = 255 - (n - code);
        code = n++;
      }
    }
    dst[code] = 255 - (n - code);
    dst[2] = n & 127;
    dst[3] = n >> 7;
    return n;
  }
  // One isolated burst. Never search within a damaged burst.
  int decode(const uint8_t *p, unsigned n, uint8_t tag) {
    if (n < 11 || n > max_wire || p[0] != 0xd5 || p[1] != tag ||
        p[2] != (n & 127) || p[3] != n >> 7)
      return -1;
    unsigned used = 0;
    uint16_t c = 0xffff;
    for (unsigned i = 4; i < n;) {
      unsigned run = 255 - p[i++];
      if (!run || i + run - 1 > n || (run == 255 && i + 254 == n))
        return -1;
      for (unsigned j = 1; j <= run; ++j) {
        bool end = j == run;
        if (end && (run == 255 || i == n))
          break;
        if (used == sizeof body || (!end && p[i] == 255))
          return -1;
        body[used] = end ? 255 : p[i++];
        c = crc16(c, body[used++]);
      }
    }
    return c || used < 6 || body[0] != 200 ? -1 : int(used - 6);
  }
  int from_host(const uint8_t *p, unsigned n) {
    if (!n || (*p != 0 && *p != 0x80))
      return -1;
    return decode(p + 1, n - 1, request);
  }
};
inline bool command(unsigned op, int n) {
  switch (op) {
  case Device:
  case Health:
  case Config:
  case Snapshot:
  case Enter:
  case Info:
  case Finish:
  case Run:
    return n == 0;
  case Begin:
    return n == 16;
  case Write:
    return n == 260;
  default:
    return false;
  }
}
} // namespace direct
