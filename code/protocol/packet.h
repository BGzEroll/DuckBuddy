#pragma once
// UART7 内核白名单和两端 C++ 共用操作码、CRC 和整帧解码。
enum {
  pdb_address = 200,
  pdb_magic = 0xd5,
  pdb_request = 0x51,
  pdb_reply = 0x52,
  pdb_max_wire = 272,
  pdb_max_data = 260,
  pdb_block_size = 256
};
enum pdb_opcode {
  pdb_device = 0x01,
  pdb_health = 0x02,
  pdb_snapshot = 0x10,
  pdb_config = 0x11,
  pdb_enter = 0x70,
  pdb_info,
  pdb_begin,
  pdb_write,
  pdb_finish,
  pdb_run
};
static inline unsigned short pdb_crc16(unsigned short crc, unsigned char x) {
  unsigned short v = (crc >> 8) ^ x;
  v ^= v >> 4;
  return (crc << 8) ^ (v << 12) ^ (v << 5) ^ v;
}
static inline int pdb_command(unsigned op, int n) {
  switch (op) {
  case pdb_device:
  case pdb_health:
  case pdb_config:
  case pdb_snapshot:
  case pdb_enter:
  case pdb_info:
  case pdb_finish:
  case pdb_run:
    return n == 0;
  case pdb_begin:
    return n == 16;
  case pdb_write:
    return n == pdb_block_size + 4;
  default:
    return 0;
  }
}
// 只接受整个空闲区间内的一帧，不能在损坏报文的载荷中重新找头。
static inline int pdb_decode(unsigned char *body, const unsigned char *p,
                             unsigned n, unsigned char tag) {
  if (n < 11 || n > pdb_max_wire || p[0] != pdb_magic || p[1] != tag ||
      p[2] != (n & 127) || p[3] != n >> 7)
    return -1;
  unsigned used = 0;
  unsigned short c = 0xffff;
  for (unsigned i = 4; i < n;) {
    unsigned run = 255 - p[i++];
    if (!run || i + run - 1 > n || (run == 255 && i + 254 == n))
      return -1;
    for (unsigned j = 1; j <= run; ++j) {
      int end = j == run;
      if (end && (run == 255 || i == n))
        break;
      if (used == pdb_max_data + 6 || (!end && p[i] == 255))
        return -1;
      body[used] = end ? 255 : p[i++];
      c = pdb_crc16(c, body[used++]);
    }
  }
  return c || used < 6 || body[0] != pdb_address ? -1 : (int)used - 6;
}
#ifdef __cplusplus
#include "layout.h"
#include <stdint.h>
#include <string.h>
namespace direct {
constexpr unsigned max_wire = pdb_max_wire, max_data = pdb_max_data;
constexpr uint8_t request = pdb_request, reply = pdb_reply;
inline uint32_t word(const uint8_t *p) {
  uint32_t v;
  memcpy(&v, p, 4);
  return v;
}
struct packet {
  uint8_t body[4 + max_data + 2];
  uint8_t op() const { return body[1]; }
  unsigned seq() const { return body[2] | body[3] << 8; }
  uint8_t *data() { return body + 4; }
  void header(unsigned op, unsigned seq) {
    body[0] = pdb_address;
    body[1] = op;
    body[2] = seq;
    body[3] = seq >> 8;
  }
  unsigned encode(uint8_t *dst, uint8_t tag, unsigned size) {
    if (size > max_data)
      return 0;
    uint16_t c = 0xffff;
    for (unsigned i = 0; i < size + 4; ++i)
      c = pdb_crc16(c, body[i]);
    body[size + 4] = c >> 8;
    body[size + 5] = c;
    dst[0] = pdb_magic;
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
  int decode(const uint8_t *p, unsigned n, uint8_t tag) {
    return pdb_decode(body, p, n, tag);
  }
  int from_host(const uint8_t *p, unsigned n) {
    if (!n || (*p != 0 && *p != 0x80))
      return -1;
    return decode(p + 1, n - 1, request);
  }
};
} // namespace direct
#endif
