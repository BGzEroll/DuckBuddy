#pragma once
#include "../protocol/direct.h"

namespace direct {
constexpr unsigned capacity = PDB_INFO - PDB_APP, minimum = PDB_TAG_OFFSET + 12;
struct Record {
  uint32_t magic, size, crc, check;
  uint64_t commit;
};
static_assert(sizeof(Record) == 24);
inline bool target(const uint8_t *p, unsigned size) {
  uint32_t sp = word(p), pc = word(p + 4);
  return size >= minimum && size <= capacity && sp > PDB_SRAM &&
         sp <= PDB_STACK && !(sp & 7) && (pc & 1) &&
         (pc & ~1u) >= PDB_APP + minimum && pc < PDB_APP + size &&
         word(p + PDB_TAG_OFFSET) == PDB_MARK &&
         word(p + PDB_TAG_OFFSET + 4) == PDB_APP;
}
template <class Flash> struct Update {
  Flash mem;
  uint32_t size, crc, done;
  bool active;
  bool valid() {
    auto &r = mem.record();
    if (r.commit != PDB_COMMIT || r.magic != PDB_MARK ||
        crc32(&r, 12) != r.check || !target(mem.app(), r.size) ||
        crc32(mem.app(), r.size) != r.crc || mem.error())
      return false;
    return true;
  }
  bool begin(const uint8_t *p) {
    auto n = word(p + 8);
    if (word(p) != PDB_MARK || word(p + 4) != PDB_APP || n < minimum ||
        n > capacity)
      return false;
    active = false;
    if (!mem.erase(PDB_INFO) || mem.record().commit != ~uint64_t(0) ||
        mem.error())
      return false;
    for (unsigned off = 0; off < n; off += PDB_PAGE)
      if (!mem.erase(PDB_APP + off))
        return false;
    size = n;
    crc = word(p + 12);
    done = 0;
    return active = true;
  }
  bool write(const uint8_t *p) {
    unsigned off = word(p);
    p += 4;
    if (!active || off >= size || off % 256 || off > done)
      return false;
    if (off < done)
      return !memcmp(mem.app() + off, p, 256) && !mem.error();
    if (!off && !target(p, size))
      return false;
    for (unsigned i = size - off; i < 256; ++i)
      if (p[i] != 255)
        return false;
    if (!mem.program(PDB_APP + off, p, 256))
      return active = false;
    done += 256;
    return true;
  }
  bool finish() {
    if (!active || done < size)
      return false;
    active = false;
    if (!target(mem.app(), size) || crc32(mem.app(), size) != crc ||
        mem.error())
      return false;
    Record r{PDB_MARK, size, crc, 0, PDB_COMMIT};
    r.check = crc32(&r, 12);
    auto p = reinterpret_cast<uint8_t *>(&r);
    return mem.program(PDB_INFO, p, 16) &&
           mem.program(PDB_INFO + 16, p + 16, 8) && valid();
  }
};
} // namespace direct
