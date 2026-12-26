#include "../../pdb/boot/update.h"
#include "../../protocol/snapshot.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <random>
using namespace direct;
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
struct Model {
  uint32_t checksum(const void *data,unsigned n){return crc32(data,n);}
  alignas(8) uint8_t flash[65536];
  unsigned count, cut;
  bool ecc;
  bool error() { return ecc; }
  const app_info &record() {
    return *reinterpret_cast<app_info *>(flash + PDB_INFO - PDB_FLASH);
  }
  uint8_t *app() { return flash + PDB_APP - PDB_FLASH; }
  void change(unsigned addr, const uint8_t *p, unsigned len) {
    assert(addr >= PDB_APP && addr + len <= PDB_INFO + PDB_PAGE);
    auto dst = flash + addr - PDB_FLASH;
    for (unsigned i = 0; i < len; i++) {
      if (p)
        assert(dst[i] == 255);
      dst[i] = p ? p[i] : 255;
      if (i == len / 2 && ++count == cut)
        throw 1;
    }
  }
  bool erase(unsigned addr) {
    assert(!(addr % PDB_PAGE));
    change(addr, nullptr, PDB_PAGE);
    return true;
  }
  bool program(unsigned addr, const uint8_t *p, unsigned n) {
    assert(!(addr % 8) && !(n % 8));
    for (unsigned i = 0; i < n; i += 8)
      change(addr + i, p + i, 8);
    return true;
  }
};
static update_state<Model> u;
static uint8_t original[65536];
void reboot() {
  u.active = false;
  u.size = u.crc = u.done = 0;
}
void test_flash(const char *file) {
  auto fp = fopen(file, "rb");
  assert(fp && fread(original, 1, sizeof original, fp) == sizeof original);
  fclose(fp);
  memcpy(u.mem.flash, original, sizeof original);
  assert(u.valid());
  auto r = u.mem.record();
  uint8_t data[capacity];
  memcpy(data, u.mem.app(), r.size);
  memset(data + r.size, 255, capacity - r.size);
  data[204] ^= 1;
  uint32_t h[] = {PDB_MARK, PDB_APP, r.size, crc32(data, r.size)};
  auto start = [&]() { return u.begin(reinterpret_cast<uint8_t *>(h)); };
  uint8_t block[260] = {};
  assert(!u.write(block) && !u.finish());
  for (auto i : {0, 1, 2}) {
    auto v = h[i];
    h[i] = ~0u;
    assert(!start());
    h[i] = v;
  }
  assert(u.valid());
  u.mem.ecc = true;
  assert(!u.valid());
  u.mem.ecc = false;
  auto program = [&]() {
    assert(start() && !u.valid() && !u.finish());
    memset(block, 255, 4);
    assert(!u.write(block));
    for (unsigned i = 0; i < r.size; i += 256) {
      memcpy(block, &i, 4);
      memcpy(block + 4, data + i, 256);
      assert(u.write(block) && !u.valid());
      auto before = u.mem.count;
      assert(u.write(block) && u.mem.count == before);
      block[8] ^= 1;
      assert(!u.write(block));
    }
    return u.finish();
  };
  h[3] ^= 1;
  assert(!program() && !u.valid());
  h[3] ^= 1;
  u.mem.count = 0;
  assert(program() && u.valid());
  unsigned count = u.mem.count;
  for (unsigned i = 1; i <= count; i++) {
    memcpy(u.mem.flash, original, sizeof original);
    reboot();
    u.mem.count = 0;
    u.mem.cut = i;
    try {
      program();
      assert(false);
    } catch (int) {
    }
    reboot();
    assert(!u.valid() && !memcmp(original, u.mem.flash, PDB_APP - PDB_FLASH));
  }
  u.mem.cut = 0;
  assert(program() && u.valid());
  reboot();
  assert(u.valid());
  u.mem.app()[0] ^= 1;
  assert(!u.valid());
  printf("partial erase/program cuts=%u, ECC, replay, bounds, commit, cold "
         "boot OK\n",
         count);
}
void codec() {
  assert(crc32("123456789", 9) == 0xcbf43926);
  std::mt19937 random(13);
  packet a{}, b{};
  uint8_t tx[300] = {}, bad[320] = {};
  for (unsigned i = 0; i < 65536; i++) {
    unsigned size = i % 261;
    a.header(pdb_write, i);
    for (unsigned j = 0; j < size; j++)
      a.data()[j] = i % 3 == 0 ? 255 : i % 3 == 1 ? 0 : random();
    unsigned n = a.encode(tx + 1, request, size) + 1;
    assert(n <= 273 && !memchr(tx, 255, n));
    assert(b.from_host(tx, n) == int(size) &&
           !memcmp(a.body, b.body, size + 4));
    assert(b.from_host(tx, n - 1) < 0);
    memset(bad, 255, 8);
    memcpy(bad + 8, tx, n);
    assert(b.from_host(bad, n + 8) < 0);
    tx[n - 1] ^= 1;
    assert(b.from_host(tx, n) < 0);
  }
  a.header(pdb_snapshot, 0xffff);
  assert(a.encode(tx, request, 0) == 11);
  imu_sample s{21.5f,
           0x12345678,
           0,
           {0x123456789abcdef0ULL, 0xfffffff0, .001f, {1, 2, 3}, {4, 5, 6}, 7},
           {8, 9, .002f, {1, 0, 0, 0}, {10, 11, 12}, {13, 14, 15}, 16}};
  s.fields<true>(a.data());
  assert(a.encode(tx, reply, 116) == 127);
  assert(b.decode(tx, 127, reply) == 116);
  imu_sample out{};
  out.fields<false>(b.data());
  assert(out.f.bias.z == 15 && out.a.ticks == s.a.ticks);
  FILE *f = fopen("golden.bin", "wb");
  assert(f);
  fwrite(tx, 1, 127, f);
  fclose(f);
  puts("65536 sequences, FF, 00, boundaries, truncation, embedded, CRC OK");
}
int main(int argc, char **argv) {
  assert(argc == 2);
  codec();
  test_flash(argv[1]);
}
