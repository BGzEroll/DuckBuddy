#include "../../code/orangepi/driver/rx_window.h"
#include "../../code/protocol/packet.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>
using namespace direct;
static uint8_t ring[PDB_RING];
static unsigned tail;
static void chunk(std::vector<uint8_t> &out, const uint8_t *data, unsigned n) {
  auto head = (tail + n) % PDB_RING;
  for (unsigned i = 0; i < n; i++)
    ring[(tail + i) % PDB_RING] = data[i];
  auto w = rx_window_at(tail, PDB_RING - head);
  assert(w.first + w.second == n);
  out.insert(out.end(), ring + tail, ring + tail + w.first);
  out.insert(out.end(), ring, ring + w.second);
  tail = head;
}
int main() {
  // Zero residue and a completely reloaded descriptor both mean head 0.
  for (unsigned i = 0; i < PDB_RING; i++) {
    auto a = rx_window_at(i, 0), b = rx_window_at(i, PDB_RING);
    assert(a.first == b.first && !a.second && !b.second);
    for (unsigned n : {0u, 26u, 33u, 47u, 127u, 150u, 315u, 134u, 338u, 394u,
                       424u, 425u, 762u, 763u, 1418u, 4096u}) {
      auto v = rx_window_at(i, PDB_RING - (i + n) % PDB_RING);
      assert(v.first + v.second == n && v.first + i <= PDB_RING);
    }
  }
  // The PDB frame must survive arbitrary polling boundaries, including
  // a 95-byte gap in CPU servicing after two bytes of its header.
  for (unsigned i = 0; i < 65536; i++) {
    packet p{}, out{};
    uint8_t wire[max_wire];
    p.header(pdb_snapshot, i);
    auto n = p.encode(wire, reply, 116);
    std::vector<uint8_t> result;
    chunk(result, wire, i % n);
    chunk(result, wire + i % n, n - i % n);
    assert(out.decode(result.data(), n, reply) == 116 && out.seq() == i);
  }
  uint8_t raw[763];
  for (unsigned i = 0; i < sizeof raw; i++)
    raw[i] = uint8_t(i);
  for (unsigned i = 0; i < 10000; i++) {
    std::vector<uint8_t> result;
    chunk(result, raw, 340);
    chunk(result, raw + 340, 95);
    chunk(result, raw + 435, sizeof raw - 435);
    assert(!memcmp(raw, result.data(), sizeof raw));
  }
  puts("RX window: 16384 tails, 65536 split 116B frames, 10000 delayed "
       "763-byte streams OK");
}
