#include "../../orangepi/driver/allow.h"
#include "../../orangepi/io/servo.h"
#include <cassert>
using namespace direct;
int main() {
  servo::frame f;
  auto allowed = [&]() { return allow_frame(f.bytes, f.size, true); };
#ifdef PDB_JIG
  constexpr bool jig = true;
#else
  constexpr bool jig = false;
#endif
  assert(f.center(10) && allowed() == jig && !tx_allowed(f.bytes, f.size));
  assert(f.size == 9 && f.bytes[5] == 11 && servo::value(f.bytes + 6) == 2048);
  f.bytes[6] = 1;
  f.bytes[8] = servo::checksum(f.bytes + 3, 5);
  assert(!allowed());
  assert(f.center(9) && !allowed());
  uint8_t value = 1, ids[] = {10, 11};
  for (int a = 0; a <= 70; a++) {
    assert(f.write(10, a, &value, 1));
    assert(allowed() == (a == (jig ? 55 : 40)));
  }
  assert(f.sync_write(ids, 2, 55, 1, ids) && !allowed());
  servo::goal g{2048, 100, 100};
  assert(f.goals(ids, 1, &g) && allowed() != jig);
}
