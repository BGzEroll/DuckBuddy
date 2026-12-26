#include "../../orangepi/driver/allow.h"
#include "../../orangepi/io/periodic.h"
#include <cassert>
#include <cstdio>
using namespace direct;
int main() {
  servo_ids ids;
  for (unsigned i = 0; i < count; i++)
    ids[i] = 10 + i;
  servo::frame f;
  uint8_t simulated[71]{}, pending[71]{};
  auto accept = [&]() {
    auto p = f.bytes;
    assert(!tx_allowed(p, f.size));
    assert(f.size == p[4] + 5u &&
           servo::checksum(p + 3, f.size - 4) == p[f.size - 1]);
    switch (p[5]) {
    case 3:
    case 4:
      memcpy((p[5] == 3 ? simulated : pending) + p[6], p + 7, p[4] - 3);
      break;
    case 5:
      memcpy(simulated, pending, sizeof pending);
      break;
    case 0x83:
      for (unsigned i = 0; i < count; ++i) {
        auto row = p + 8 + i * (p[7] + 1);
        assert(row[0] == ids[i]);
        if (!i)
          memcpy(simulated + p[6], row + 1, p[7]);
      }
      break;
    default:
      assert(false);
    }
  };
  uint8_t data[] = {0x34, 0x02};
  assert(f.write(10, 42, data, 2));
  accept();
  assert(servo::value(simulated + 42) == 564);
  data[0] = 1;
  assert(f.write(10, 42, data, 2, true));
  accept();
  assert(simulated[42] == 52);
  assert(f.action(10));
  accept();
  assert(simulated[42] == 1);
  control_target target{};
  target.goals.fill({2021, 100, 250});
  for (bool short_form : {true, false}) {
    assert(f.goals(ids.data(), count, target.goals.data(), short_form));
    accept();
    assert(allow_frame(f.bytes, f.size, true) == !short_form);
    assert(f.size == (short_form ? 54 : 114));
    assert(servo::value(simulated + 42) == 2021);
    if (!short_form)
      assert(servo::value(simulated + 44) == 100 &&
             servo::value(simulated + 46) == 250);
  }
  auto allowed = [&]() { return allow_frame(f.bytes, f.size, true); };
  f.bytes[15] = ids[0];
  f.bytes[f.size - 1] = servo::checksum(f.bytes + 3, f.size - 4);
  assert(!allowed()); // duplicate in otherwise valid frame
  for (unsigned addr = 0; addr <= 70; ++addr) {
    assert(f.write(10, addr, data, 1));
    assert(allowed() == (addr == 40));
    assert(f.write(10, addr, data, 2));
    assert(!allowed()); // Kd nonzero
  }
  uint8_t gain[] = {8, 0};
  assert(f.write(10, 50, gain, 2) && allowed());
  assert(f.write(86, 50, gain, 2) && !allowed());
  uint8_t goal[] = {0, 8, 100, 0, 50, 0};
  assert(f.write(10, 42, goal, 6) && allowed());
  for (unsigned limit : {0u, 1u, 200u, 2000u, 2001u, 2047u}) {
    const bool valid = limit >= 1 && limit <= 2000;
    goal[2] = limit;
    goal[3] = limit >> 8;
    assert(f.write(10, 42, goal, 6) && allowed() == valid);
    assert(!tx_allowed(f.bytes, f.size));
    target.goals.back().limit = limit;
    assert(f.goals(ids.data(), count, target.goals.data()) &&
           allowed() == valid);
    assert(!tx_allowed(f.bytes, f.size));
  }
  goal[2] = 100;
  goal[3] = 0;
  goal[1] = 16;
  assert(f.write(10, 42, goal, 6) && !allowed());
  assert(!f.action(254) && !f.ping(200));
  assert(f.sync_read(ids.data(), 15, 62, 9) && tx_allowed(f.bytes, f.size));
  ids[1] = ids[0];
  assert(!f.sync_read(ids.data(), 15, 56, 4));
  assert(servo::magnitude(0x8012) == -18 &&
         servo::magnitude(0x417, 1024) == -23);
  uint8_t error[] = {255, 255, 10, 2, 4, 239};
  assert(servo::parse(error, 6, 10, 0) == 4);
  hardware hw;
  periodic worker(hw);
  target.tick = 1;
  assert(!worker.submit(target));
  target.until_ns = now() + 10000000;
  assert(worker.submit(target));
  observation o{};
  assert(!worker.latest(o));
  puts("offline WRITE, deferred ACTION, both SYNC_WRITE widths, status, "
       "deadlines OK");
}
