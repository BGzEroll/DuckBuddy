// One physical HD-1910, held at jig zero. Never link this into robotd.
#include "hardware.h"
#include <cstdio>
#include <cstdlib>
#include <numeric>
#include <unistd.h>
#ifndef PDB_JIG
#error Requires the temporary jig whitelist
#endif

using namespace direct;
int main(int argc, char **argv) {
  if (argc != 4 || strcmp(argv[1], "center"))
    return 2;
  int sid = atoi(argv[2]), expected = atoi(argv[3]);
  if (sid < 10 || sid > 24 || expected < 0 || expected > 4095)
    return 2;
  hardware hw{};
  servo_ids ids{};
  std::iota(ids.begin(), ids.end(), 10);
  uint8_t regs[71 * count];
  if (!hw.open(ids, regs))
    return 1;
  auto r = regs + 71 * (sid - 10);
  uint8_t id = sid;
  int before = servo::value(r + 56);
  int old = servo::magnitude(servo::value(r + 31));
  printf("id=%d before=%d offset=%d lock=%d torque=%d\n", sid, before, old,
         r[55], r[40]);
  if (r[8] != 1 || r[33] || r[66] || r[62] < 64 || r[62] > 84 ||
      std::abs(before - expected) > 3 || before > 4095)
    return 1;
  if (std::abs(before - 2048) <= 2)
    return 0;
  if (!hw.bus.enable_motion())
    return 1;
  servo::frame frame;
  auto lock = [&](uint8_t v) {
    uint8_t back;
    return frame.write(id, 55, &v, 1) && hw.bus.send(frame) &&
           hw.bus.read(&id, 1, 55, 1, &back) && back == v;
  };
  bool ok = lock(0);
  usleep(20000);
  uint8_t check[19];
  ok = ok && hw.bus.read(&id, 1, 40, 19, check) && !check[0] && !check[15] &&
       std::abs(int(servo::value(check + 16)) - before) <= 2 &&
       frame.center(id) && hw.bus.send(frame);
  usleep(60000);
  if (!lock(1) || !hw.bus.read(&id, 1, 0, 71, r)) {
    fprintf(stderr, "ID %d lock unconfirmed, stop\n", sid);
    return 1;
  }
  int after = servo::value(r + 56),
      correction = servo::magnitude(servo::value(r + 31));
  // The servo may report an equivalent correction one turn away.
  int expected_offset = old + before - 2048;
  int err = ((correction - expected_offset + 2048) & 4095) - 2048;
  printf("id=%d after=%d offset=%d lock=%d torque=%d moving=%d status=%d\n",
         sid, after, correction, r[55], r[40], r[66], r[65]);
  return ok && std::abs(after - 2048) <= 4 && std::abs(err) <= 4 &&
                 r[55] == 1 && !r[40] && !r[65] && !r[66] && hw.finish()
             ? 0
             : 1;
}
