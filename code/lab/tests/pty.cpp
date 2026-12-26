#include <cstring>

#include "../../orangepi/driver/allow.h"
#include "../../orangepi/io/direct.h"
#include <cassert>
#include <cstdio>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
extern "C" int __wrap_ioctl(int, unsigned long op, void *data) {
  if (op == _IO('P', 9) || op == _IO('P', 10) || op == _IO('P', 11))
    return 0;
  memset(data, 0, 64);
  return 0;
}
int main(int argc, char **argv) {
  assert(argc == 4);
  direct::serial_bus bus;
  bus.fd = open(argv[1], O_RDWR | O_NONBLOCK);
  bus.mark = open(argv[2], O_CREAT | O_RDWR, 0600);
  unsigned char ids[15], regs[1065], out[36];
  for (unsigned i = 0; i < 15; i++)
    ids[i] = 10 + i;
  unsigned char packet[] = {0, 255, 255, 10, 4, 3, 40, 1, 197};
  for (unsigned op = 0; op <= 255; op++) {
    packet[5] = op;
    packet[8] = ~(10 + 4 + op + 40 + 1);
    assert(tx_allowed(packet, 9) == (op == 2));
  }
  if (*argv[3] == '7') {
    direct::servo::frame f;
    uint8_t off[2]{};
    assert(f.write(10, 40, off, 1) && !bus.send(f));
    assert(bus.enable_motion() && bus.send(f));
    assert(f.sync_write(ids, 2, 40, 1, off) && bus.send(f));
    assert(!bus.blocked && bus.requests == 2);
    return 0;
  }
  if (*argv[3] == '6') {
    assert(!bus.ping(24) && bus.blocked);
    assert(bus.recover_read() && bus.recoveries == 1);
    assert(bus.ping(10));
    return 0;
  }
  if (*argv[3] != '0') {
    assert(!bus.call(pdb_info, out, 36) && bus.blocked);
    assert(!bus.call(pdb_info, out, 36) && bus.requests == 1);
    assert(!bus.recover_read());
    return 0;
  }
  assert(bus.inventory(ids, regs));
  uint8_t raw[225];
  assert(bus.read(ids, 15, 56, 15, raw));
  assert(bus.read(ids, 15, 56, 4, raw));
  direct::imu_sample s{};
  assert(bus.snapshot(s));
  s.a.accel.x = __builtin_nanf("");
  assert(!direct::healthy(s));
  uint8_t ack, block[260]{};
  for (unsigned i = 0; i < 3; ++i) {
    memset(block, i == 0 ? 0 : 255, sizeof block);
    assert(bus.call(pdb_write, &ack, 1, block, sizeof block));
  }
}
