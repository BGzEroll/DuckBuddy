// Read-only hand calibration. No PDB or IMU transactions.
#include "direct.h"
#include <cstdio>
#include <numeric>
#include <unistd.h>

int main() {
  direct::serial_bus bus;
  uint8_t ids[direct::count], regs[direct::count * 71];
  std::iota(ids, ids + direct::count, 10);
  if (!bus.open_port() || !bus.inventory(ids, regs))
    return 1;
  puts("ready");
  fflush(stdout);
  char line[16];
  while (fgets(line, sizeof line, stdin)) {
    // Only the jig needs all IDs. Preview reads once, marks take six samples.
    bool jig = line[0] == 'j';
    unsigned id;
    if (!jig && (sscanf(line + 1, "%u", &id) != 1 || id < 10 || id > 24))
      return 1;
    unsigned count = jig ? direct::count : 1;
    unsigned samples = line[0] == 'l' ? 1 : 6;
    for (unsigned i = 0; i < samples; ++i) {
      uint8_t raw[direct::count * 15];
      if (!bus.read(jig ? ids : ids + (id - 10), count, 56, 15, raw))
        return 1;
      for (unsigned j = 0; j < count; ++j) {
        auto p = raw + 15 * j;
        if (p[8] || p[9] || !p[6])
          return 1;
        printf("%s%d", j ? " " : "",
               direct::servo::magnitude(direct::servo::value(p)));
      }
      puts("");
      if (i + 1 < samples)
        usleep(20000);
    }
    fflush(stdout);
  }
  return bus.inventory(ids, regs) ? 0 : 1;
}
