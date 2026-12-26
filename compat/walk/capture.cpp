// Hand calibration only. Keep unwrapped encoder feedback visible across zero.
#include "hardware.h"
#include <cstdio>
#include <numeric>
#include <unistd.h>
int main() {
  direct::hardware hw{};
  direct::servo_ids ids;
  std::iota(ids.begin(), ids.end(), 10);
  uint8_t regs[15 * 71];
  if (!hw.open(ids, regs))
    return 1;
  char line[16];
  while (fgets(line, sizeof line, stdin)) {
    // Only the joint under test participates in direction and range checks.
    unsigned id;
    if (sscanf(line, "p%u", &id) == 1) {
      if (id < 10 || id > 24)
        return 1;
      uint8_t sid = id;
      for (int i = 0; i < 6; ++i) {
        uint8_t raw[15];
        if (!hw.bus.read(&sid, 1, 56, 15, raw) || raw[8] || raw[9] || !raw[6])
          return 1;
        printf("%d\n", direct::servo::magnitude(direct::servo::value(raw)));
        if (i < 5)
          usleep(20000);
      }
      fflush(stdout);
      continue;
    }
    int n = line[0] == 'i' ? 250 : line[0] == 'j' ? 6 : 1;
    auto due = direct::now();
    while (n--) {
      uint8_t raw[15 * 15];
      direct::imu_sample s;
      if (!hw.bus.read(ids.data(), 15, 56, 15, raw) || !hw.bus.snapshot(s))
        return 1;
      printf("{\"pos\":[");
      for (int j = 0; j < 15; ++j) {
        auto p = raw + 15 * j;
        if (p[8] || p[9] || !p[6])
          return 1;
        printf("%s%d", j ? "," : "",
               direct::servo::magnitude(direct::servo::value(p)));
      }
      printf("],\"us\":%u,\"q\":[%g,%g,%g,%g]", s.snapshot_us, s.f.q.w, s.f.q.x,
             s.f.q.y, s.f.q.z);
      auto vector = [](const char *key, imu::vec3 v) {
        printf(",\"%s\":[%g,%g,%g]", key, v.x, v.y, v.z);
      };
      vector("accel", s.a.accel);
      vector("gyro", s.a.gyro);
      vector("gravity", s.f.gravity);
      vector("bias", s.f.bias);
      puts("}");
      fflush(stdout);
      due += 20000000;
      auto t = direct::now();
      if (due > t)
        usleep((due - t) / 1000);
    }
  }
  return hw.finish() ? 0 : 1;
}
