#include "periodic.h"
#include <cstdio>
#include <cstdlib>
using namespace direct;
int main(int argc, char **argv) {
  if (argc != 3 && argc != 7)
    return 2;
  hardware hw{};
  servo_ids ids{};
  uint8_t regs[count * 71];
  for (unsigned i = 0; i < count; i++)
    ids[i] = 10 + i;
  if (argc == 3 && !strcmp(argv[1], "probe")) {
    if (strcmp(argv[2], "86") || !hw.open(ids, regs))
      return 1;
    // 86 is absent from the verified 10..24 roster. No actuator writes.
    if (!hw.bus.ping(10) || hw.bus.ping(86) || hw.bus.got ||
        !hw.bus.recover_read() || !hw.bus.ping(24) || !hw.finish())
      return 1;
    puts("missing ID 86, bounded recovery and verified roster OK");
    return 0;
  }
  if (argc != 7)
    return 2;
  unsigned num = atoi(argv[1]);
  cycle_plan plan{unsigned(atoi(argv[2])), unsigned(atoi(argv[3])),
            unsigned(atoi(argv[4])), unsigned(atoi(argv[5])),
            bool(atoi(argv[6]))};
  if (!num || !plan.hz || plan.hz > 200 || plan.slow > count ||
      (plan.width != 4 && plan.width != 15) || !plan.group)
    return 2;
  if (!hw.open(ids, regs))
    return 1;
  uint32_t health[9];
  if (!hw.bus.call(pdb_health, health, sizeof health) || health[0] != healthy_status)
    return 1;
  periodic worker(hw);
  observation o{};
  worker.start(plan);
  printf("scheduled,start,servo,end,snapshot,status,tick_us,at,ft,ap,fp,as,fs,"
         "adt,fdt,ax,ay,az,gx,gy,gz,qw,qx,qy,qz,feedback\n");
  unsigned missed = 0, overdue = 0;
  uint32_t prev = 0;
  while (o.tick < num + unsigned(plan.slow != 0)) {
    if (!worker.wait(o) || o.transmitted || o.updated != 32767)
      return 1;
    missed += o.tick - prev - 1;
    prev = o.tick;
    if (o.tick == 1 && plan.slow)
      continue;
    const auto &s = o.imu;
    auto &a = s.a;
    auto &f = s.f;
    if (o.finish > o.scheduled + 1000000000 / plan.hz)
      overdue++;
    printf("%lu,%lu,%lu,%lu,%u,%u,%.9g,%lu,%lu,%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g,"
           "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,",
           o.scheduled, o.start, o.servo_done, o.finish, s.snapshot_us,
           s.status, s.tick_us, a.ticks, f.ticks, a.published_us,
           f.published_us, a.sequence, f.sequence, a.dt_s, f.dt_s, a.accel.x,
           a.accel.y, a.accel.z, a.gyro.x, a.gyro.y, a.gyro.z, f.q.w, f.q.x,
           f.q.y, f.q.z);
    for (auto &j : o.joints) {
      if ((plan.slow || plan.width == 15) && j.voltage < 66)
        return 1;
      printf("%02x%02x%02x%02x", j.position & 255, j.position >> 8,
             abs(j.speed) & 255, (abs(j.speed) >> 8) | (j.speed < 0 ? 128 : 0));
    }
    putchar('\n');
    if (o.tick % plan.hz == 0)
      fflush(stdout);
  }
  worker.stop();
  uint32_t after[9];
  if (!hw.bus.call(pdb_health, after, sizeof after))
    return 1;
  for (unsigned k = 0; k < 6; k++)
    if (after[k] != health[k])
      return 1;
  uint64_t stats[8];
  auto &bus = hw.bus;
  if (!hw.finish() || !bus.stats(stats))
    return 1;
  fprintf(stderr,
          "requests=%u irq=%lu OE=%lu line=%lu dropped=%lu DMAerr=%lu "
          "bytes=%lu DMA=%lu over=%u skipped=%u consumer_missed=%u stack=%u\n",
          bus.requests, stats[1] - bus.before[1], stats[2] - bus.before[2],
          stats[3] - bus.before[3], stats[4] - bus.before[4],
          stats[5] - bus.before[5], stats[6] - bus.before[6], stats[7], overdue,
          o.skipped, missed, after[8]);
}
