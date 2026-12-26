#include "direct.h"
#include <cstdio>
#include <cstdlib>

#include <time.h>
using namespace direct;
int main(int argc, char **argv) {
  if (argc != 4 && argc != 5)
    return 2;
  unsigned hz = atoi(argv[1]), width = atoi(argv[2]), num = atoi(argv[3]);
  unsigned stride = argc == 5 ? atoi(argv[4]) : 0;
  if ((stride && width != 4) || !hz || hz > 200 ||
      (width && width != 4 && width != 15) || !num)
    return 2;
  Bus bus;
  uint8_t ids[count], regs[count * 71], data[count * 15], info[36];
  for (unsigned i = 0; i < count; i++)
    ids[i] = 10 + i;
  if (!bus.open_port() || !bus.call(Info, info, 36) || word(info) != 1 ||
      !bus.inventory(ids, regs))
    return 1;
  uint32_t health[9];
  if (!bus.call(Health, health, sizeof health) || health[0])
    return 1;
  printf("scheduled,start,servo,end,snapshot,status,tick_us,at,ft,ap,fp,as,fs,"
         "adt,fdt,ax,ay,az,gx,gy,gz,qw,qx,qy,qz,feedback\n");
  uint64_t step = 1000000000 / hz, slot = now() + step;
  Sample last{};
  for (unsigned i = 0; i < num; i++, slot += step) {
    auto wait = timespec{long(slot / 1000000000), long(slot % 1000000000)};
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wait, nullptr);
    auto start = now();
    if (width && !bus.read(ids, count, 56, width, data))
      return 1;
    auto servo = now();
    if (stride && i % stride == 0) {
      uint8_t slow[9];
      if (!bus.read(ids + (i / stride) % count, 1, 62, sizeof slow, slow) ||
          slow[0] < 66 || slow[2] || slow[3])
        return 1;
    }
    Sample s;
    if (!bus.snapshot(s))
      return 1;
    auto end = now();
    auto &a = s.a;
    auto &f = s.f;
    if (i && (a.ticks <= last.a.ticks || f.ticks <= last.f.ticks ||
              int32_t(a.sequence - last.a.sequence) <= 0 ||
              int32_t(f.sequence - last.f.sequence) <= 0 ||
              int32_t(s.snapshot_us - last.snapshot_us) <= 0))
      return 1;
    for (unsigned j = 0; width && j < count; ++j) {
      auto r = data + width * j;
      if (r[1] >= 16 || (width == 15 && (r[6] < 66 || r[8] || r[9])))
        return 1;
    }
    last = s;
    printf("%lu,%lu,%lu,%lu,%u,%u,%.9g,%lu,%lu,%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g,"
           "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,",
           slot, start, servo, end, s.snapshot_us, s.status, s.tick_us, a.ticks,
           f.ticks, a.published_us, f.published_us, a.sequence, f.sequence,
           a.dt_s, f.dt_s, a.accel.x, a.accel.y, a.accel.z, a.gyro.x, a.gyro.y,
           a.gyro.z, f.q.w, f.q.x, f.q.y, f.q.z);
    for (unsigned j = 0; j < width * count; j++)
      printf("%02x", data[j]);
    putchar('\n');
    if (i % hz == 0)
      fflush(stdout);
    if (end > slot + step)
      slot += (end - slot) / step * step;
  }
  uint32_t after[9];
  if (!bus.call(Health, after, sizeof after))
    return 1;
  for (unsigned k = 0; k < 6; k++)
    if (after[k] != health[k])
      return 1;
  fprintf(stderr, "health=%u,%u,%u,%u,%u,%u stack=%u\n", after[0], after[1],
          after[2], after[3], after[4], after[5], after[8]);
  uint64_t stats[8];
  if (!bus.inventory(ids, regs) || !bus.stats(stats))
    return 1;
  fprintf(stderr,
          "requests=%u irq=%lu OE=%lu line=%lu dropped=%lu DMAerr=%lu "
          "bytes=%lu DMA=%lu\n",
          bus.requests, stats[1] - bus.before[1], stats[2] - bus.before[2],
          stats[3] - bus.before[3], stats[4] - bus.before[4],
          stats[5] - bus.before[5], stats[6] - bus.before[6], stats[7]);
}
