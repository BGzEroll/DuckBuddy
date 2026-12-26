#include "drive.h"
#include <csignal>
#include <cstdlib>
#include <numeric>
#include <unistd.h>

using namespace direct;
static volatile sig_atomic_t stop_requested;
static void stop(int) { stop_requested = 1; }

// Standalone release for a supported robot. Never clear an unresolved transfer.
static bool relax(hardware &hw) {
  uint8_t ids[count], torque[count];
  std::iota(ids, ids + count, 10);
  if (!hw.bus.open_port() || !hw.bus.enable_motion() ||
      !hw.bus.read(ids, count, 40, 1, torque))
    return false;
  std::copy(ids, ids + count, hw.ids.begin());
  unsigned mask = 0;
  for (unsigned j = 0; j < count; ++j)
    if (torque[j])
      mask |= 1u << j;
  drive d{hw};
  return d.release(mask) && hw.finish();
}

static bool nudge(drive &d, int j, int delta, int lo, int hi, int gain) {
  observation o{};
  uint8_t kp[count]{};
  kp[j] = gain;
  uint16_t mask = 1u << j;
  if (!d.hw.sample(o, {}))
    return false;
  int start = o.joints[j].position;
  if (start < lo || start > hi || start + delta < lo || start + delta > hi ||
      stop_requested)
    return false;
  if (!d.arm(mask, kp))
    return false;
  int center = d.last[j].position;
  if (std::abs(center - start) > 3 || center + delta < lo ||
      center + delta > hi)
    return false;
  auto due = now();
  int moved = 0;
  for (int tick = 0; tick < 60 && !stop_requested; ++tick) {
    auto t = now();
    if (t < due)
      usleep((due - t) / 1000);
    if (stop_requested || !d.hw.sample(o, {}) || !d.feedback(o))
      return false;
    auto &r = o.joints[j];
    if (r.position < lo || r.position > hi ||
        std::abs(r.position - center) > std::abs(delta) + 12)
      return false;
    if (tick >= 25 && tick < 35)
      moved = r.position - center;
    int step = std::clamp(std::min(tick - 5, 50 - tick), 0, 15);
    int goal = center + delta * step / 15;
    printf("%d,%d,%d,%d,%d,%d,%d,%d\n", tick, goal, r.target, r.position,
           r.speed, r.current, r.voltage, r.temperature);
    d.last[j].position = goal;
    if (stop_requested || now() > due + 17000000 || !d.goals(mask))
      return false;
    due += 20000000;
  }
  return !stop_requested && moved * delta > 0 &&
         std::abs(moved) >= std::abs(delta) / 3 &&
         std::abs(o.joints[j].position - center) <= 10;
}
int main(int argc, char **argv) {
  hardware hw{};
  for (auto sig : {SIGINT, SIGTERM, SIGHUP, SIGPIPE})
    signal(sig, stop);
  if (argc == 2 && !strcmp(argv[1], "relax"))
    return relax(hw) ? 0 : 1;
  if ((argc != 7 && argc != 8) || strcmp(argv[1], "nudge")) {
    fprintf(
        stderr,
        "bench nudge ID DELTA LOWER UPPER CURRENT_COUNTS [KP] | bench relax\n");
    return 2;
  }
  int id = atoi(argv[2]), delta = atoi(argv[3]), lo = atoi(argv[4]),
      hi = atoi(argv[5]), limit = atoi(argv[6]);
  int gain = argc == 8 ? atoi(argv[7]) : 5;
  if (gain < 1 || gain > 10 || id < 10 || id > 24 || delta < -36 ||
      delta > 36 || !delta || lo < 0 || hi > 4095 || lo >= hi || limit < 1 ||
      limit > hd1910_max_current_counts)
    return 2;
  servo_ids ids{};
  std::iota(ids.begin(), ids.end(), 10);
  uint8_t regs[count * 71];
  if (!hw.open(ids, regs))
    return 1;
  auto r = regs + 71 * (id - 10);
  if (r[8] != 1 || r[33] || !hw.bus.enable_motion())
    return 1;
  drive d{hw};
  d.limit = limit;
  d.speed = 16;
  puts("tick,next,target,position,speed,current_raw,voltage_raw,temp_c");
  bool ok = nudge(d, id - 10, delta, lo, hi, gain);
  if (!d.release(d.active) || !hw.finish()) {
    fprintf(stderr, "Torque OFF unconfirmed. Support and disconnect power!\n");
    return 1;
  }
  fprintf(stderr, "all 15 off, movement check %s\n", ok ? "passed" : "failed");
  return ok ? 0 : 1;
}
