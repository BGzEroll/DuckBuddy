#pragma once
#include "imu.h"

namespace imu {
struct Raw3 {
    int16_t x, y, z;
};
extern float tick_seconds;
void parse_fifo(const uint8_t *words);

#if TELEMETRY
extern int8_t fine;
extern uint32_t slot_ticks;
struct Timing {
    uint32_t sum, peak;
    void add(uint32_t cycles) {
        sum += cycles;
        if (cycles > peak) peak = cycles;
    }
};
struct Stats {
    uint32_t bursts, empty, timestamps, axes, fusion, gaps, incomplete, errors;
    uint32_t dropped, bytes, checks, level, backlog, overflow, extra;
    uint32_t period, idle, stack;
    Timing transfer, timer, dma, parse, response;
    uint32_t irq_count, scheduled, busy_end;
    uint32_t step, divider, words, split_axes, split_fusion;
    uint32_t misses, busy_skips, full_skips, overlap, queued, load_irqs;
    uint32_t wakeups;
};
extern Stats *stats;
void trace(uint32_t cycles, const SixAxis &sample, Raw3 accel, Raw3 gyro);
void trace(uint32_t cycles, const Fusion &sample, const uint16_t xyz[3], Raw3 gravity, Raw3 bias);
void clock_pair(uint32_t ticks, uint32_t cycles);
void report();
#endif
} // namespace imu
