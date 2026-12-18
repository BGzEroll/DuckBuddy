#pragma once
#include <stdint.h>

struct Raw3 {
    int16_t x, y, z;
};
struct Vec3 {
    float x, y, z;
};
struct Quaternion {
    float w, x, y, z;
};

// 读取者在同一中断中取一次指针并使用。主线程是唯一写入者。
struct SixAxis {
    uint64_t ticks;
    uint32_t published;
    Vec3 accel, gyro;
};
struct Fusion {
    uint64_t ticks;
    uint32_t published;
    Quaternion q;
    Vec3 gravity, bias;
};
extern const SixAxis *volatile latest_axes;
extern const Fusion *volatile latest_fusion;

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
};
extern Stats *stats;
extern int8_t fine;
void parse_fifo(const uint8_t *words);
void trace(const SixAxis &sample, Raw3 accel, Raw3 gyro);
void trace(const Fusion &sample, const uint16_t xyz[3], Raw3 gravity, Raw3 bias);
void clock_pair(uint32_t ticks, uint32_t cycles);
void report();
