#pragma once
#include <stdint.h>

struct Raw3 { int16_t x, y, z; };
struct Vec3 { float x, y, z; };
struct Quaternion { float w, x, y, z; };

struct SixAxis {
    uint64_t ticks;
    Vec3 accel, gyro; // m/s², rad/s
};
struct Fusion {
    uint64_t ticks;
    Quaternion q;
    Vec3 gravity, bias; // m/s², rad/s
};

struct Latency { uint32_t count, sum, peak; };

struct Stats {
    uint32_t bursts, empty, timestamps, axes, fusion;
    uint32_t gaps, incomplete, errors, dropped;
    uint32_t active, dma_cycles, max_dma, max_work;
    Latency six_age, fusion_age;
};

extern Stats stats;
extern SixAxis latest_axes;
extern Fusion latest_fusion;
extern int8_t fine;
extern float tick_us;
void parse_fifo(const uint8_t *words);
void publish(const SixAxis &sample, Raw3 accel, Raw3 gyro);
void publish(const Fusion &sample, Raw3 gravity, Raw3 bias);
void report();
