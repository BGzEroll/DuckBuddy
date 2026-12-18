#include "stm32g031xx.h"
#include "stream.h"
#include <string.h>

namespace {
char ring[2048];
// SEGGER RTT control block, up channel 0, NO_BLOCK_SKIP
struct Channel {
    const char *name;
    char *data;
    uint32_t size;
    volatile uint32_t write, read;
    uint32_t flags;
};
struct Control {
    char id[16];
    uint32_t up, down;
    Channel channel;
} rtt = {"SEGGER RTT", 1, 0, {"IMU", ring, sizeof ring, 0, 0, 0}};

template<class T>
void send(uint8_t kind, const T &value) {
    static_assert(sizeof(T) % 4 == 0);
    constexpr unsigned mask = sizeof(ring)-1;
    constexpr unsigned size = 4 + sizeof(T);
    unsigned pos = rtt.channel.write;
    if (((rtt.channel.read - pos - 1) & mask) < size) {
        stats.dropped++;
        return;
    }
    ring[pos] = 0xda;
    ring[pos+1] = 0x6b;
    ring[pos+2] = kind;
    ring[pos+3] = fine;
    pos = (pos+4) & mask;
    unsigned first = sizeof(ring) - pos;
    if (first > sizeof(T)) first = sizeof(T);
    memcpy(ring + pos, &value, first);
    memcpy(ring, reinterpret_cast<const char *>(&value) + first, sizeof(T)-first);
    __DMB();
    rtt.channel.write = (pos + sizeof(T)) & mask;
}
}

SixAxis latest_axes;
Fusion latest_fusion;

// 线上的三轴向量保留原始计数，四元数保留 MCU 恢复后的完整 float 精度。
void publish(const SixAxis &sample, Raw3 accel, Raw3 gyro) {
    latest_axes = sample;
    static unsigned divider;
    if (++divider == RTT_DIV) {
        divider = 0;
        struct Packet { uint32_t lo, hi; Raw3 a, g; };
        send(1, Packet{uint32_t(sample.ticks), uint32_t(sample.ticks >> 32), accel, gyro});
    }
}

void publish(const Fusion &sample, Raw3 gravity, Raw3 bias) {
    latest_fusion = sample;
    static unsigned divider;
    if (++divider == RTT_DIV) {
        divider = 0;
        struct Packet { uint32_t lo, hi; Quaternion q; Raw3 gravity, bias; };
        send(2, Packet{uint32_t(sample.ticks), uint32_t(sample.ticks >> 32), sample.q, gravity, bias});
    }
}

void report() {
    send(3, stats);
}
