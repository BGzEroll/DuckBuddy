#include "stream.h"
#include <math.h>
#include <string.h>

Stats stats;
int8_t fine;
float tick_us;

namespace {
struct Slot {
    uint8_t cnt, mask;
    uint16_t xyz[3];
    Raw3 accel, gyro, gravity, bias;
    uint64_t ticks;
} slot;

enum : uint8_t { Time = 1, Acc = 2, Gyro = 4, Rotation = 8, Gravity = 16, Bias = 32 };
constexpr uint8_t axes = Acc | Gyro, sflp = Rotation | Gravity | Bias;
constexpr float g = 9.80665f, rad = 0.01745329252f;

Vec3 scale(Raw3 v, float k) {
    return {v.x * k, v.y * k, v.z * k};
}

// SFLP 的有限 binary16 分量均可精确扩展到 binary32。
float half(uint16_t h) {
    unsigned exponent = (h >> 10) & 31;
    if (!exponent) {
        float v = (h & 1023) * 0x1p-24f;
        return h & 0x8000 ? -v : v;
    }
    uint32_t bits = (uint32_t(h & 0x8000) << 16) | ((exponent + 112) << 23)
                  | (uint32_t(h & 1023) << 13);
    float v;
    memcpy(&v, &bits, 4);
    return v;
}

Quaternion rotation(const uint16_t xyz[3]) {
    static Quaternion last;
    float x = half(xyz[0]), y = half(xyz[1]), z = half(xyz[2]);
    float norm2 = x*x + y*y + z*z;
    float w = 0;
    if (norm2 > 1) { // ST sflp2q：半精度舍入可能使向量超出单位球
        float k = 1 / sqrtf(norm2);
        x *= k; y *= k; z *= k;
    } else {
        w = sqrtf(1 - norm2);
    }
    if (w*last.w + x*last.x + y*last.y + z*last.z < 0)
        last = {-w, -x, -y, -z};
    else
        last = {w, x, y, z};
    return last;
}

void timestamp(const uint8_t *p) {
    uint32_t raw;
    memcpy(&raw, p, 4);
    uint32_t delta = raw - uint32_t(slot.ticks);
    if (slot.ticks && delta != 48) stats.gaps++;
    slot.ticks += delta;
    stats.timestamps++;
    slot.mask |= Time;
}
}

void parse_fifo(const uint8_t *p) {
    for (unsigned i = 0; i < FIFO_WORDS; i++, p += 7) {
        unsigned tag = p[0] >> 3;
        if (!tag) {
            stats.empty++;
            continue;
        }
        unsigned cnt = (p[0] >> 1) & 3;
        // 每个新时间戳开启时隙。空字可能夹在有效字之间，SFLP 可能跨越多次 DMA。
        if (cnt != slot.cnt || tag == 0x04) {
            if (slot.mask & (axes | sflp)) stats.incomplete++;
            slot.cnt = cnt;
            slot.mask = 0;
        }
        switch (tag) {
        case 0x01: memcpy(&slot.gyro, p+1, 6); slot.mask |= Gyro; break;
        case 0x02: memcpy(&slot.accel, p+1, 6); slot.mask |= Acc; break;
        case 0x04: timestamp(p+1); break;
        case 0x13: memcpy(slot.xyz, p+1, 6); slot.mask |= Rotation; break;
        case 0x16: memcpy(&slot.bias, p+1, 6); slot.mask |= Bias; break;
        case 0x17: memcpy(&slot.gravity, p+1, 6); slot.mask |= Gravity; break;
        default: stats.errors++; continue;
        }
        if (!(slot.mask & Time)) continue;
        if ((slot.mask & axes) == axes) {
            slot.mask &= ~axes;
            if (latest_axes.ticks && slot.ticks - latest_axes.ticks != 48) stats.gaps++;
            stats.axes++;
            publish(SixAxis{slot.ticks, scale(slot.accel, 0.000244f*g),
                           scale(slot.gyro, 0.035f*rad)}, slot.accel, slot.gyro);
        }
        if ((slot.mask & sflp) == sflp) {
            slot.mask &= ~sflp;
            if (latest_fusion.ticks && slot.ticks - latest_fusion.ticks != 96) stats.gaps++;
            stats.fusion++;
            publish(Fusion{slot.ticks, rotation(slot.xyz), scale(slot.gravity, 0.000061f*g),
                           scale(slot.bias, 0.004375f*rad)}, slot.gravity, slot.bias);
        }
    }
}
