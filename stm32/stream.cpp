#include "stream.h"
#include "stm32g031xx.h"
#include <math.h>
#include <string.h>

int8_t fine;
const SixAxis *volatile latest_axes;
const Fusion *volatile latest_fusion;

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

// int16 × 正常量。把 binary32 的 24 位尾数拆开做两次整数乘法，
// 保留 40 位乘积，再一次舍入到最近偶数。系数位型在编译期确定。
__attribute__((noinline)) float scaled(int16_t v, float k) {
    if (!v) return 0;
    uint32_t bits;
    memcpy(&bits, &k, 4);
    uint32_t n = v < 0 ? -v : v;
    uint32_t low = n * (bits & 65535);
    uint32_t high = n * (((bits >> 16) & 127) | 128) + (low >> 16);
    unsigned shift = 24 - __builtin_clz(high);
    uint32_t mantissa = (high << (16 - shift)) | ((low & 65535) >> shift);
    uint32_t remainder = low & ((1u << shift) - 1);
    uint32_t round = (remainder + (((1u << shift) - 1 + (mantissa & 1)) >> 1)) >> shift;
    bits = (uint32_t(v < 0) << 31) + (bits & 0x7f800000) + (shift << 23) + (mantissa - 0x800000) + round;
    float value;
    memcpy(&value, &bits, 4);
    return value;
}

Vec3 scale(Raw3 v, float k) { return {scaled(v.x, k), scaled(v.y, k), scaled(v.z, k)}; }

// SFLP 的有限 binary16 分量均可精确扩展到 binary32。
float half(uint16_t h) {
    unsigned exponent = (h >> 10) & 31;
    if (!exponent) {
        float v = (h & 1023) * 0x1p-24f;
        return h & 0x8000 ? -v : v;
    }
    uint32_t bits = (uint32_t(h & 0x8000) << 16) | ((exponent + 112) << 23) | (uint32_t(h & 1023) << 13);
    float v;
    memcpy(&v, &bits, 4);
    return v;
}

Quaternion rotation(const uint16_t xyz[3]) {
    static Quaternion last;
    float x = half(xyz[0]), y = half(xyz[1]), z = half(xyz[2]);
    float norm2 = x * x + y * y + z * z;
    float w = 0;
    if (norm2 > 1) { // ST sflp2q：半精度舍入可能使向量超出单位球
        float k = 1 / sqrtf(norm2);
        x *= k;
        y *= k;
        z *= k;
    } else {
        w = sqrtf(1 - norm2);
    }
    if (w * last.w + x * last.x + y * last.y + z * last.z < 0)
        last = {-w, -x, -y, -z};
    else
        last = {w, x, y, z};
    return last;
}

// 写入非活动槽，全部字段就绪后才切换单个对齐指针。
void publish_axes() {
    static SixAxis buffers[2];
    auto &a = buffers[latest_axes == buffers];
    if (latest_axes && slot.ticks - latest_axes->ticks != 48) stats->gaps++;
    a.ticks = slot.ticks;
    a.accel = scale(slot.accel, 0.000244f * g);
    a.gyro = scale(slot.gyro, 0.035f * rad);
    a.published = TIM2->CNT;
    __DMB();
    latest_axes = &a;
    stats->axes++;
    trace(a, slot.accel, slot.gyro);
}

void publish_fusion() {
    static Fusion buffers[2];
    auto &f = buffers[latest_fusion == buffers];
    if (latest_fusion && slot.ticks - latest_fusion->ticks != 96) stats->gaps++;
    f.ticks = slot.ticks;
    f.q = rotation(slot.xyz);
    f.gravity = scale(slot.gravity, 0.000061f * g);
    f.bias = scale(slot.bias, 0.004375f * rad);
    f.published = TIM2->CNT;
    __DMB();
    latest_fusion = &f;
    stats->fusion++;
    trace(f, slot.xyz, slot.gravity, slot.bias);
}

uint16_t le16(const uint8_t *p) { return p[0] | uint16_t(p[1] << 8); }
Raw3 vector(const uint8_t *p) { return {int16_t(le16(p)), int16_t(le16(p + 2)), int16_t(le16(p + 4))}; }

void timestamp(const uint8_t *p) {
    uint32_t raw = le16(p) | (uint32_t(le16(p + 2)) << 16);
    uint32_t delta = raw - uint32_t(slot.ticks);
    if (slot.ticks && delta != 48) stats->gaps++;
    slot.ticks += delta;
    stats->timestamps++;
    slot.mask |= Time;
}
} // namespace

void parse_fifo(const uint8_t *p) {
#if FIFO_WORDS == 4
    if ((p[0] | p[7] | p[14] | p[21]) < 8) {
        stats->empty += 4;
        return;
    }
#endif
    for (unsigned i = 0; i < FIFO_WORDS; i++, p += 7) {
        unsigned tag = p[0] >> 3;
        if (!tag) {
            stats->empty++;
            continue;
        }
        unsigned cnt = (p[0] >> 1) & 3;
        // 每个新时间戳开启时隙。空字可能夹在有效字之间，SFLP 可能跨越多次 DMA。
        if (cnt != slot.cnt || tag == 0x04) {
            if (slot.mask & (axes | sflp)) stats->incomplete++;
            slot.cnt = cnt;
            slot.mask = 0;
        }
        switch (tag) {
        case 0x01:
            slot.gyro = vector(p + 1);
            slot.mask |= Gyro;
            break;
        case 0x02:
            slot.accel = vector(p + 1);
            slot.mask |= Acc;
            break;
        case 0x04:
            timestamp(p + 1);
            break;
        case 0x13:
            for (unsigned j = 0; j < 3; ++j) slot.xyz[j] = le16(p + 1 + 2 * j);
            slot.mask |= Rotation;
            break;
        case 0x16:
            slot.bias = vector(p + 1);
            slot.mask |= Bias;
            break;
        case 0x17:
            slot.gravity = vector(p + 1);
            slot.mask |= Gravity;
            break;
        default:
            stats->errors++;
            continue;
        }
        if (!(slot.mask & Time)) continue;
        if ((slot.mask & axes) == axes) {
            slot.mask &= ~axes;
            publish_axes();
        }
        if ((slot.mask & sflp) == sflp) {
            slot.mask &= ~sflp;
            publish_fusion();
        }
    }
}
