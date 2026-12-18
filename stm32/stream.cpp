#include "stream.h"
#include "stm32g031xx.h"
#include <string.h>

namespace imu {
static const SixAxis *volatile latest_axes;
static const Fusion *volatile latest_fusion;
const SixAxis *get_axes() { return latest_axes; }
const Fusion *get_fusion() { return latest_fusion; }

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
    uint32_t bits = uint32_t(h & 0x8000) << 16;
    unsigned exp = (h >> 10) & 31;
    unsigned fraction = h & 1023;
    if (exp) {
        bits |= ((exp + 112) << 23) | (fraction << 13);
    } else if (fraction) {
        // binary16 次正规数的值是 fraction × 2^-24。
        unsigned top = 31 - __builtin_clz(fraction);
        bits |= ((103 + top) << 23) | ((fraction << (23 - top)) & 0x7fffff);
    }
    float value;
    memcpy(&value, &bits, 4);
    return value;
}

// IEEE 754 逐位开方。这里的输入只有 +0 或正的正规数。
// 每轮产生一位有效数。最终余数 > q 才向上舍入，平方根不会恰落在两值中点。
float root(float value) {
    uint32_t bits;
    memcpy(&bits, &value, 4);
    if (!bits) return 0;
    int e = int(bits >> 23) - 127;
    uint32_t rem = ((bits & 0x7fffff) | 0x800000) << (e & 1);
    uint32_t q = 0;
    for (uint32_t bit = 1u << 23; bit; bit >>= 1) {
        uint32_t trial = 2 * q + bit;
        if (rem >= trial) {
            rem -= trial;
            q += bit;
        }
        rem <<= 1;
    }
    bits = (uint32_t((e >> 1) + 126) << 23) + q + ((rem >> 1) > q);
    memcpy(&value, &bits, 4);
    return value;
}

Quaternion rotation(const uint16_t xyz[3], const Fusion *previous) {
    float x = half(xyz[0]), y = half(xyz[1]), z = half(xyz[2]);
    float norm2 = x * x + y * y + z * z;
    float w = 0;
    if (norm2 > 1) { // ST sflp2q：半精度舍入可能使向量超出单位球
        float k = 1 / root(norm2);
        x *= k;
        y *= k;
        z *= k;
    } else {
        w = root(1 - norm2);
    }
    if (previous) {
        const auto &last = previous->q;
        if (w * last.w + x * last.x + y * last.y + z * last.z < 0) return {-w, -x, -y, -z};
    }
    return {w, x, y, z};
}

// 写入非活动槽，全部字段就绪后才切换单个对齐指针。
void publish_axes() {
    static SixAxis buffers[2];
    const auto *previous = latest_axes;
    auto &a = buffers[previous == buffers];
#if TELEMETRY
    if (previous && slot.ticks - previous->ticks != slot_ticks) stats->gaps++;
#endif
    a.ticks = slot.ticks;
    a.accel = scale(slot.accel, 0.000244f * g);
    a.gyro = scale(slot.gyro, 0.035f * rad);
    a.published = TIM2->CNT;
    __DMB();
    latest_axes = &a;
#if TELEMETRY
    stats->axes++;
    trace(a, slot.accel, slot.gyro);
#endif
}

void publish_fusion() {
    static Fusion buffers[2];
    const auto *previous = latest_fusion;
    auto &f = buffers[previous == buffers];
#if TELEMETRY
    if (previous && slot.ticks - previous->ticks != 2 * slot_ticks) stats->gaps++;
#endif
    f.ticks = slot.ticks;
    f.q = rotation(slot.xyz, previous);
    f.gravity = scale(slot.gravity, 0.000061f * g);
    f.bias = scale(slot.bias, 0.004375f * rad);
    f.published = TIM2->CNT;
    __DMB();
    latest_fusion = &f;
#if TELEMETRY
    stats->fusion++;
    trace(f, slot.xyz, slot.gravity, slot.bias);
#endif
}

uint16_t le16(const uint8_t *p) { return p[0] | uint16_t(p[1] << 8); }
Raw3 vector(const uint8_t *p) { return {int16_t(le16(p)), int16_t(le16(p + 2)), int16_t(le16(p + 4))}; }

void timestamp(const uint8_t *p) {
    uint32_t raw = le16(p) | (uint32_t(le16(p + 2)) << 16);
    uint32_t delta = raw - uint32_t(slot.ticks);
#if TELEMETRY
    if (slot.ticks && delta != slot_ticks) stats->gaps++;
    stats->timestamps++;
#endif
    slot.ticks += delta;
    slot.mask |= Time;
}
} // namespace

void parse_fifo(const uint8_t *p) {
    // 编译期确定的 TAG 偏移。空字的低三位及载荷不保证为零。
    unsigned tags = 0;
    for (unsigned i = 0; i < FIFO_WORDS; ++i) tags |= p[7 * i];
    if (tags < 8) {
#if TELEMETRY
        stats->empty += FIFO_WORDS;
#endif
        return;
    }
#if PROFILE
    bool carried = slot.mask & Time;
#endif
    for (unsigned i = 0; i < FIFO_WORDS; i++, p += 7) {
        unsigned tag = p[0] >> 3;
        if (!tag) {
#if TELEMETRY
            stats->empty++;
#endif
            continue;
        }
        unsigned cnt = (p[0] >> 1) & 3;
        if (cnt != slot.cnt || tag == 0x04) {
#if PROFILE
            carried = false;
#endif
#if TELEMETRY
            if (slot.mask & (axes | sflp)) stats->incomplete++;
#endif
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
#if TELEMETRY
            stats->errors++;
#endif
            continue;
        }
        if (!(slot.mask & Time)) continue;
        if ((slot.mask & axes) == axes) {
            slot.mask &= ~axes;
#if PROFILE
            if (carried) stats->split_axes++;
#endif
            publish_axes();
        }
        if ((slot.mask & sflp) == sflp) {
            slot.mask &= ~sflp;
#if PROFILE
            if (carried) stats->split_fusion++;
#endif
            publish_fusion();
        }
    }
}
} // namespace imu
