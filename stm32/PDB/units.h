#pragma once
#include <stdint.h>
#include <string.h>

// 仅用于非零正的物理量换算系数。
float scale_count(int16_t raw, float coefficient);

// int16 × 正常量。把 binary32 的 24 位尾数拆开做两次整数乘法，
// 保留 40 位乘积，再一次舍入到最近偶数。系数位型在编译期确定。
__attribute__((always_inline)) inline float scaled_constant(int16_t v, float k) {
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
