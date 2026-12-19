#pragma once
#include <stddef.h>
#include <stdint.h>

namespace imu {
struct Vec3 {
    float x, y, z;
};
struct Quaternion {
    float w, x, y, z;
};

struct SixAxis {
    uint64_t ticks;        // IMU 时隙，低 32 位是芯片原值
    uint32_t published_us; // STM32 发布时间，按 uint32_t 作差
    float dt_s;            // 相邻同类 IMU 采样间隔，首帧为 0
    Vec3 accel, gyro;      // m/s²，rad/s
    uint32_t sequence;
};
struct Fusion {
    uint64_t ticks;
    uint32_t published_us; // STM32 发布时间，按 uint32_t 作差
    float dt_s;
    Quaternion q;
    Vec3 gravity, bias; // m/s²，rad/s
    uint32_t sequence;
};

// 线格式止于 sequence 字段，排除结构体尾部的对齐填充。
constexpr unsigned axes_size = offsetof(SixAxis, sequence) + sizeof(uint32_t);
constexpr unsigned fusion_size = offsetof(Fusion, sequence) + sizeof(uint32_t);
constexpr unsigned payload_size = sizeof(float) + axes_size + fusion_size;
static_assert(axes_size == 44 && fusion_size == 60 && payload_size == 108);
} // namespace imu
