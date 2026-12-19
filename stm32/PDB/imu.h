#pragma once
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

// SYSCLK/APB 已设为 64 MHz。初始化一次，返回 WHO_AM_I 是否匹配。
bool init();
bool pending();
void process(); // 前台单次最多解析一个 FIFO 批次，不等待硬件
float tick_us();

// 首次发布前为 nullptr。在同一次 ISR 中使用，或在主循环下次 process() 前使用。
const SixAxis *get_axes();
const Fusion *get_fusion();
} // namespace imu
