#pragma once
#include <stdint.h>
#include <string.h>

namespace imu
{
    struct vec3
    {
        float x, y, z;
    };
    struct quaternion
    {
        float w, x, y, z;
    };

    struct six_axis
    {
        uint64_t ticks;        // IMU 时隙，低 32 位是芯片原值
        uint32_t published_us; // STM32 发布时间，按 uint32_t 作差
        vec3 accel, gyro;      // m/s²，rad/s
        uint32_t sequence;
    };
    struct fusion
    {
        uint64_t ticks;
        uint32_t published_us; // STM32 发布时间，按 uint32_t 作差
        quaternion q;
        vec3 bias; // rad/s
        uint32_t sequence;
    };
} // namespace imu

namespace direct
{
    enum sample_status : uint32_t
    {
        axes_valid = 1,
        fusion_valid = 2,
        axes_stale = 4,
        fusion_stale = 8,
        overflow = 16,
        spi_error = 32,
        time_error = 64,
        recovering = 128,
        imu_fault = 256,
        echo_error = 512
    };
    constexpr uint32_t healthy_status = axes_valid | fusion_valid;
    constexpr uint32_t snapshot_size = 92;

    struct imu_sample
    {
        uint32_t snapshot_us, status;
        imu::six_axis a;
        imu::fusion f;
        // 两端均为小端，逐标量复制，跳过结构体填充。
        template <bool pack> void fields(uint8_t *b)
        {
            static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && sizeof(float) == 4);
            auto field = [&](uint32_t n, auto &v)
            {
                if constexpr(pack)
                {
                    memcpy(b + n, &v, sizeof v);
                }
                else
                {
                    memcpy(&v, b + n, sizeof v);
                }
            };
            auto vector = [&](uint32_t n, imu::vec3 &v)
            {
                field(n, v.x);
                field(n + 4, v.y);
                field(n + 8, v.z);
            };
            field(0, snapshot_us);
            field(4, status);
            field(8, a.ticks);
            field(16, a.published_us);
            vector(20, a.accel);
            vector(32, a.gyro);
            field(44, a.sequence);
            field(48, f.ticks);
            field(56, f.published_us);
            field(60, f.q.w);
            field(64, f.q.x);
            field(68, f.q.y);
            field(72, f.q.z);
            vector(76, f.bias);
            field(88, f.sequence);
        }
    };
} // namespace direct
