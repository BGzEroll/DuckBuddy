#pragma once
#include "imu.h"
#include <string.h>
namespace direct {
enum sample_status : uint32_t {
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
constexpr unsigned healthy_status = axes_valid | fusion_valid;
constexpr unsigned snapshot_size = 116;
static_assert(sizeof(imu::quaternion) == 16 &&
              12 + imu::axes_size + imu::fusion_size == snapshot_size);
struct imu_sample {
  float tick_us;
  uint32_t snapshot_us, status;
  imu::six_axis a;
  imu::fusion f;
  // Both targets are little endian. Copy scalars only, never structure padding.
  template <bool pack> void fields(uint8_t *b) {
    static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ &&
                  sizeof(float) == 4);
    auto field = [&](unsigned n, auto &v) {
      if constexpr (pack)
        memcpy(b + n, &v, sizeof v);
      else
        memcpy(&v, b + n, sizeof v);
    };
    auto vector = [&](unsigned n, imu::vec3 &v) {
      field(n, v.x);
      field(n + 4, v.y);
      field(n + 8, v.z);
    };
    field(0, tick_us);
    field(4, snapshot_us);
    field(8, status);
    field(12, a.ticks);
    field(20, a.published_us);
    field(24, a.dt_s);
    vector(28, a.accel);
    vector(40, a.gyro);
    field(52, a.sequence);
    field(56, f.ticks);
    field(64, f.published_us);
    field(68, f.dt_s);
    field(72, f.q.w);
    field(76, f.q.x);
    field(80, f.q.y);
    field(84, f.q.z);
    vector(88, f.gravity);
    vector(100, f.bias);
    field(112, f.sequence);
  }
};
} // namespace direct
