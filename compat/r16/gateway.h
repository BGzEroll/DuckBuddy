#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
typedef struct Gateway Gateway;
typedef struct {
    uint64_t ticks[2];
    uint32_t seq[2], published[2], granted;
    float tick_us, gyro[3], accel[3], q[4], gravity[3];
} Motion;
typedef struct {
    float velocity, volts;
    int16_t position, current;
    uint8_t temperature, status;
} Motor;

// 同一线程独占。0 成功，1..10 为 PDB 结果，255 表示交接未知。
int gw_open(Gateway **out, const uint8_t *ids, unsigned count);
void gw_close(Gateway *g);
int gw_exchange(Gateway *g, Motor *motors, Motion *motion);
int gw_imu(Gateway *g, Motion *motion);
int gw_ping(Gateway *g, uint8_t id);
int gw_configure(Gateway *g, uint8_t id, uint8_t reg, uint8_t value);
// 连续字节，按 ids 顺序每台 width 字节。写使用 SYNC_WRITE，不等单台 ACK。
int gw_read(Gateway *g, const uint8_t *ids, unsigned count, uint8_t reg, unsigned width, uint8_t *out);
int gw_write(Gateway *g, const uint8_t *ids, unsigned count, uint8_t reg, unsigned width,
             const uint8_t *data);
int gw_relax(Gateway *g);
#ifdef __cplusplus
}
#endif
