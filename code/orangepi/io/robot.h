#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    enum
    {
        robot_axes = 15,
        robot_all = 0x7fff
    };
    enum robot_result
    {
        robot_ok = 0,
        robot_sent = 1,
        robot_prefilled = 2,
        robot_deferred = 3,
        robot_idle = 4,
        robot_held = 5,
        robot_error = -1,
        robot_denied = -2,
        robot_late = -3,
        robot_expired = -4,
        robot_unknown = -5
    };
    typedef struct robot_session robot_session;

    typedef struct robot_joint
    {
        double position, velocity, current_ma, target, volts; // rad、rad/s、有符号 mA、回读 rad、V
        int16_t load;
        uint8_t temperature, moving;
    } robot_joint;

    typedef struct robot_imu
    {
        uint64_t ticks[2];
        uint32_t snapshot_us, published_us[2], sequence[2]; // 六轴、融合
        float tick_us;
        float raw_accel[3], raw_gyro[3], raw_q[4], bias[3]; // 传感器系
        double accel[3], gyro[3], q[4], gravity[3];         // 躯干系，m/s²、rad/s、wxyz、单位下向量
    } robot_imu;

    typedef struct robot_sample
    {
        uint64_t start_ns, servo_ns, finish_ns; // CLOCK_MONOTONIC
        uint32_t tick;
        uint16_t request;
        uint8_t ready, head_low;
        robot_joint joints[robot_axes];
        robot_imu imu;
    } robot_sample;

    typedef struct robot_status
    {
        double sent[robot_axes]; // 最后排空的目标，rad
        uint32_t sent_tick, requests, timeouts, checksum_errors, frame_errors, device_errors, recoveries;
        uint16_t sent_mask, torque, uncertain; // 最后一次发送、已确认上力、未确认轴
        uint8_t motion, blocked;
    } robot_status;

    robot_session *robot_init(uint8_t six_face);
    int32_t robot_authorize(robot_session *s);
    int32_t robot_read(robot_session *s, robot_sample *sample);
    int32_t robot_set_torque(robot_session *s, uint16_t mask, const uint8_t *kp);
    int32_t robot_set_gain(robot_session *s, const uint8_t *kp);
    int32_t robot_write(robot_session *s, uint32_t tick, const double *radians);
    int32_t robot_adjust(robot_session *s, uint32_t tick, uint16_t mask, const double *radians);
    int32_t robot_pickup(robot_session *s, uint32_t tick, const double *radians);
    void robot_get_status(const robot_session *s, robot_status *out);
    int32_t robot_recover_read(robot_session *s);
    int32_t robot_shutdown(robot_session *s);

#ifdef __cplusplus
}
#endif
