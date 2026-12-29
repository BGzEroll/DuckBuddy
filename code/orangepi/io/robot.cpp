#include "robot.h"
#include "servo.h"
#include "imu.h"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <memory>
#include <sched.h>
#include <time.h>

namespace
{
    using std::abs;
    using std::clamp;
    using std::max;
    using std::min;
    constexpr double pi = 3.14159265358979323846;
    constexpr uint64_t period = 20000000;
    constexpr uint16_t neck = 1u << 5, mouth = 1u << 9;

    double degrees(double rad)
    {
        return rad * (180 / pi);
    }
    double radians(double deg)
    {
        return deg * (pi / 180);
    }

    // 左右腿先镜像到左腿坐标。外壳、脚尖和髋架间隙由同一组组合角决定。
    void legs(double *q)
    {
        double split = clamp(abs(q[2] + q[12]) - 55., 0., 35.) / 35;
        double tuck = clamp((min(q[3], -q[13]) - 30) / 30, 0., 1.);
        auto ankle_x = [](double hip, double knee)
        { return 42 * std::sin(radians(-58 - hip)) + 45 * std::sin(radians(knee - hip - 2)); };
        double gap = abs(ankle_x(q[2], q[3]) - ankle_x(-q[12], -q[13]));
        double straight = max(1 - max(abs(q[0]), abs(q[10])) / 12, 0.);
        double apart = clamp((gap - 53) / 20, 0., 1.) * straight;
        for(uint32_t i : {0u, 10u})
        {
            double m = i ? -1 : 1;
            double yaw = clamp(m * q[i], -19., 27.);
            double roll = clamp(m * q[i + 1], -22., 22.);
            double pitch = clamp(m * q[i + 2], -82., 65.);
            double knee = clamp(m * q[i + 3], -55., 70.);
            double ankle = clamp(m * q[i + 4], -18., 67.);
            double clearance = clamp(yaw / 15, 0., 1.) * split;
            roll = min(max(roll, -13 - 9 * max(tuck, apart)), 14 - 0.24 * (pitch - 20) + 8 * clearance);
            double toes = 1.6 * max(roll + 13, 0.) + split * 30 + apart * 8;
            double shell = min(max(0.65 * roll - 9, 0.17 * pitch - 7), 0.);
            yaw = clamp(yaw, max(shell - tuck * 4 * clamp(-pitch / 20, 0., 1.), -toes - tuck * 15),
                        min(toes, 18 + 9 * split));
            knee = min({knee, 64.5 + 0.66 * ankle, 70 + min(pitch + 35, 0.) * 0.45,
                        70 - max(pitch + 15, 0.) * 0.24 + max(ankle - 7, 0.) * 0.3});
            q[i] = m * yaw;
            q[i + 1] = m * roll;
            q[i + 2] = m * pitch;
            q[i + 3] = m * knee;
            q[i + 4] = m * ankle;
        }
    }

    bool transition(const double *target, const robot_joint *j, uint16_t mask, double *q)
    {
        for(uint32_t i = 0; i < robot_axes; i++)
        {
            if(!std::isfinite(target[i]))
            {
                return false;
            }
            q[i] = degrees(target[i]);
        }
        legs(q);
        // 被动嘴按实际开度计算，主动嘴同时保留当前开度的间隙。
        double opening = max(j[9].position, 0.);
        if(!(mask & mouth))
        {
            q[9] = degrees(opening);
        }
        q[6] = degrees(min(target[6], radians(90) - opening));
        constexpr double range[][2] = {{-65, 48}, {-45, 90}, {-145, 145}, {-9, 13}, {0, 21}};
        for(uint32_t i = 0; i < 5; ++i)
        {
            q[5 + i] = clamp(q[5 + i], range[i][0], range[i][1]);
        }
        q[6] = min(q[6], 90 - q[9]);
        double lower = q[6] - 105;
        for(uint32_t i : {0u, 10u})
        {
            double m = i ? -1 : 1;
            double clear = clamp(m * q[i + 4] - 35, 0., 25.) * 2;
            double room = clamp((35 - q[6] - q[9]) * 3, 0., clear);
            lower = max(lower, m * q[i + 3] - m * q[i + 2] - 142 - room);
        }
        q[5] = max(min(q[5], q[6] + 20), lower);
        if(abs(q[7]) > 10)
        {
            q[8] = clamp(q[8], -3., 3.);
        }
        for(uint32_t i = 0; i < robot_axes; i++)
        {
            q[i] = radians(q[i]);
        }
        // 保留先转弧度再判界的舍入顺序，尤其是 3° 侧摆边界。
        // 偏航和侧摆跨区时先经过两区交集。读回目标和实测位置都须通过。
        auto beyond = [&](uint32_t i, double limit)
        { return degrees(max(abs(j[i].position), abs(j[i].target))) > limit; };
        if(degrees(abs(q[7])) > 10 && beyond(8, 3.1))
        {
            q[7] = clamp(j[7].target, -radians(10), radians(10));
            q[8] = 0;
        }
        else if(degrees(abs(q[8])) > 3 && beyond(7, 10.1))
        {
            q[8] = 0;
        }
        return servo::in_range(q);
    }

    bool supported(const robot_sample &s, const robot_sample &previous)
    {
        const auto &j = s.joints;
        auto g = s.imu.gravity, w = s.imu.gyro;
        double pitch = degrees(std::asin(clamp(g[0], -1., 1.)));
        double nod = degrees(j[6].position);
        if(pitch - degrees(j[5].position) < 57.5 || nod < 14 || nod > 60 || g[2] >= -0.60 ||
           degrees(j[3].position) - degrees(j[13].position) <= 110 ||
           w[0] * w[0] + w[1] * w[1] + w[2] * w[2] >= 0.15 * 0.15)
        {
            return false;
        }
        // 原卸颈判据读取上一有效拍速度。对外始终发布本拍速度。
        const auto &v = previous.finish_ns && s.finish_ns - previous.finish_ns <= 100000000 ? previous : s;
        for(uint32_t i = 5; i < 9; i++)
        {
            if(abs(v.joints[i].velocity) >= 0.15)
            {
                return false;
            }
        }
        return true;
    }
} // namespace

struct robot_session
{
    bus::port link;
    robot_status state{};
    servo::drive motors{link, state};
    imu::attitude filter;
    robot_sample current{};
    uint64_t due = 0;
    uint32_t low = 0;
    bool pending = false, armed = false, gained = false;
    bool sample(robot_sample &s)
    {
        direct::imu_sample raw;
        if(!motors.sample(s) || !link.snapshot(raw))
        {
            return false;
        }
        s.finish_ns = bus::now();
        s.request = link.sequence;
        return filter.accept(raw, s.imu);
    }
    bool authorize()
    {
        if(due || !motors.compatible || !link.enable_motion())
        {
            return false;
        }
        state.motion = 1;
#ifdef __aarch64__
        sched_param priority{10};
        if(sched_setscheduler(0, SCHED_RR, &priority))
        {
            perror("control SCHED_RR");
        }
#endif
        return true;
    }
    int32_t failure()
    {
        pending = false;
        return link.blocked || state.uncertain ? robot_unknown : robot_error;
    }
    int32_t torque(uint16_t mask, const uint8_t *kp)
    {
        if(!state.motion || !pending || (mask & ~robot_all))
        {
            return robot_denied;
        }
        uint16_t removed = state.torque & ~mask, added = mask & ~state.torque;
        if((removed & neck) && (!current.head_low || bus::now() - current.start_ns > period))
        {
            return robot_denied;
        }
        if(added && (!current.ready || bus::now() - current.start_ns > period ||
                     !motors.capture_allowed(current, added)))
        {
            return robot_denied;
        }
        if(removed && !motors.release(removed))
        {
            return failure();
        }
        if(added)
        {
            robot_sample captured{};
            if(!motors.gain(added, kp) || !sample(captured) || !motors.capture_allowed(captured, added) ||
               bus::now() - captured.start_ns > 16000000 || !motors.arm(added, captured, current.tick))
            {
                return failure();
            }
            armed = true;
        }
        return robot_ok;
    }
    int32_t gain(const uint8_t *kp)
    {
        if(!state.motion || !pending || !state.torque)
        {
            return robot_denied;
        }
        if(!motors.gain(state.torque, kp))
        {
            return failure();
        }
        gained = true;
        return robot_ok;
    }
    int32_t submit(uint32_t tick, const double *target)
    {
        if(!state.motion)
        {
            return robot_denied;
        }
        if(!pending || tick != current.tick)
        {
            return robot_expired;
        }
        pending = false;
        if(!state.torque)
        {
            return robot_idle;
        }
        double q[robot_axes];
        if(!transition(target, current.joints, state.torque, q))
        {
            return robot_denied;
        }
        if(armed)
        {
            return robot_prefilled;
        }
        if(bus::now() - current.start_ns > 17000000)
        {
            return gained ? robot_deferred : robot_expired;
        }
        return motors.goals(state.torque, q, tick) ? robot_sent : failure();
    }
};

namespace robot
{
    extern "C"
    {
        /** 默认只读，核对 PDB、15 台舵机及初始卸力状态。只有对应板才选择六面标定。 */
        robot_session *robot_init(uint8_t six_face)
        {
            auto s = std::make_unique<robot_session>();
            uint32_t info[9];
            float config[7];
            if(!s->link.open_port() || !s->link.call(pdb_device, info, sizeof info) || info[0] != 1 ||
               info[1] != 1 || info[6] != PDB_MARK || info[7] != PDB_APP ||
               !s->link.call(pdb_config, config, sizeof config) || !(config[0] > 20 && config[0] < 24) ||
               !s->motors.inspect())
            {
                return nullptr;
            }
            s->filter.tick_us = config[0];
            s->filter.six_face = six_face;
            return s.release();
        }
        /** 首拍前显式申请运动权限，不写舵机。 */
        int32_t robot_authorize(robot_session *s)
        {
            return s->authorize() ? robot_ok : robot_denied;
        }
        /** 唯一周期入口，按绝对相位跳过错失的周期，不排队追发。 */
        int32_t robot_read(robot_session *s, robot_sample *out)
        {
            s->pending = s->armed = s->gained = false;
            // 只有连续成功的控制拍才能继承低位计数。
            uint32_t low = s->low;
            s->low = 0;
            *out = {};
            if(s->state.uncertain || s->link.blocked)
            {
                return robot_unknown;
            }
            if(s->due)
            {
                timespec at{time_t(s->due / 1000000000), long(s->due % 1000000000)};
                int rc;
                do
                {
                    rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &at, nullptr);
                } while(rc == EINTR);
                if(rc)
                {
                    return robot_error;
                }
            }
            uint64_t now = bus::now();
            if(!s->due)
            {
                s->due = now;
            }
            uint64_t skipped = (now - s->due) / period;
            s->due += (skipped + 1) * period;
            robot_sample next{};
            auto &old = s->current;
            next.tick = old.tick + 1;
            if(!s->sample(next) || !s->motors.feedback(next) || bus::now() - next.finish_ns > period ||
               next.finish_ns <= next.start_ns ||
               s->motors.received_us - uint32_t(next.start_ns / 1000) > 15000)
            {
                return s->failure();
            }
            if(old.finish_ns)
            {
                if(next.start_ns <= old.start_ns)
                {
                    return robot_error;
                }
                for(uint32_t i = 0; i < 2; i++)
                {
                    if(int32_t(next.imu.published_us[i] - old.imu.published_us[i]) <= 0)
                    {
                        return robot_error;
                    }
                }
                for(uint32_t i = 0; i < robot_axes; i++)
                {
                    if(abs(next.joints[i].position - old.joints[i].position) > pi)
                    {
                        return robot_error;
                    }
                }
            }
            if(next.finish_ns - next.start_ns > period)
            {
                old = next;
                return robot_late;
            }
            if(!s->filter.update(next.imu))
            {
                return robot_error;
            }
            next.ready = s->filter.samples >= 25;
            if(supported(next, old))
            {
                s->low = skipped ? 1 : low + 1;
            }
            next.head_low = s->low >= 15;
            *out = old = next;
            s->pending = true;
            return robot_ok;
        }
        /** 以关节位掩码指定上力集合，仅为新接管的轴写入 kp 和实测位置。 */
        int32_t robot_set_torque(robot_session *s, uint16_t mask, const uint8_t *kp)
        {
            return s->torque(mask, kp);
        }
        /** 同步修改已上力轴的临时增益并逐轴核对。 */
        int32_t robot_set_gain(robot_session *s, const uint8_t *kp)
        {
            return s->gain(kp);
        }
        /** 只消费当拍一次。首拍已预填，增益确认超窗时保持原目标。 */
        int32_t robot_write(robot_session *s, uint32_t tick, const double *radians)
        {
            return s->submit(tick, radians);
        }
        /** 查询最近已发位置、扭矩确认与通信计数，不产生总线事务。 */
        void robot_get_status(const robot_session *s, robot_status *out)
        {
            *out = s->state;
            auto &p = s->link;
            out->blocked = p.blocked;
            out->requests = p.requests;
            out->timeouts = p.timeouts;
            out->checksum_errors = p.checksum_errors;
            out->frame_errors = p.frame_errors;
            out->device_errors = p.device_errors;
            out->recoveries = p.recoveries;
        }
        /** 显式恢复零字节读超时，失败拍保持无效。 */
        int32_t robot_recover_read(robot_session *s)
        {
            return s->link.recover_read() ? robot_ok : robot_error;
        }
        /** 关闭并销毁会话。持力退出不卸力，已卸力时独立复核全部舵机。 */
        int32_t robot_shutdown(robot_session *s)
        {
            std::unique_ptr<robot_session> owner(s);
            if(s->link.blocked || s->state.uncertain)
            {
                return robot_unknown;
            }
            if(s->state.torque)
            {
                return robot_held;
            }
            uint8_t regs[71 * robot_axes];
            return s->link.inventory(servo::ids, regs) ? robot_ok : s->failure();
        }
    }
} // namespace robot
