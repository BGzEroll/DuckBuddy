#include "robot.h"
#include "servo.h"
#include "imu.h"
#include "../../protocol/packet.h"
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

    // 分轴时在组合边界内选取可发送的位置码。被动轴只参与判断。
    constexpr double step = 360. / 4096;
    double goal_degrees(double deg)
    {
        return (2048 - std::lround(2048 - deg / step)) * step;
    }
    double upper_code(double deg)
    {
        return std::floor(deg / step) * step;
    }

    bool fit(double &angle, bool driven, double lo, double hi, bool partial)
    {
        if(!driven)
        {
            return lo <= angle && angle <= hi;
        }
        if(partial)
        {
            lo = -upper_code(-lo);
            hi = upper_code(hi);
        }
        if(lo > hi)
        {
            return false;
        }
        angle = clamp(angle, lo, hi);
        return true;
    }

    // 左右腿先镜像到左腿坐标。分轴时先确定髋、膝、踝，再计算两脚间隙。
    bool legs(double *q, const double *target, uint16_t mask)
    {
        constexpr uint16_t both = 0x7c1f;
        constexpr uint16_t hip_yaw = 1, hip_roll = 2, hip_pitch = 4, knee_pitch = 8, ankle_pitch = 16;
        if(!(mask & both))
        {
            return true;
        }
        bool partial = (mask & both) != both;
        constexpr double range[][2] = {{-19, 27}, {-22, 22}, {-82, 65}, {-55, 70}, {-18, 67}};
        for(uint32_t i : {0u, 10u})
        {
            double m = i ? -1 : 1;
            uint16_t active = mask >> i;
            for(uint32_t k = 0; k < 5; k++)
            {
                if(active & (1u << k))
                {
                    double angle = m * clamp(m * q[i + k], range[k][0], range[k][1]);
                    q[i + k] = partial ? goal_degrees(angle) : angle;
                }
            }
            double pitch = m * q[i + 2], knee = m * q[i + 3], ankle = m * q[i + 4];
            double hi = min({64.5 + 0.66 * ankle, 70 + min(pitch + 35, 0.) * 0.45,
                             70 - max(pitch + 15, 0.) * 0.24 + max(ankle - 7, 0.) * 0.3});
            if(active & knee_pitch)
            {
                q[i + 3] = m * min(knee, partial ? upper_code(hi) : hi);
            }
            else if((active & (hip_pitch | ankle_pitch)) && knee > hi)
            {
                return false;
            }
        }
        // 双腿全部驱动时沿用原始请求计算双足间隙。
        auto pose = [&](uint32_t i) { return partial ? q[i] : degrees(target[i]); };
        double split = clamp(abs(pose(2) + pose(12)) - 55., 0., 35.) / 35;
        double tuck = clamp((min(pose(3), -pose(13)) - 30) / 30, 0., 1.);
        auto ankle_x = [](double hip, double knee)
        { return 42 * std::sin(radians(-58 - hip)) + 45 * std::sin(radians(knee - hip - 2)); };
        double gap = abs(ankle_x(pose(2), pose(3)) - ankle_x(-pose(12), -pose(13)));
        double straight = max(1 - max(abs(pose(0)), abs(pose(10))) / 12, 0.);
        double apart = clamp((gap - 53) / 20, 0., 1.) * straight;
        for(uint32_t i : {0u, 10u})
        {
            double m = i ? -1 : 1;
            uint16_t active = mask >> i;
            double yaw = m * q[i], roll = m * q[i + 1], pitch = m * q[i + 2];
            double clearance = clamp(yaw / 15, 0., 1.) * split;
            if(!fit(roll, active & hip_roll, -13 - 9 * max(tuck, apart),
                    14 - 0.24 * (pitch - 20) + 8 * clearance, partial))
            {
                return false;
            }
            double toes = 1.6 * max(roll + 13, 0.) + split * 30 + apart * 8;
            double shell = min(max(0.65 * roll - 9, 0.17 * pitch - 7), 0.);
            if(!fit(yaw, active & hip_yaw,
                    max(shell - tuck * 4 * clamp(-pitch / 20, 0., 1.), -toes - tuck * 15),
                    min(toes, 18 + 9 * split), partial))
            {
                return false;
            }
            q[i] = m * yaw;
            q[i + 1] = m * roll;
        }
        return true;
    }

    bool transition(const double *target, const robot_joint *j, uint16_t mask, double *q)
    {
        constexpr uint16_t nod = 1u << 6, pan = 1u << 7, tilt = 1u << 8;
        for(uint32_t i = 0; i < robot_axes; i++)
        {
            if(!std::isfinite(target[i]))
            {
                return false;
            }
            q[i] = degrees(mask & (1u << i) ? target[i] : j[i].position);
        }
        if(!legs(q, target, mask))
        {
            return false;
        }
        constexpr double range[][2] = {{-145, 145}, {-9, 13}, {0, 21}};
        for(uint32_t i = 7; i < 10; ++i)
        {
            if(mask & (1u << i))
            {
                q[i] = clamp(q[i], range[i - 7][0], range[i - 7][1]);
            }
        }
        // 嘴和点头只有一个可动时，由可动轴让出间隙。
        double opening = degrees(max(j[9].position, 0.));
        if(mask & nod)
        {
            double hi = 90 - max(opening, q[9]);
            double lo = mask & neck ? -45 : max(-45., q[5] - 20);
            if(!(mask & neck))
            {
                hi = min(hi, q[5] + 105);
            }
            if(!fit(q[6], true, lo, hi, !(mask & neck)))
            {
                return false;
            }
        }
        else if((mask & mouth) && !fit(q[9], true, 0, 90 - q[6], true))
        {
            return false;
        }
        // 被动颈部无法跟随点头或足部让位，按实际下发的位置码计算。
        double pitch = mask & neck ? q[6] : goal_degrees(q[6]);
        double bill = max(0., mask & neck ? q[9] : goal_degrees(q[9]));
        double lower = pitch - 105, upper = pitch + 20;
        for(uint32_t i : {0u, 10u})
        {
            double m = i ? -1 : 1;
            double clear = clamp(m * q[i + 4] - 35, 0., 25.) * 2;
            double room = clamp((35 - pitch - bill) * 3, 0., clear);
            lower = max(lower, m * q[i + 3] - m * q[i + 2] - 142 - room);
        }
        if(mask & neck)
        {
            lower = max(lower, -65.);
            upper = min(upper, 48.);
        }
        if(!fit(q[5], mask & neck, lower, upper, !(mask & nod)))
        {
            return false;
        }
        if((mask & pan) && !(mask & tilt))
        {
            q[7] = goal_degrees(q[7]);
        }
        if(abs(q[7]) > 10 && (mask & tilt))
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
        if((mask & pan) && degrees(abs(q[7])) > 10 &&
           (beyond(8, 3.1) || (!(mask & tilt) && degrees(abs(q[8])) > 3)))
        {
            double limit = radians(mask & tilt ? 10 : upper_code(10));
            q[7] = clamp(j[7].target, -limit, limit);
            if(mask & tilt)
            {
                q[8] = 0;
            }
        }
        else if((mask & tilt) && degrees(abs(q[8])) > 3 && beyond(7, 10.1))
        {
            q[8] = 0;
        }
        return servo::in_range(q, mask);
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
