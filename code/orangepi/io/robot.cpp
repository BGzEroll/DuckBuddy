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

    // 组合边界向内取可发送的码，单轴行程仍按原方式取最近码。
    constexpr double step = 360. / 4096;
    double goal_degrees(double deg)
    {
        return (2048 - std::lround(2048 - deg / step)) * step;
    }
    double upper_code(double deg)
    {
        return std::floor(deg / step) * step;
    }

    struct interval
    {
        double lo, hi;

        bool fit(double &angle) const
        {
            double first = -upper_code(-lo), last = upper_code(hi);
            if(first > last)
            {
                return false;
            }
            angle = clamp(angle, first, last);
            return true;
        }

        // 被动轴不动，只拒绝相邻轴引入或加剧的干涉。
        bool worsens(double fixed, interval before) const
        {
            return (fixed < lo && lo > before.lo) || (fixed > hi && hi < before.hi);
        }
    };

    double knee_max(double pitch, double ankle)
    {
        return min({64.5 + 0.66 * ankle, 70 + min(pitch + 35, 0.) * 0.45,
                    70 - max(pitch + 15, 0.) * 0.24 + max(ankle - 7, 0.) * 0.3});
    }

    // 双足间隙取决于两腿的前后分离、收膝程度及踝部距离。
    struct feet
    {
        double split, tuck, apart;

        explicit feet(const double *q)
        {
            split = clamp(abs(q[2] + q[12]) - 55., 0., 35.) / 35;
            tuck = clamp((min(q[3], -q[13]) - 30) / 30, 0., 1.);
            auto ankle_x = [](double hip, double knee)
            { return 42 * std::sin(radians(-58 - hip)) + 45 * std::sin(radians(knee - hip - 2)); };
            double gap = abs(ankle_x(q[2], q[3]) - ankle_x(-q[12], -q[13]));
            double straight = max(1 - max(abs(q[0]), abs(q[10])) / 12, 0.);
            apart = clamp((gap - 53) / 20, 0., 1.) * straight;
        }

        interval roll(double yaw, double pitch) const
        {
            double clearance = clamp(yaw / 15, 0., 1.) * split;
            return {-13 - 9 * max(tuck, apart), 14 - 0.24 * (pitch - 20) + 8 * clearance};
        }

        interval yaw(double roll, double pitch) const
        {
            double toes = 1.6 * max(roll + 13, 0.) + split * 30 + apart * 8;
            double shell = min(max(0.65 * roll - 9, 0.17 * pitch - 7), 0.);
            return {max(shell - tuck * 4 * clamp(-pitch / 20, 0., 1.), -toes - tuck * 15),
                    min(toes, 18 + 9 * split)};
        }
    };

    bool legs(double *q, const double *measured, uint16_t mask)
    {
        constexpr uint16_t both = 0x7c1f;
        constexpr uint16_t hip_yaw = 1, hip_roll = 2, knee_pitch = 8;
        if(!(mask & both))
        {
            return true;
        }
        bool full = (mask & both) == both;
        // 双腿全驱动沿用请求姿态生成连续目标，分轴时以实测姿态为干涉基准。
        feet initial(full ? q : measured);
        constexpr double range[][2] = {{-19, 27}, {-22, 22}, {-82, 65}, {-55, 70}, {-18, 67}};
        for(uint32_t i : {0u, 10u})
        {
            double m = i ? -1 : 1;
            uint16_t active = mask >> i;
            for(uint32_t k = 0; k < 5; k++)
            {
                if(active & (1u << k))
                {
                    q[i + k] = m * clamp(m * q[i + k], range[k][0], range[k][1]);
                }
            }
            if(full)
            {
                double pitch = m * q[i + 2];
                auto roll = initial.roll(m * q[i], pitch);
                q[i + 1] = m * clamp(m * q[i + 1], roll.lo, roll.hi);
                auto yaw = initial.yaw(m * q[i + 1], pitch);
                q[i] = m * clamp(m * q[i], yaw.lo, yaw.hi);
                q[i + 3] = m * min(m * q[i + 3], knee_max(pitch, m * q[i + 4]));
            }
            for(uint32_t k = i; k < i + 5; ++k)
            {
                q[k] = goal_degrees(q[k]);
            }
            double hi = knee_max(m * q[i + 2], m * q[i + 4]);
            if(active & knee_pitch)
            {
                q[i + 3] = m * min(m * q[i + 3], upper_code(hi));
            }
            else if(m * q[i + 3] > hi && hi < knee_max(m * measured[i + 2], m * measured[i + 4]))
            {
                return false;
            }
        }
        // 用髋、膝的最终位置码计算双足间隙，再决定侧摆和偏航。
        feet final_pose(q);
        for(uint32_t i : {0u, 10u})
        {
            double m = i ? -1 : 1;
            uint16_t active = mask >> i;
            double yaw = m * q[i], roll = m * q[i + 1], pitch = m * q[i + 2];
            double old_pitch = m * measured[i + 2];
            auto lateral = final_pose.roll(yaw, pitch);
            if(active & hip_roll ? !lateral.fit(roll)
                                 : lateral.worsens(roll, initial.roll(m * measured[i], old_pitch)))
            {
                return false;
            }
            auto turn = final_pose.yaw(roll, pitch);
            if(active & hip_yaw ? !turn.fit(yaw)
                                : turn.worsens(yaw, initial.yaw(m * measured[i + 1], old_pitch)))
            {
                return false;
            }
            q[i] = m * yaw;
            q[i + 1] = m * roll;
        }
        return true;
    }

    double foot_limit(const double *q, uint32_t i)
    {
        double m = i ? -1 : 1;
        double clear = clamp(m * q[i + 4] - 35, 0., 25.) * 2;
        double room = clamp((35 - q[6] - max(q[9], 0.)) * 3, 0., clear);
        return m * (q[i + 3] - q[i + 2]) - 142 - room;
    }
} // namespace

namespace servo
{
    /** 以当拍实测姿态计算可发目标，供正式提交和只读推理共用，不访问总线。 */
    bool transition(const double *target, const robot_joint *j, uint16_t mask, double *q,
                    const double *previous)
    {
        double measured[robot_axes];
        constexpr uint16_t nod = 1u << 6, pan = 1u << 7, tilt = 1u << 8;
        for(uint32_t i = 0; i < robot_axes; i++)
        {
            if(!std::isfinite(target[i]))
            {
                return false;
            }
            measured[i] = goal_degrees(degrees(j[i].position));
            q[i] = mask & (1u << i) ? degrees(target[i]) : measured[i];
        }
        if(!legs(q, measured, mask))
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
        // 主动嘴同时为当前开度和目标开度留出间隙。
        if(mask & mouth)
        {
            q[9] = goal_degrees(q[9]);
            if(!(mask & nod) && !interval{0, 90 - q[6]}.fit(q[9]))
            {
                return false;
            }
        }
        if(mask & nod)
        {
            interval pitch{-45, 90 - max({0., measured[9], q[9]})};
            if(!(mask & neck))
            {
                pitch.lo = max(pitch.lo, q[5] - 20);
                pitch.hi = min(pitch.hi, q[5] + 105);
            }
            if(!pitch.fit(q[6]))
            {
                return false;
            }
            q[6] = goal_degrees(q[6]);
        }
        // 颈部被动时，分别比较左右足的间隙，不把原有冲突算到另一侧。
        if(mask & neck)
        {
            double lower = max({goal_degrees(-65), q[6] - 105, foot_limit(q, 0), foot_limit(q, 10)});
            // 接管起点可能已在正常颈部下界之外。只沿回收方向消除已有偏差，
            // 点头和左右足的间隙各自不得比实测和上拍目标更差。
            if(previous && measured[5] < lower)
            {
                double last[robot_axes];
                for(uint32_t i = 0; i < robot_axes; ++i)
                {
                    last[i] = mask & (1u << i) ? goal_degrees(degrees(previous[i])) : measured[i];
                }
                double start = max(last[5], measured[5]);
                if(start < lower)
                {
                    auto inward = [&](double limit, double old_limit, double measured_limit)
                    {
                        double violation = max(0., min(old_limit - last[5], measured_limit - measured[5]));
                        return limit - violation;
                    };
                    lower = max(start, inward(q[6] - 105, last[6] - 105, measured[6] - 105));
                    for(uint32_t i : {0u, 10u})
                    {
                        lower = max(lower,
                                    inward(foot_limit(q, i), foot_limit(last, i), foot_limit(measured, i)));
                    }
                }
            }
            if(!interval{lower, min(goal_degrees(48), q[6] + 20)}.fit(q[5]))
            {
                return false;
            }
        }
        else
        {
            for(uint32_t i : {0u, 10u})
            {
                double limit = foot_limit(q, i);
                if(q[5] < limit && limit > foot_limit(measured, i))
                {
                    return false;
                }
            }
        }
        auto beyond = [&](uint32_t i, double limit)
        { return max(abs(measured[i]), degrees(abs(j[i].target))) > limit; };
        // 先按请求选区。中心区允许大侧摆，偏航不能因舍入跨过 10°。
        if(abs(q[7]) > 10 && (mask & tilt))
        {
            q[8] = clamp(q[8], -3., 3.);
        }
        if((mask & pan) && abs(q[7]) <= 10 && (abs(goal_degrees(q[8])) > 3 || beyond(8, 3.1)))
        {
            q[7] = clamp(q[7], -upper_code(10), upper_code(10));
        }
        for(uint32_t i = 0; i < robot_axes; i++)
        {
            q[i] = radians(q[i]);
        }
        // 保留先转弧度再判界的舍入顺序，尤其是 3° 侧摆边界。
        // 偏航和侧摆跨区时先经过两区交集。读回目标和实测位置都须通过。
        if((mask & pan) && degrees(abs(q[7])) > 10 &&
           (beyond(8, 3.1) || (!(mask & tilt) && degrees(abs(q[8])) > 3)))
        {
            double limit = radians(upper_code(10));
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
} // namespace servo

namespace
{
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
        bool lift = mask == neck && !state.torque && kp[5] == 3;
        if(added && (!current.ready || bus::now() - current.start_ns > period ||
                     !motors.capture_allowed(current, added, lift)))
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
            if(!motors.gain(added, kp) || !sample(captured) || !motors.capture_allowed(captured, added, lift))
            {
                return failure();
            }
            double angle = captured.joints[5].position;
            if(lift && angle < servo::neck_minimum())
            {
                // 只向内回到标定终点，用复采位置作单向收颈的比较基准。
                double prior[robot_axes]{}, requested[robot_axes]{}, q[robot_axes]{};
                prior[5] = angle;
                requested[5] = servo::neck_minimum();
                if(!servo::transition(requested, captured.joints, neck, q, prior))
                {
                    return failure();
                }
                angle = q[5];
            }
            if(bus::now() - captured.start_ns > 16000000 || !motors.arm(added, captured, current.tick, angle))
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
    int32_t submit(uint32_t tick, const double *target, uint16_t mask, bool pickup = false,
                   bool adjust = false)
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
        if(!mask)
        {
            return robot_idle;
        }
        double q[robot_axes];
        // 单独抬颈时复用接管的单向回收约束，避免切换普通目标时跳至 −65°。
        if(adjust && mask == neck && state.sent[5] < radians(-65))
        {
            pickup = true;
        }
        if(!servo::transition(target, current.joints, mask, q, pickup ? state.sent : nullptr))
        {
            return robot_denied;
        }
        // 临时调轴不得被组合投影改成反向或幅度更大的指令。按实际可发位置码比较。
        if(adjust)
        {
            for(uint32_t j = 0; j < robot_axes; j++)
            {
                if(mask & (1u << j))
                {
                    double from = goal_degrees(degrees(state.sent[j]));
                    double to = goal_degrees(degrees(target[j]));
                    double sent = goal_degrees(degrees(q[j]));
                    if(sent < min(from, to) || sent > max(from, to))
                    {
                        return robot_denied;
                    }
                }
            }
        }
        if(armed)
        {
            return robot_prefilled;
        }
        if(bus::now() - current.start_ns > 17000000)
        {
            return gained ? robot_deferred : robot_expired;
        }
        return motors.goals(mask, q, tick) ? robot_sent : failure();
    }
};

namespace robot
{
    extern "C"
    {
        /** 默认只读，核对 PDB、15 台舵机及初始卸力状态。 */
        robot_session *robot_init(void)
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
            return s->submit(tick, radians, s->state.torque);
        }
        /** 仅向选中的已上力轴提交普通目标，未选轴按实测姿态参与组合判定。 */
        int32_t robot_adjust(robot_session *s, uint32_t tick, uint16_t mask, const double *radians)
        {
            if(mask & ~s->state.torque)
            {
                return robot_denied;
            }
            return s->submit(tick, radians, mask, false, true);
        }
        /** 接管时从已确认的预填位置单向收颈，仍走当拍提交和实测行程检查。 */
        int32_t robot_pickup(robot_session *s, uint32_t tick, const double *radians)
        {
            return s->submit(tick, radians, s->state.torque, true);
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
        /** 显式恢复提交前遇忙或零字节超时的读取，失败拍保持无效。 */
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
