#include "control.h"
#include <algorithm>

namespace
{
    using namespace policy;
    using motion::phase;
    constexpr uint8_t running[] = {8, 8, 8, 10, 8, 10, 8, 5, 5, 5, 8, 8, 8, 10, 8};
    // r16 的跌倒增益 50 / 200，四舍五入到舵机 Kp。低增益仍有力。
    constexpr uint8_t soft[] = {2, 2, 2, 3, 2, 3, 2, 1, 1, 1, 2, 2, 2, 3, 2};
    constexpr pose sit = {0, 0, -30 * rad, 60 * rad, 0, 0, 0, 0, 0, 0, 0, 0, 30 * rad, -60 * rad, 0};
    // 复用低放时的腿部支撑姿态，接管时颈与点头仍取原坐姿参考。
    constexpr pose brace_deg = {0, 7, -22, 66, 7, -4, 18, 0, 0, 0, 0, -7, 22, -66, -7};
    constexpr pose park_deg = {0, 7, -22, 66, 7, -54, 40, 0, 0, 0, 0, -7, 22, -66, -7};

    double distance(const pose &a, const pose &b)
    {
        double sum = 0;
        for(uint32_t i = 0; i < 5; i++)
        {
            sum += std::abs(a[i] - b[i]) + std::abs(a[i + 10] - b[i + 10]);
        }
        return sum / 10;
    }
    double magnitude(const twist &v)
    {
        return std::hypot(v[0], v[1], v[2]);
    }
    pose interpolate(const pose &a, const pose &b, double k)
    {
        pose result;
        for(uint32_t i = 0; i < robot_axes; i++)
        {
            result[i] = a[i] + k * (b[i] - a[i]);
        }
        return result;
    }

    pose pickup(const pose &start, double t)
    {
        pose end;
        for(uint32_t i = 0; i < robot_axes; i++)
        {
            end[i] = brace_deg[i] * rad;
        }
        auto q = interpolate(start, end, t);
        // 自然坐姿脚尖可能折在身后，先打开踝关节再收膝。
        for(uint32_t j : {3u, 13u})
        {
            double sign = j == 3 ? 1 : -1;
            if(sign * start[j + 1] < 0 && sign * (end[j] - start[j]) > 0)
            {
                q[j] = start[j] + (end[j] - start[j]) * t * t;
                q[j + 1] = start[j + 1] + (end[j + 1] - start[j + 1]) * t * (2 - t);
            }
        }
        return q;
    }
} // namespace

namespace motion
{
    using namespace policy;

    /** 单线程会话的动作状态，启动时没有待执行的运动。 */
    control::control(policy::model &networks) : model(networks) {}

    /** 当前由哪个阶段提供目标。 */
    const char *control::name() const
    {
        constexpr const char *names[] = {"off",   "pickup", "seated", "prepare",  "rising",
                                         "stand", "walk",   "settle", "approach", "fold",
                                         "land",  "park",   "parked", "paused",   "fallen"};
        if(state == phase::rising)
        {
            constexpr const char *stages[] = {"plant_left", "plant_right", "extend"};
            return stages[uint32_t(lift.stage)];
        }
        return names[uint32_t(state)];
    }

    void control::enter(phase next)
    {
        state = next;
        elapsed = stable = 0;
    }

    bool control::handle(const command &cmd, const robot_sample &s)
    {
        auto &q = sensed.position;
        bool upright = s.imu.gravity[2] < -.94;
        double seat = distance(q, sit), standing = distance(q, home);
        switch(cmd.what)
        {
            case request::none:
                return true;
            case request::take:
                // 不走原版倒地自动起立。沿用地面坐姿辨识，排除前伏压头。
                return state == phase::off && s.ready && sensed.volts > 6.6 &&
                       (seat < standing || q[5] < -80 * rad) && !(sensed.pitch > 40 && q[2] < -80 * rad) &&
                       !down;
            case request::stand:
                if(state != phase::seated || stable < 23)
                {
                    return false;
                }
                trim = 0;
                enter(phase::prepare);
                return true;
            case request::move:
                if((state != phase::stand || stable < 50) && state != phase::walk)
                {
                    return false;
                }
                velocity = cmd.velocity;
                move_start = s.start_ns;
                duration = cmd.seconds;
                enter(phase::walk);
                return true;
            case request::stop:
                if(state == phase::stand || state == phase::settle)
                {
                    return true;
                }
                if(state != phase::walk)
                {
                    return false;
                }
                duration = 0;
                return true;
            case request::sit:
                if(state != phase::stand || stable < 50)
                {
                    return false;
                }
                trim = -36 * rad;
                enter(phase::approach);
                return true;
            case request::rest:
                if(state != phase::seated || stable < 23 || !upright)
                {
                    return false;
                }
                enter(phase::park);
                return true;
            case request::release_supported:
                return state == phase::parked && s.head_low;
            case request::abort:
                if(state == phase::off || state == phase::fallen)
                {
                    return false;
                }
                target = q;
                enter(phase::paused);
                return true;
            case request::resume:
                if(state != phase::paused || !upright || std::min(seat, standing) >= .25)
                {
                    return false;
                }
                model.previous = {};
                from = q;
                blend = 40;
                twist = velocity = {};
                trim = seat < .25 ? -24 * rad : 0;
                recovering = seat < .25 ? 0 : 50;
                enter(seat < .25 ? phase::seated : phase::stand);
                return true;
        }
        return false;
    }

    // 站立与行走沿用 r16 的 300 ms 重力投影预测，坐姿保留实际倒地判据。
    bool control::fall(const robot_imu &imu)
    {
        auto g = imu.gravity, w = imu.gyro;
        double rate = w[1] * g[0] - w[0] * g[1];
        bool predict = state == phase::stand || state == phase::walk || state == phase::settle ||
                       state == phase::rising || state == phase::approach;
        falling = predict && g[2] > -.90 && rate > 0 && g[2] + .3 * rate > -.5 ? falling + 1 : 0;
        down = g[2] > -.5 ? down + 1 : 0;
        return falling >= 3 || down >= 10;
    }

    void control::plan(const robot_sample &s)
    {
        auto &q = sensed.position;
        auto &imu = s.imu;
        bool quiet = sensed.speed < .15;
        bool seated = distance(q, sit) < .25 && imu.gravity[2] < -.9 && quiet;
        bool standing = imu.gravity[2] < -.94 && quiet && distance(q, sit) >= .25;
        neck += .2 * (trim - neck);
        if(state == phase::pickup)
        {
            if(elapsed < 100)
            {
                target = pickup(from, ++elapsed / 100.);
                return;
            }
            // 折腿到位后按原接管条件保持 0.6 秒，再把支撑交给坐姿网络。
            stable = seated ? stable + 1 : 0;
            if(stable >= 30)
            {
                from = target;
                blend = 40;
                enter(phase::seated);
            }
            return;
        }
        if(state == phase::rising)
        {
            if(lift.step(sensed, imu, target))
            {
                from = target;
                blend = 40;
                recovering = 50;
                enter(phase::stand);
            }
            else if(lift.idle >= 50)
            {
                target = q;
                enter(phase::paused);
            }
            return;
        }
        if(state == phase::park)
        {
            double t = elapsed++ / 150.;
            pose end;
            for(uint32_t i = 0; i < robot_axes; i++)
            {
                end[i] = park_deg[i] * rad;
            }
            target = interpolate(from, end, t * t * (3 - 2 * t));
            if(elapsed > 150)
            {
                enter(phase::parked);
            }
            return;
        }
        if(state == phase::paused || state == phase::parked)
        {
            return;
        }

        if(state == phase::walk && (s.start_ns - move_start) * 1e-9 >= duration)
        {
            velocity = {};
            enter(phase::settle);
        }
        for(uint32_t j = 0; j < 3; j++)
        {
            twist[j] += .2 * (velocity[j] - twist[j]);
        }
        net which = net::stand;
        auto cmd = twist;
        if(state == phase::walk || state == phase::settle)
        {
            if(magnitude(twist) > .05)
            {
                which = net::walk;
                settle = 100;
            }
            else if(settle)
            {
                which = net::walk;
                --settle;
            }
            else if(state == phase::settle)
            {
                enter(phase::stand);
            }
        }
        if(state == phase::fold || state == phase::land || state == phase::seated || state == phase::prepare)
        {
            which = net::sit;
            cmd = {1, 0, 0};
        }
        double scale = which == net::stand && !recovering && imu.gravity[2] <= -.94 ? .6 : 1.;
        target = model.infer(which, imu, sensed, cmd, neck, scale);
        if(recovering)
        {
            recovering = imu.gravity[2] < -.94 ? recovering - 1 : 50;
        }
        if(blend)
        {
            target = interpolate(from, target, 1 - blend / 40.);
            --blend;
        }
        switch(state)
        {
            case phase::seated:
                stable = seated && sensed.pitch > -10 ? stable + 1 : 0;
                break;
            case phase::prepare:
                stable = seated && std::abs(q[5] / rad - 12) < 5 ? stable + 1 : 0;
                if(stable >= 25 && imu.gravity[2] < -.94)
                {
                    model.previous = {};
                    lift = {};
                    enter(phase::rising);
                }
                break;
            case phase::stand:
                stable = standing && !blend ? stable + 1 : 0;
                break;
            case phase::approach:
                stable = standing ? stable + 1 : 0;
                if(stable >= 28)
                {
                    enter(phase::fold);
                }
                break;
            case phase::fold:
                if(sensed.pitch <= -7 || q[3] - q[13] >= 20 * rad)
                {
                    trim = -65 * rad;
                    enter(phase::land);
                }
                break;
            case phase::land:
                if(sensed.pitch > -10 && q[3] - q[13] >= 120 * rad)
                {
                    trim = -24 * rad;
                    enter(phase::seated);
                }
                break;
            default:
                break;
        }
    }

    /** 消费当拍状态，按需接管或释放，否则在同拍提交一次目标。 */
    int32_t control::tick(robot_session *session, const robot_sample &s, const command &cmd)
    {
        sensed.update(s);
        if(fall(s.imu) && state != phase::off && state != phase::fallen)
        {
            enter(phase::fallen);
            int32_t rc = robot_set_gain(session, soft);
            if(rc != robot_ok)
            {
                return rc;
            }
        }
        accepted = handle(cmd, s);
        if(accepted && cmd.what == request::take)
        {
            // 深低头时实测颈角可低于普通目标下界；首个合法目标与预填可能相差数十度。
            // 仅这种坐姿沿用低增益接颈，腿部保持支撑。
            uint8_t kp[robot_axes];
            std::copy_n(running, robot_axes, kp);
            if(s.head_low && sensed.position[5] < -65 * rad)
            {
                kp[5] = soft[5];
            }
            int32_t rc = robot_set_torque(session, active, kp);
            if(rc != robot_ok)
            {
                return rc;
            }
            robot_status status;
            robot_get_status(session, &status);
            std::copy_n(status.sent, robot_axes, from.begin());
            neck_kp = kp[5];
            retracting = from[5] < -65 * rad;
            model.previous = {};
            neck = 0;
            trim = -36 * rad;
            enter(phase::pickup);
            return robot_prefilled;
        }
        if(accepted && cmd.what == request::release_supported)
        {
            int32_t rc = robot_set_torque(session, 0, nullptr);
            if(rc == robot_ok)
            {
                enter(phase::off);
            }
            return rc;
        }
        if(state == phase::off)
        {
            return robot_idle;
        }
        if(accepted && cmd.what == request::rest)
        {
            robot_status status;
            robot_get_status(session, &status);
            std::copy_n(status.sent, robot_axes, from.begin());
        }
        if(state == phase::fallen)
        {
            target = sensed.position;
        }
        else
        {
            plan(s);
        }
        if(state != phase::fallen && state != phase::paused && neck_kp != running[5])
        {
            // 原插值回到普通行程时恢复正常增益，避免低增益贯穿整个收腿过程。
            double k = state == phase::pickup
                           ? std::clamp((target[5] - from[5]) / (-65 * rad - from[5]), 0., 1.)
                           : 1.;
            uint8_t gain = soft[5] + std::lround((running[5] - soft[5]) * k);
            if(gain != neck_kp)
            {
                uint8_t kp[robot_axes];
                std::copy_n(running, robot_axes, kp);
                kp[5] = gain;
                int32_t rc = robot_set_gain(session, kp);
                if(rc != robot_ok)
                {
                    return rc;
                }
                neck_kp = gain;
            }
        }
        // 下垂的颈部从实际预填位置回收，中断时也不能突然跳到网络的 −90° 下界。
        double neck_target = target[5];
        limit(target);
        if(state != phase::pickup && state != phase::paused && state != phase::fallen)
        {
            retracting = false;
        }
        if(retracting)
        {
            target[5] = std::min(neck_target, target[5]);
            return robot_pickup(session, s.tick, target.data());
        }
        return robot_write(session, s.tick, target.data());
    }
} // namespace motion
