#include "policy.h"
#include "client.h"
#include "bus.h"
#include "servo.h"
#include "../code/orangepi/motion/policy.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <csignal>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace
{
    constexpr uint8_t running[] = {8, 8, 8, 10, 8, 10, 8, 5, 5, 5, 8, 8, 8, 10, 8};
    constexpr uint8_t soft[] = {2, 2, 2, 3, 2, 3, 2, 1, 1, 1, 2, 2, 2, 3, 2};
    constexpr pose sit = {0, 0, -30 * degree, 60 * degree,  0, 0, 0, 0, 0, 0,
                          0, 0, 30 * degree,  -60 * degree, 0};
    volatile sig_atomic_t interrupted = 0;

    double distance(const robot_sample &s, const pose &ref)
    {
        double sum = 0;
        for(uint32_t i = 0; i < robot_axes; i++)
        {
            if(i < 5 || i >= 10)
            {
                sum += std::abs(s.joints[i].position - ref[i]);
            }
        }
        return sum / 10;
    }

    struct worker
    {
        int32_t fd = -1;
        char id[17] = "-";
        void clear()
        {
            if(fd >= 0)
            {
                close(fd);
            }
            *this = {};
        }
        /** 同拍请求候选目标，超过剩余提交窗口即由常驻程序接回。 */
        bool exchange(const robot_sample &sample, const pose &last, bool first, result &y)
        {
            observation x{sample, {}, first};
            std::copy(last.begin(), last.end(), x.last);
            if(send(fd, &x, sizeof x, MSG_NOSIGNAL | MSG_DONTWAIT) != sizeof x)
            {
                return false;
            }
            int64_t ns = int64_t(sample.start_ns + 17000000) - int64_t(bus::now());
            if(ns <= 0)
            {
                return false;
            }
            timespec budget{0, ns};
            pollfd p{fd, POLLIN, 0};
            return ppoll(&p, 1, &budget, nullptr) > 0 &&
                   recv(fd, &y, sizeof y, MSG_DONTWAIT | MSG_TRUNC) == sizeof y;
        }
    };

    struct request
    {
        char text[256]{};
        sockaddr_un from{};
        socklen_t size = 0;
        worker current, next;

        bool read(int32_t fd)
        {
            iovec data{text, sizeof text - 1};
            alignas(cmsghdr) uint8_t ancillary[CMSG_SPACE(2 * sizeof(int32_t))]{};
            msghdr msg{&from, sizeof from, &data, 1, ancillary, sizeof ancillary, 0};
            if(recvmsg(fd, &msg, MSG_DONTWAIT | MSG_CMSG_CLOEXEC) <= 0)
            {
                return false;
            }
            size = msg.msg_namelen;
            auto h = CMSG_FIRSTHDR(&msg);
            if(h && h->cmsg_type == SCM_RIGHTS)
            {
                auto fds = reinterpret_cast<int32_t *>(CMSG_DATA(h));
                current.fd = fds[0];
                if(h->cmsg_len == CMSG_LEN(2 * sizeof(int32_t)))
                {
                    next.fd = fds[1];
                }
            }
            if(msg.msg_flags & MSG_TRUNC)
            {
                text[0] = 0;
            }
            return true;
        }
        ~request()
        {
            current.clear();
            next.clear();
        }
    };

    enum class owner
    {
        idle,
        up,
        test,
        down,
        seated,
        paused,
        fallen,
        fault
    };
    constexpr const char *names[] = {"idle", "up", "test", "down", "seated", "paused", "fallen", "fault"};

    struct holder
    {
        transfer &net;
        robot_session *session;
        owner mode = owner::idle, prior = owner::idle;
        worker current{}, next{}, previous{};
        uint32_t steady = 0, falling = 0, down = 0, completed = 0;
        int32_t error = 0;
        bool first = false, quit = false, failed = false, manual = false, retract = false;
        robot_status state{};
        pose last{}, reference{};
        uint32_t still = 0;
        double start_neck = 0;
        bool folded = false, holding = false, settling = false;
        bool read_fault = false;
        double held_neck = 0;
        uint8_t pickup_gain = 10;
        double high_nod = 0;
        uint8_t gain[robot_axes]{};

        void change(owner value)
        {
            mode = value;
            steady = still = 0;
            first = true;
        }
        void cancel()
        {
            next.clear();
            failed = true;
        }
        void pause()
        {
            prior = mode;
            change(owner::paused);
        }
        /** 只接受显式任务，控制端断开不会退出或解除关节扭矩。 */
        bool command(request &cmd, const robot_sample &s, int32_t &rc)
        {
            auto what = cmd.text;
            if(!strcmp(what, "status") || !strcmp(what, "joints"))
            {
                return true;
            }
            if(!strcmp(what, "quit") && !state.torque && !state.uncertain && !state.blocked)
            {
                quit = true;
                return true;
            }
            if(!strcmp(what, "person-supports-whole-robot") && state.torque == active && !state.blocked &&
               !state.uncertain)
            {
                quit = manual = true;
                return true;
            }
            if(!strcmp(what, "recover"))
            {
                if(error == robot_unknown && read_fault && state.blocked && !state.uncertain)
                {
                    if(robot_recover_read(session) != robot_ok)
                    {
                        return false;
                    }
                }
                else if(error != robot_late && error != robot_expired && error != robot_denied)
                {
                    return false;
                }
                // 丢弃故障拍，恢复采样不追发，也不改变扭矩。
                error = 0;
                prior = state.torque == active ? owner::down : owner::idle;
                change(holding ? owner::fallen : (state.torque ? owner::paused : owner::idle));
                return true;
            }
            if(error || !s.ready)
            {
                return false;
            }
            // 现场看图选轴，只改变所选目标的输入。沿用同一拍的普通机械投影和已发历史。
            if(!strncmp(what, "adjust ", 7) &&
               (mode == owner::paused || mode == owner::fallen || mode == owner::seated))
            {
                pose target;
                std::copy_n(state.sent, robot_axes, target.begin());
                uint16_t mask = 0;
                auto item = what + 7;
                do
                {
                    uint32_t id;
                    double delta;
                    int32_t n;
                    if(sscanf(item, "%u%lf%n", &id, &delta, &n) != 2)
                    {
                        return false;
                    }
                    auto j = std::find(servo::ids, servo::ids + robot_axes, id) - servo::ids;
                    if(j == robot_axes)
                    {
                        return false;
                    }
                    mask |= 1u << j;
                    target[j] += delta * degree;
                    item += n;
                } while(*item);
                rc = robot_adjust(session, s.tick, mask, target.data());
                if(rc == robot_sent && mode == owner::seated)
                {
                    pause();
                }
                if(rc < 0 && rc != robot_denied)
                {
                    error = rc;
                }
                return rc == robot_sent;
            }
            if(!strcmp(what, "release-supported") && mode == owner::seated && s.head_low)
            {
                error = robot_set_torque(session, 0, nullptr);
                if(!error)
                {
                    change(owner::idle);
                }
                return !error;
            }
            if(!strcmp(what, "pause") && (mode == owner::up || mode == owner::test || mode == owner::down))
            {
                pause();
                return true;
            }
            if(!strcmp(what, "resume") && mode == owner::paused && prior != owner::idle)
            {
                change(prior);
                return true;
            }
            if(!strcmp(what, "sit") && state.torque == active)
            {
                // 停试后只接受明确请求的坐稳交接，保留已确认的预填与增益。
                if(holding)
                {
                    if(s.imu.gravity[2] > -.5)
                    {
                        return false;
                    }
                    held_neck = state.sent[5];
                    high_nod = 0;
                    retract = held_neck < -65 * degree;
                    holding = false;
                    settling = true;
                }
                cancel();
                change(owner::down);
                return true;
            }
            bool prepared = mode == owner::paused && prior == owner::idle;
            bool hold = (!strcmp(what, "hold") || !strncmp(what, "hold ", 5)) &&
                        (mode == owner::idle || (prepared && state.torque != active));
            if(!strcmp(what, "relax") && (prepared || mode == owner::fallen) && !(state.torque & (1u << 5)))
            {
                error = robot_set_torque(session, 0, nullptr);
                if(!error)
                {
                    change(owner::idle);
                }
                return !error;
            }
            if(hold ||
               (!strncmp(what, "job ", 4) && (mode == owner::idle || mode == owner::seated || prepared)))
            {
                if(!hold && (cmd.current.fd < 0 || sscanf(what + 4, "%16s%16s", cmd.current.id,
                                                          cmd.next.id) != (cmd.next.fd < 0 ? 1 : 2)))
                {
                    return false;
                }
                if(mode == owner::idle || (prepared && state.torque != active))
                {
                    uint16_t capture = active;
                    if(hold && what[4])
                    {
                        capture = state.torque;
                        auto item = what + 5;
                        do
                        {
                            uint32_t id;
                            int32_t n;
                            if(sscanf(item, "%u%n", &id, &n) != 1)
                            {
                                return false;
                            }
                            auto j = std::find(servo::ids, servo::ids + robot_axes, id) - servo::ids;
                            if(j == robot_axes || !(active & (1u << j)))
                            {
                                return false;
                            }
                            capture |= 1u << j;
                            item += n;
                        } while(*item);
                    }
                    if(capture != active && (capture & (1u << 5)) && capture != (1u << 5))
                    {
                        return false;
                    }
                    double volts = 0;
                    for(auto &j : s.joints)
                    {
                        volts += j.volts;
                    }
                    if(volts / robot_axes <= 6.6 || down ||
                       (distance(s, sit) >= distance(s, policy::home) &&
                        s.joints[5].position >= -80 * degree) ||
                       (s.imu.gravity[0] > std::sin(40 * degree) && s.joints[2].position < -80 * degree))
                    {
                        return false;
                    }
                    // 膝已超过普通行程时，预填后的首个合法目标会跨过约 18°。
                    // 深折腿接管时降低初始增益，随实测收颈恢复支撑增益。
                    settling = holding = false;
                    auto previous_gain = std::array<uint8_t, robot_axes>{};
                    std::copy_n(gain, robot_axes, previous_gain.begin());
                    std::copy_n(running, robot_axes, gain);
                    bool deep = s.joints[5].position < -65 * degree;
                    folded = deep && !s.head_low &&
                             (s.joints[3].position > 70 * degree || s.joints[13].position < -70 * degree);
                    pickup_gain = folded ? 9 : (deep && s.head_low ? soft[5] : 10);
                    gain[5] = pickup_gain;
                    gain[3] = gain[13] = folded ? 9 : 10;
                    gain[7] = gain[8] = folded ? 4 : 5;
                    // 被动仰头超过点头与嘴的合法组合区时，先用已有低增益接住实测位置。
                    high_nod = s.joints[6].position + std::max(0., s.joints[9].position) > 90 * degree
                                   ? s.joints[6].position
                                   : 0.;
                    if(capture == (1u << 5))
                    {
                        gain[5] = soft[5];
                    }
                    if(high_nod)
                    {
                        std::copy_n(soft, robot_axes, gain);
                    }
                    // 已持力轴不会重复写增益。补齐接管后按原有过渡逻辑继续。
                    if(prepared)
                    {
                        for(uint32_t j = 0; j < robot_axes; ++j)
                        {
                            if(state.torque & (1u << j))
                            {
                                gain[j] = previous_gain[j];
                            }
                        }
                    }
                    // 分轴接住时不带动被动颈部。追加其余轴仍由底层复采、预填并回读。
                    error = robot_set_torque(session, capture, gain);
                    if(error)
                    {
                        return false;
                    }
                    robot_get_status(session, &state);
                    start_neck = state.sent[5];
                    pickup_gain = gain[5];
                    retract = start_neck < -65 * degree;
                    // 需要现场微调时仅接住当前位置，不启动模型。普通 job 仍直接起立。
                    if(hold)
                    {
                        if(!prepared)
                        {
                            pause();
                        }
                        rc = robot_prefilled;
                        return true;
                    }
                }
                previous.clear();
                std::swap(previous, current);
                std::swap(current, cmd.current);
                std::swap(next, cmd.next);
                completed = 0;
                failed = false;
                change(owner::up);
                return true;
            }
            return false;
        }

        /** 沿用重力预测停试，持力等待显式收尾，下一轮任务不自动开始。 */
        void observe(const robot_sample &s)
        {
            auto g = s.imu.gravity, w = s.imu.gyro;
            double rate = w[1] * g[0] - w[0] * g[1];
            falling = g[2] > -.90 && rate > 0 && g[2] + .3 * rate > -.5 ? falling + 1 : 0;
            down = g[2] > -.5 ? down + 1 : 0;
            if(state.torque && mode != owner::fallen && mode != owner::fault && (falling >= 3 || down >= 10))
            {
                cancel();
                change(owner::fallen);
                error = robot_set_gain(session, soft);
                if(!error)
                {
                    holding = true;
                    settling = false;
                    std::copy_n(soft, robot_axes, gain);
                }
            }
        }

        /** 只按任务归属交接，未达标的低放继续用坐姿目标闭环。 */
        int32_t run(const robot_sample &s)
        {
            if(mode == owner::idle || mode == owner::paused || mode == owner::fallen)
            {
                return robot_idle;
            }
            std::copy_n(state.sent, robot_axes, last.begin());
            if(state.sent_tick == s.tick)
            {
                return robot_prefilled;
            }
            auto g = s.imu.gravity, w = s.imu.gyro;
            if(mode == owner::up)
            {
                bool standing = g[2] < -.94 && std::hypot(w[0], w[1], w[2]) < .15 &&
                                distance(s, sit) >= .25 && distance(s, policy::home) < .25;
                steady = standing ? steady + 1 : 0;
                if(steady >= 50)
                {
                    change(owner::test);
                }
            }
            else if(mode == owner::down && s.head_low && distance(s, sit) < .25 && g[2] < -.9)
            {
                // 后靠时初始颈角可能已经很低，坐稳后不得把未走完的增益过渡带进下一轮。
                if(settling)
                {
                    if(memcmp(gain, running, sizeof gain))
                    {
                        int32_t rc = robot_set_gain(session, running);
                        if(rc != robot_ok)
                        {
                            return rc;
                        }
                        std::copy_n(running, robot_axes, gain);
                    }
                    settling = false;
                }
                if(!failed)
                {
                    ++completed;
                }
                if(next.fd >= 0)
                {
                    previous.clear();
                    std::swap(previous, current);
                    std::swap(current, next);
                    change(owner::up);
                }
                else
                {
                    change(owner::seated);
                }
                return robot_idle;
            }
            if(mode == owner::seated && s.head_low)
            {
                still = 0;
                return robot_idle;
            }
            // 起立看腿部，落座还需要收颈低头。与上次实际移动时的位置比较，保留慢速累积量。
            if((mode == owner::up && !steady) || mode == owner::down || mode == owner::seated)
            {
                bool moved = first;
                for(uint32_t j : {2u, 3u, 4u, 12u, 13u, 14u, 5u, 6u})
                {
                    if(mode == owner::up && (j == 5 || j == 6))
                    {
                        continue;
                    }
                    double position = s.joints[j].position;
                    if(first || std::lround(std::abs(position - reference[j]) * 4096 / (360 * degree)) > 1)
                    {
                        reference[j] = position;
                        moved = true;
                    }
                }
                still = moved ? 0 : still + 1;
                if(still >= 50)
                {
                    cancel();
                    pause();
                    return robot_idle;
                }
            }
            else
            {
                still = 0;
            }
            pose target = last;
            if(mode == owner::test)
            {
                result response{};
                if(!current.exchange(s, last, first, response))
                {
                    cancel();
                    current.clear();
                    std::swap(previous, current);
                    change(owner::down);
                    return robot_idle;
                }
                if(!first)
                {
                    std::copy_n(response.goal, robot_axes, target.begin());
                }
                first = false;
                if(response.done)
                {
                    change(owner::down);
                    return robot_idle;
                }
            }
            else
            {
                target = net.plan(s, last, mode == owner::up);
                first = false;
            }
            if(high_nod || settling)
            {
                // 后仰训练样本的收颈区间从 16.61° 到 −35°。按已发进度恢复增益，延期不推进。
                double k = settling ? (held_neck - last[5]) / (51.61 * degree)
                                    : (high_nod - s.joints[6].position) / (high_nod - 35 * degree);
                k = std::clamp(k, 0., 1.);
                uint8_t next_gain[robot_axes];
                for(uint32_t j = 0; j < robot_axes; ++j)
                {
                    next_gain[j] = soft[j] + std::lround((running[j] - soft[j]) * k);
                }
                if(k >= 1)
                {
                    high_nod = 0;
                    settling = false;
                }
                if(memcmp(gain, next_gain, sizeof gain))
                {
                    int32_t rc = robot_set_gain(session, next_gain);
                    if(rc != robot_ok)
                    {
                        return rc;
                    }
                    memcpy(gain, next_gain, sizeof gain);
                }
            }
            else if(gain[5] != 10)
            {
                double neck = folded ? s.joints[5].position : target[5];
                double f = std::clamp((neck - start_neck) / (-65 * degree - start_neck), 0., 1.);
                uint8_t kp = pickup_gain + std::lround((10 - pickup_gain) * f);
                if(gain[5] != kp)
                {
                    gain[5] = kp;
                    if(kp == 10)
                    {
                        gain[3] = gain[13] = 10;
                        gain[7] = gain[8] = 5;
                    }
                    int32_t rc = robot_set_gain(session, gain);
                    if(rc != robot_ok)
                    {
                        return rc;
                    }
                }
            }
            // 接管期间预填目标会先于实测越过 -65°，此时仍可能在脚部组合下界外。
            // 保留单向回收语义直到躯干侧的实际颈角也已跟上。
            if(retract && last[5] >= -65 * degree && s.joints[5].position >= -65 * degree)
            {
                retract = false;
            }
            return retract ? robot_pickup(session, s.tick, target.data())
                           : robot_write(session, s.tick, target.data());
        }
    };
} // namespace

#ifdef SIMULATED
#include "test/bus.h"
#endif

/** 一次打开总线，任务进程可在会话存活期间替换。 */
int main(int argc, char **argv)
{
    if(argc != 2 && argc != 3)
    {
        return 1;
    }
    transfer model(argv[1]);
    FILE *trace = argc == 3 ? fopen(argv[2], "wb") : nullptr;
    if(argc == 3 && !trace)
    {
        return 1;
    }
    int32_t server = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    sockaddr_un address{AF_UNIX, "holder.sock"};

#ifdef SIMULATED
    mock::reset();
#endif
    auto session = robot_init();
    if(!session || robot_authorize(session) != robot_ok)
    {
        return 3;
    }
    if(bind(server, reinterpret_cast<sockaddr *>(&address), sizeof address))
    {
        robot_shutdown(session);
        return 2;
    }
    signal(SIGHUP, SIG_IGN);
    for(auto sig : {SIGINT, SIGTERM})
    {
        signal(sig, [](int) { interrupted = 1; });
    }
    holder h{model, session};
    robot_sample s{};
    while(!h.quit)
    {
#ifdef SIMULATED
        if(!mock::begin())
        {
            break;
        }
#endif
        int32_t rc = robot_idle;
        bool fresh = false;
        if(!h.error)
        {
            robot_sample next{};
            h.error = robot_read(session, &next);
            // 只允许恢复周期采样。写增益后的回读失败仍按原故障处理。
            h.read_fault = h.error != 0;
            if(!h.error)
            {
                s = next;
                fresh = true;
                h.observe(s);
            }
        }
#ifndef SIMULATED
        else
        {
            pollfd wait{server, POLLIN, 0};
            ppoll(&wait, 1, nullptr, nullptr);
        }
#endif
        auto before = h.state.torque;
        request cmd;
        bool message = cmd.read(server);
        bool accepted = message && h.command(cmd, s, rc);
        if(interrupted)
        {
            interrupted = 0;
            if(h.mode == owner::idle)
            {
                h.quit = true;
            }
            else if(h.mode == owner::up || h.mode == owner::test || h.mode == owner::down)
            {
                h.pause();
            }
        }
        if(!h.error && !h.quit && rc == robot_idle)
        {
            rc = h.run(s);
            if(rc < 0)
            {
                h.error = rc;
            }
        }
        robot_get_status(session, &h.state);
        if(trace && fresh && (before || h.state.torque || h.error))
        {
            cycle_record row{s,        h.state,    bus::now(), h.error ? h.error : rc, uint32_t(h.mode),
                             h.steady, h.completed};
            fwrite(&row, sizeof row, 1, trace);
            fflush(trace);
        }
        if(h.error && !h.quit)
        {
            h.cancel();
            h.change(owner::fault);
        }
        auto name = names[uint32_t(h.mode)];
        if(message)
        {
            double peak = 0;
            uint8_t temp = 0;
            for(auto &joint : s.joints)
            {
                peak = std::max(peak, std::abs(joint.current_ma));
                temp = std::max(temp, joint.temperature);
            }
            char reply[1024];
            int32_t n = snprintf(reply, sizeof reply,
                                 "%s %s pid=%d tick=%u ready=%u low=%u mask=%04x uncertain=%04x "
                                 "error=%d failed=%u completed=%u id=%s old=%s neck=%.3f pitch=%.3f "
                                 "roll=%.2f knees=%.1f nod=%.1f peak_mA=%.1f temp=%u steady=%u blocked=%u",
                                 accepted ? "ok" : "denied", name, getpid(), s.tick, fresh && s.ready,
                                 fresh && s.head_low, h.state.torque, h.state.uncertain, h.error, h.failed,
                                 h.completed, h.current.id, h.previous.id, s.joints[5].position / degree,
                                 std::asin(std::clamp(s.imu.gravity[0], -1., 1.)) / degree,
                                 std::atan2(-s.imu.gravity[1], -s.imu.gravity[2]) / degree,
                                 (s.joints[3].position - s.joints[13].position) / degree,
                                 s.joints[6].position / degree, peak, temp, h.steady, h.state.blocked);
            if(!strcmp(cmd.text, "joints"))
            {
                for(uint32_t j = 0; j < robot_axes; ++j)
                {
                    n += snprintf(reply + n, sizeof reply - n, " %u=%.2f/%.2f", servo::ids[j],
                                  s.joints[j].position / degree, h.state.sent[j] / degree);
                }
            }
            sendto(server, reply, n, MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&cmd.from), cmd.size);
        }
#ifdef SIMULATED
        mock::end(name, h.current.id, rc, h.state, s);
#endif
    }
    if(trace)
    {
        fclose(trace);
    }
    int32_t closed = robot_shutdown(session);
    unlink(address.sun_path);
#ifdef SIMULATED
    constexpr auto handoff = "./manual-sim";
#else
    constexpr auto handoff = "./manual";
#endif
    if(h.manual && closed == robot_held)
    {
        execl(handoff, handoff, "person-supports-whole-robot", nullptr);
        return 4;
    }
    return closed;
}
