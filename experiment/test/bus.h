#pragma once
#include <time.h>
#include "robot.h"
#include "servo.h"
#include "../driver/allow.h"
#include <cassert>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdarg>
#include <vector>
#include <array>
#include <algorithm>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>
namespace mock
{
    using namespace std;
    uint64_t time_ns = 1000000000, delay = 0;
    uint32_t seq = 0;
    uint8_t regs[25][71], wire[92];
    vector<uint8_t> reply, last;
    vector<int32_t> calls;
    int32_t submit_error = 0, damage = 0;
    bool occupied = false, permission = false, mark = false;

    void reset()
    {
        assert(!occupied);
        memset(regs, 0, sizeof regs);
        for(int32_t j = 10; j <= 24; j++)
        {
            auto p = regs[j];
            p[0] = 3;
            p[1] = 46;
            p[3] = 10;
            p[4] = 31;
            p[5] = j;
            p[6] = 1;
            p[7] = 253;
            p[8] = 1;
            p[11] = 255;
            p[12] = 15;
            p[48] = 232;
            p[49] = 3;
            p[55] = 1;
            p[57] = 8;
            p[62] = 74;
            p[63] = 30;
            p[68] = 8;
        }
        reply.clear();
        calls.clear();
        mark = false;
        delay = 0;
    }
    void respond(uint8_t id, int addr, int width)
    {
        size_t i = reply.size();
        reply.insert(reply.end(), {255, 255, id, uint8_t(width + 2), 0});
        reply.insert(reply.end(), regs[id] + addr, regs[id] + addr + width);

        uint8_t c = 255;
        for(i += 2; i < reply.size(); i++)
        {
            c -= reply[i];
        }
        reply.push_back(c);
    }
    double gyro[3], quat[] = {1., 0., 0., 0.};
    void pdb(const uint8_t *p, int n)
    {
        direct::packet a;
        assert(a.from_host(p, n) == 0);
        calls.push_back(500 + a.op());
        int32_t len = 36;
        if(a.op() == pdb_device)
        {
            uint32_t info[] = {1, 1, 0, 0, 0, 0, PDB_MARK, PDB_APP, 0};
            memcpy(a.data(), info, 36);
        }
        else if(a.op() == pdb_config)
        {
            float conf[7] = {21.78635597229004f, 8, 1000, .244f, 35, .061f, 4.375f};
            len = 28;
            memcpy(a.data(), conf, 28);
        }
        else
        {

            assert(a.op() == pdb_snapshot);
            len = 92;

            direct::imu_sample v{};
            v.status = 3;
            v.snapshot_us = ++seq * 20000;
            v.a.sequence = v.f.sequence = seq;
            v.a.published_us = v.f.published_us = v.snapshot_us - 20;
            v.a.ticks = v.f.ticks = seq * 920ull;
            double c = sqrt(.5);
            auto [w, x, y, z] = quat;
            v.f.q = {float(-c * (x + y)), float(c * (w - z)), float(c * (w + z)), float(c * (x - y))};
            v.a.gyro = {float(gyro[1]), float(gyro[0]), float(-gyro[2])};
            v.a.accel = {.4f, .76f, -3.86f};
            v.fields<true>(wire);
            memcpy(a.data(), wire, 92);
            time_ns += 2400000 + delay;
            delay = 0;
        }
        uint8_t out[280];
        int32_t l = a.encode(out, direct::reply, len);
        reply.assign(out, out + l);
    }
    extern "C"
    {
        int __wrap_open(const char *p, int, ...)
        {
            if(!strcmp(p, "/dev/pdb-uart7"))
            {
                if(occupied)
                {
                    return -1;
                }
                occupied = true;
                permission = false;
                return 51;
            }
            assert(!strcmp(p, "/dev/shm/duck-policy.transaction"));
            return 52;
        }
        int __wrap_stat(const char *, struct stat *s)
        {
            s->st_size = mark;
            return 0;
        }
        int __wrap_access(const char *, int)
        {
            return -1;
        }
        int __real_close(int);
        int __wrap_close(int f)
        {
            if(f != 51 && f != 52)
            {
                return __real_close(f);
            }
            if(f == 51)
            {
                occupied = false;
            }
            return 0;
        }
        int __wrap_flock(int, int)
        {
            return 0;
        }
        off_t __wrap_lseek(int, off_t, int)
        {
            return mark;
        }
        int __wrap_ftruncate(int f, off_t n)
        {
            assert(f == 52);
            mark = n;
            return 0;
        }
        int __wrap_ioctl(int f, unsigned long op, ...)
        {
            assert(f == 51);
            va_list v;
            va_start(v, op);
            if(op == _IOR('P', 8, uint64_t[8]))
            {
                memset(va_arg(v, uint64_t *), 0, 64);
            }
            else if(op == _IO('P', 10))
            {
                permission = true;
            }
            else
            {
                assert(op == _IO('P', 9) || op == _IO('P', 11));
            }
            va_end(v);
            return 0;
        }
        int __wrap_usleep(unsigned usec)
        {
            time_ns += usec * 1000;
            return 0;
        }
        int __wrap_clock_gettime(clockid_t, struct timespec *t)
        {
            t->tv_sec = time_ns / 1000000000;
            t->tv_nsec = time_ns % 1000000000;
            time_ns += 1000;
            return 0;
        }
        int __wrap_clock_nanosleep(clockid_t c, int flags, const timespec *t, timespec *)
        {
            assert(c == CLOCK_MONOTONIC && flags == TIMER_ABSTIME);
            time_ns = max(time_ns, uint64_t(t->tv_sec * 1000000000 + t->tv_nsec));
            return 0;
        }
        int __wrap_poll(struct pollfd *p, nfds_t, int ms)
        {
            p->revents = reply.empty() ? 0 : POLLIN;
            if(!p->revents)
            {
                time_ns += ms * 1000000ull;
            }
            return !!p->revents;
        }
        ssize_t __wrap_read(int f, void *p, size_t n)
        {
            assert(f == 51 && n >= reply.size());
            size_t len = reply.size();
            memcpy(p, reply.data(), len);
            reply.clear();
            return len;
        }
        ssize_t __wrap_write(int f, const void *buf, size_t n)
        {
            assert(f == 51 && mark && reply.empty());
            auto p = static_cast<const uint8_t *>(buf);
            assert(allow_frame(p, n, permission));
            if(submit_error)
            {
                errno = submit_error;
                submit_error = 0;
                return -1;
            }

            if(p[1] != 255)
            {
                pdb(p, n);
            }
            else
            {
                uint8_t id = p[3], op = p[5], addr = p[6];
                calls.push_back(op * 100 + addr);
                if(op == 2)
                {
                    respond(id, addr, p[7]);
                }
                else if(op == 0x82)
                {
                    if(addr == 56)
                    {
                        assert(n == 24 && p[7] == 15 && p[8] == 19 && !memcmp(p + 9, servo::ids, 14));
                        time_ns += 8500000;
                    }
                    for(size_t i = 8; i < n - 1; i++)
                    {
                        respond(p[i], addr, p[7]);
                        if(damage && p[i] == 18)
                        {
                            reply.back() ^= 0x80;
                        }
                        if(damage == 2 && p[i] == 19)
                        {
                            reply[reply.size() - p[7] - 4] = 18;
                        }
                    }
                }
                else if(op == 3)
                {
                    memcpy(regs[id] + addr, p + 7, n - 8);
                    respond(id, 0, 0);
                }
                else
                {
                    assert(op == 0x83);
                    int32_t step = p[7] + 1;
                    if(addr == 42)
                    {
                        last.assign(p, p + n);
                        assert(step == 7);
                    }
                    for(size_t i = 8; i < n - 1; i += step)
                    {
                        uint8_t *r = regs[p[i]];
                        memcpy(r + addr, p + i + 1, step - 1);
                        if(addr == 42)
                        {
                            memcpy(r + 67, p + i + 1, 2);
                            r[40] = 1;
                        }
                    }
                }
            }

            return n;
        }
    }
} // namespace mock
extern "C" int __wrap_sched_setscheduler(int, int, const void *)
{
    return 0;
}

namespace mock
{
    /** 由管道注入一拍传感器数据与虚拟延迟。 */
    bool begin()
    {
        int32_t lag;
        if(scanf("%d", &lag) != 1)
        {
            return false;
        }
        submit_error = lag < 0 ? -lag : 0;
        delay = lag > 0 ? lag : 0;
        for(auto &v : quat)
        {
            assert(scanf("%lf", &v) == 1);
        }
        for(auto &v : gyro)
        {
            assert(scanf("%lf", &v) == 1);
        }
        for(int32_t i = 0; i < 15; i++)
        {
            int32_t p, d;
            assert(scanf("%d%d", &p, &d) == 2);
            if(d < 0)
            {
                d = 32768 - d;
            }
            auto r = regs[servo::ids[i]];
            r[56] = p;
            r[57] = p >> 8;
            r[58] = d;
            r[59] = d >> 8;
        }
        calls.clear();
        return true;
    }
    /** 按实际线上帧复核掩码、轴序、位置码和扭矩。 */
    void end(const char *name, const char *version, int32_t rc, const robot_status &s,
             const robot_sample &sample)
    {
        assert(occupied && !regs[24][40]);
        if(count(calls.begin(), calls.end(), 13142))
        {
            assert(last[6] == 42 && last[7] == 6);
            uint32_t offset = 8;
            for(uint32_t j = 0; j < robot_axes; j++)
            {
                if(s.sent_mask & (1u << j))
                {
                    assert(last.at(offset) == servo::ids[j]);
                    offset += 7;
                }
            }
            assert(last.size() == offset + 1);
            if(strcmp(name, "paused") && strcmp(name, "fallen"))
            {
                assert(s.sent_mask == 0x7dff);
            }
        }
        printf("%s %s %d %u %u %u %u %d %d", name, version, rc, s.torque, sample.head_low, s.sent_tick,
               sample.tick, int(count(calls.begin(), calls.end(), 13142)),
               int(count(calls.begin(), calls.end(), 13140)));
        for(auto id : servo::ids)
        {
            printf(" %d %d", regs[id][42] + regs[id][43] * 256, regs[id][50]);
        }
        puts("");
        fflush(stdout);
    }
} // namespace mock
