#include "bus.h"
#include "servo.h"
#include "../driver/allow.h"
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <fcntl.h>
#include <initializer_list>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

namespace bus
{
    using namespace direct;
    using servo::count;
    /** 读取 Linux 单调时钟，单位 ns。 */
    uint64_t now()
    {
        timespec t;
        clock_gettime(CLOCK_MONOTONIC, &t);
        return t.tv_sec * 1000000000ull + t.tv_nsec;
    }
    /** 关闭本次独占会话，不修改扭矩与事务标记。 */
    port::~port()
    {
        if(mark >= 0)
        {
            close(mark);
        }
        if(fd >= 0)
        {
            close(fd);
        }
    }
    /** 读取驱动的 DMA、线路与接收统计。 */
    bool port::stats(uint64_t *data)
    {
        return ioctl(fd, _IOR('P', 8, uint64_t[8]), data) == 0;
    }
    /** 核对交接标记并独占 UART7。 */
    bool port::open_port()
    {
        struct stat st;
        for(auto p : {"/run/duck-gateway/transaction", "/dev/shm/duck-policy.transaction"})
        {
            if(stat(p, &st) == 0 ? st.st_size != 0 : errno != ENOENT)
            {
                return false;
            }
        }
        if(!access("/run/duckbuddy-enable-motion", F_OK))
        {
            return false;
        }
        fd = open("/dev/pdb-uart7", O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if(fd < 0 || flock(fd, LOCK_EX | LOCK_NB) || !stats(before))
        {
            return false;
        }
        mark = open("/dev/shm/duck-policy.transaction", O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
        if(mark < 0 || lseek(mark, 0, SEEK_END) != 0)
        {
            return false;
        }
        finish = now();
        return true;
    }
    bool port::timeout()
    {
        timed_out = true;
        ++timeouts;
        return failure("timeout");
    }
    bool port::failure(const char *reason)
    {
        uint64_t after[8]{};
        stats(after);
        fprintf(stderr, "STOP %s request=%u rx=%u OE=%llu line=%llu dropped=%llu dma=%llu\n", reason,
                requests, got, (unsigned long long)(after[2] - before[2]),
                (unsigned long long)(after[3] - before[3]), (unsigned long long)(after[4] - before[4]),
                (unsigned long long)(after[5] - before[5]));
        blocked = true;
        return false;
    }
    bool port::exchange(const uint8_t *tx, uint32_t n, uint32_t expected, uint32_t timeout_ms, bool is_read)
    {
        if(blocked || !allow_frame(tx, n, motion))
        {
            return false;
        }
        got = 0;
        timed_out = false;
        read_only = is_read;
        while(now() - finish < 110000)
        {
        }
        pollfd event{fd, POLLIN, 0};
        if(ftruncate(mark, 1))
        {
            return false;
        }
        blocked = true;
        if(poll(&event, 1, 0) != 0)
        {
            return failure("residue");
        }
        ++requests;
        uint64_t end = now() + timeout_ms * 1000000ull;
        ssize_t sent = write(fd, tx, n);
        if(sent != ssize_t(n))
        {
            fprintf(stderr, "UART submit %zd/%u errno=%d\n", sent, n, sent < 0 ? errno : 0);
            return failure("submit");
        }
        if(!expected && ioctl(fd, _IO('P', 11)))
        {
            return failure("TX drain");
        }
        while(got < expected)
        {
            int64_t left = end - now();
            if(left <= 0)
            {
                return timeout();
            }
            int rc = poll(&event, 1, (left + 999999) / 1000000);
            if(rc < 0 && errno == EINTR)
            {
                continue;
            }
            if(!rc)
            {
                return timeout();
            }
            if(rc < 0 || event.revents != POLLIN)
            {
                return failure("poll");
            }
            auto r = ::read(fd, rx + got, sizeof rx - got);
            if(r < 0 && (errno == EAGAIN || errno == EINTR))
            {
                continue;
            }
            if(r <= 0)
            {
                return failure("read");
            }
            got += r;
        }
        finish = now();
        if(got != expected)
        {
            ++frame_errors;
            return failure("length");
        }
        return true;
    }
    bool port::complete()
    {
        uint64_t after[8];
        if(!stats(after) || memcmp(before + 2, after + 2, 4 * sizeof(uint64_t)))
        {
            return failure("driver");
        }
        if(ftruncate(mark, 0))
        {
            return false;
        }
        blocked = false;
        return true;
    }
    /** 发送带序号的 PDB 请求，按操作码等待完整应答。 */
    bool port::call(uint32_t op, void *out, uint32_t n, const void *in, uint32_t size)
    {
        if(!pdb_command(op, size) || n > snapshot_size)
        {
            return false;
        }
        packet pkt;
        uint8_t tx[max_wire + 1] = {};
        pkt.header(op, ++sequence);
        if(size)
        {
            memcpy(pkt.data(), in, size);
        }
        uint32_t len = pkt.encode(tx + 1, request, size);
        if(!exchange(tx, len + 1, 11 + n,
                     op == pdb_begin   ? 4000
                     : op >= pdb_enter ? 500
                                       : 60,
                     op < pdb_enter))
        {
            return false;
        }
        if(pkt.decode(rx, got, reply) != int(n))
        {
            ++checksum_errors;
            return failure("PDB encoding/CRC");
        }
        if(pkt.op() != op || pkt.seq() != sequence)
        {
            ++frame_errors;
            return failure("PDB opcode/sequence");
        }
        memcpy(out, pkt.data(), n);
        return complete();
    }
    /** 只恢复未收到任何字节的只读超时，不重放请求。 */
    bool port::recover_read()
    {
        if(!blocked || !read_only || !timed_out || got)
        {
            return false;
        }
        // Only the sole owner can request recovery. New TX restricted to the
        // independent, sequenced device check until that reply has been verified.
        usleep(20000);
        uint64_t data[8];
        if(ioctl(fd, _IO('P', 9)) || !stats(data) || data[3] != before[3] || data[5] != before[5])
        {
            return false;
        }
        memcpy(before, data, sizeof before);
        blocked = false;
        uint32_t info[9];
        if(!call(pdb_device, info, sizeof info) || info[0] != 1 || info[6] != PDB_MARK)
        {
            (void)ftruncate(mark, 1);
            blocked = true;
            return false;
        }
        ++recoveries;
        return true;
    }
    int port::parse_servo(const uint8_t *data, uint32_t id, uint32_t width)
    {
        device_error = servo::parse(data, width + 6, id, width);
        if(device_error == servo::bad_frame)
        {
            ++frame_errors;
        }
        else if(device_error == servo::bad_checksum)
        {
            ++checksum_errors;
        }
        else if(device_error)
        {
            ++device_errors;
        }
        return device_error;
    }
    /** 检查单个舵机的应答。 */
    bool port::ping(uint8_t id)
    {
        servo::frame f;
        if(!f.ping(id) || !exchange(f.bytes, f.size, 6, 60, true))
        {
            return false;
        }
        if(parse_servo(rx, id, 0) < 0)
        {
            return failure("ping frame/checksum");
        }
        return complete() && !device_error;
    }
    bool port::enable_motion()
    {
        motion = !blocked && ioctl(fd, _IO('P', 10)) == 0;
        return motion;
    }
    bool port::send(const servo::frame &f)
    {
        if(!motion || f.size < 7)
        {
            return false;
        }
        if(f.bytes[5] == servo::sync_write_op)
        {
            return exchange(f.bytes, f.size, 0, 10, false) && complete();
        }
        if(f.bytes[5] != servo::write_op || !exchange(f.bytes, f.size, 6, 60, false))
        {
            return false;
        }
        if(parse_servo(rx, f.bytes[3], 0) < 0)
        {
            return failure("write frame/checksum");
        }
        return complete() && !device_error;
    }
    /** 按请求的 ID 顺序接收并校验寄存器。 */
    bool port::read(const uint8_t *ids, uint32_t num, uint32_t addr, uint32_t width, uint8_t *out)
    {
        if(!num || num > count || addr > 70 || width > 71 - addr || !width || num * (width + 6) > sizeof rx)
        {
            return false;
        }
        servo::frame f;
        if(!(num == 1 ? f.read(*ids, addr, width) : f.sync_read(ids, num, addr, width)))
        {
            return false;
        }
        missing = (1u << num) - 1;
        bool received = exchange(f.bytes, f.size, num * (width + 6), 60, true);
        for(uint32_t i = 0; i < num && (i + 1) * (width + 6) <= got; i++)
        {
            auto r = rx + i * (width + 6);
            if(parse_servo(r, ids[i], width))
            {
                if(received)
                {
                    return failure("servo checksum/ID/status");
                }
                break;
            }
            missing &= ~(1u << i);
            memcpy(out + i * width, r + 5, width);
        }
        return received && !missing && complete();
    }
    /** 逐台确认卸力后核对身份、锁与故障状态。 */
    bool port::inventory(const uint8_t *ids, uint8_t *regs)
    {
        for(uint32_t i = 0; i < count; ++i)
        {
            uint8_t torque;
            if(memchr(ids, ids[i], i) || !read(ids + i, 1, 40, 1, &torque) || torque)
            {
                return false;
            }
        }
        for(uint32_t i = 0; i < count; ++i)
        {
            auto r = regs + i * 71;
            if(!read(ids + i, 1, 0, 71, r) || r[0] != 3 || r[1] != 46 || r[3] != 10 || r[4] != 31 ||
               r[5] != ids[i] || r[6] != 1 || memchr(ids, r[7], count) || r[40] || r[55] != 1 || r[64] ||
               r[65])
            {
                return false;
            }
        }
        return true;
    }
    /** 检查两路发布年龄、采集状态与数值。 */
    bool healthy(const imu_sample &s)
    {
        if(s.status != healthy_status || !(s.tick_us > 20 && s.tick_us < 24) ||
           s.snapshot_us - s.a.published_us > 3000 || s.snapshot_us - s.f.published_us > 6000 ||
           !(s.a.dt_s > 0 && s.a.dt_s < .01 && s.f.dt_s > 0 && s.f.dt_s < .01))
        {
            return false;
        }
        for(auto v : {s.a.accel, s.a.gyro, s.f.gravity, s.f.bias})
        {
            if(!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
            {
                return false;
            }
        }
        auto q = s.f.q;
        return std::abs(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z - 1.f) < .001f;
    }
    /** 读取并校验一份完整 PDB 快照。 */
    bool port::snapshot(imu_sample &s)
    {
        uint8_t b[snapshot_size];
        if(!call(pdb_snapshot, b, sizeof b))
        {
            return false;
        }
        s.fields<false>(b);
        if(healthy(s))
        {
            return true;
        }
        fprintf(stderr, "unhealthy status=%u age=%u/%u\n", s.status, s.snapshot_us - s.a.published_us,
                s.snapshot_us - s.f.published_us);
        return false;
    }
} // namespace bus
