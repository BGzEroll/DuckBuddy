#include "gateway.h"
#include "../../code/orangepi/io/uart.h"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <unistd.h>

using namespace pdb;
#ifndef GW_DEVICE
#define GW_DEVICE "/dev/pdb-uart7"
#define GW_MARK "/run/duck-gateway/transaction"
#endif

// 独占设备后才能查看标记。发送前先置位，收到合法完成帧才清除。
// 因此 startup retry、进程异常退出和工作台重连都不能重新取得未知的授权。
struct Gateway {
    Uart port;
    Hardware hw{{this, transfer}};
    // Uart 已核对帧头、序号、命令和 CRC。这里约束本后端使用的完成正文。
    static unsigned transfer(void *ctx, const uint8_t *tx, unsigned n, Command op, uint16_t seq,
                             uint8_t *b) {
        auto link = static_cast<Gateway *>(ctx)->port.link();
        unsigned size = link.transfer(link.context, tx, n, op, seq, b);
        if (!size)
            return 0;
        auto status = b[reply::status];
        if (status) {
            if (status != result::invalid && (status < result::timeout || status > result::verify))
                return 0;
            if (size != (op == Exchange ? reply::exchange_header : reply::header) || b[14] || b[15] ||
                b[16] || b[17] || b[18])
                return 0;
        } else if (op == Imu) {
            if (b[18] > 1 || size != reply::header + b[18] * imu::payload_size)
                return 0;
        } else if (op == Info) {
            if (size != reply::header + info_size)
                return 0;
            InfoData &v = static_cast<Gateway *>(ctx)->info;
            v.capacity = b[19];
            memcpy(&v.max_reply, b + 20, 2);
            memcpy(&v.baud, b + 22, 4);
        }
        return size;
    }
    InfoData info{};
    int mark = -1;
    unsigned count = 0;
    ~Gateway() {
        if (mark >= 0)
            close(mark);
    }

    bool begin() { return hw.result != 255 && ftruncate(mark, 1) == 0; }
    int finish(bool valid) {
        auto &r = hw.outcome;
        if (!r.returned || !valid || ftruncate(mark, 0)) {
            hw.result = 255;
            return 255;
        }
        return r.result;
    }
    int transact(Command op, const uint8_t *p, unsigned n, unsigned length = 0,
                 const uint8_t *ids = nullptr, unsigned num = 0, unsigned width = 0,
                 uint8_t *out = nullptr) {
        if (!begin())
            return 255;
        unsigned size;
        auto b = hw.access(op, p, n, size);
        if (!b)
            return finish(true);
        if (size != reply::header + length)
            return finish(false);
        if (num) {
            unsigned mask = b[14] | b[15] << 8;
            if (b[16] != num || b[17] != width || mask != (1u << num) - 1 || b[18])
                return finish(false);
            auto row = b + reply::header;
            for (unsigned i = 0; i < num; ++i, row += width + 5) {
                if (*row != ids[i])
                    return finish(false);
                memcpy(out + i * width, row + 5, width);
            }
        }
        return finish(true);
    }
};

static bool list_ok(const uint8_t *ids, unsigned count) {
    if (!count || count > maximum)
        return false;
    for (unsigned i = 0; i < count; i++)
        if (ids[i] >= 254 || ids[i] == address || memchr(ids, ids[i], i))
            return false;
    return true;
}

int gw_open(Gateway **out, const uint8_t *ids, unsigned count) {
    auto g = std::make_unique<Gateway>();
    if (count && !list_ok(ids, count))
        return result::invalid;
    if (!g->port.open_port(GW_DEVICE))
        return -errno;
    g->mark = open(GW_MARK, O_RDWR | O_CLOEXEC);
    if (g->mark < 0)
        return -errno;
    if (lseek(g->mark, 0, SEEK_END) != 0 || !g->begin())
        return 255;
    bool ok = count ? g->hw.init(ids, count) : g->hw.info(g->info);
    if (int rc = g->finish(true))
        return rc;
    if (!ok || g->info.baud != 1000000 || g->info.capacity != maximum || g->info.max_reply != max_frame)
        return result::invalid;
    g->count = count;
    *out = g.release();
    return 0;
}
void gw_close(Gateway *g) { delete g; }

static void motion(const State &s, Motion *m) {
    const auto &a = s.axes;
    const auto &f = s.fusion;
    *m = {{a.ticks, f.ticks},
          {a.sequence, f.sequence},
          {a.published_us, f.published_us},
          s.granted_us,
          s.tick_us,
          {a.gyro.x, a.gyro.y, a.gyro.z},
          {a.accel.x, a.accel.y, a.accel.z},
          {f.q.w, f.q.x, f.q.y, f.q.z},
          {f.gravity.x, f.gravity.y, f.gravity.z}};
}
int gw_exchange(Gateway *g, Motor *motors, Motion *m) {
    if (!g->count)
        return result::invalid;
    if (!g->begin())
        return 255;
    Cycle cycle;
    cycle.range = Range::full;
    bool ok = g->hw.exchange(cycle);
    if (int rc = g->finish(ok || g->hw.result != 0))
        return rc;
    auto &s = g->hw.latest();
    motion(s, m);
    for (unsigned i = 0; i < g->count; i++) {
        auto &f = s.items[i];
        motors[i] = {f.velocity, f.voltage, f.position_raw, f.current_raw, f.temperature, f.status};
    }
    return 0;
}
int gw_imu(Gateway *g, Motion *m) {
    if (!g->begin())
        return 255;
    bool ok = g->hw.read_imu();
    if (int rc = g->finish(true))
        return rc;
    if (!ok)
        return result::invalid; // 尚未发布
    motion(g->hw.latest(), m);
    return 0;
}
int gw_ping(Gateway *g, uint8_t id) {
    if (!list_ok(&id, 1))
        return result::invalid;
    return g->transact(Ping, &id, 1);
}
int gw_configure(Gateway *g, uint8_t id, uint8_t reg, uint8_t value) {
    if (!list_ok(&id, 1) || (reg == 5 && !list_ok(&value, 1)))
        return result::invalid;
    uint8_t p[] = {id, reg, value};
    return g->transact(Configure, p, sizeof p);
}
int gw_read(Gateway *g, const uint8_t *ids, unsigned count, uint8_t reg, unsigned width, uint8_t *out) {
    if (!list_ok(ids, count) || !width || width > 71u || reg + width > 71u)
        return result::invalid;
    uint8_t p[3 + maximum] = {reg, uint8_t(width), uint8_t(count)};
    memcpy(p + 3, ids, count);
    return g->transact(SyncRead, p, 3 + count, count * (width + 5), ids, count, width, out);
}
int gw_write(Gateway *g, const uint8_t *ids, unsigned count, uint8_t reg, unsigned width,
             const uint8_t *data) {
    if (!list_ok(ids, count) || !width || width > 8 || reg + width > 56 || reg <= 8 || reg == 33)
        return result::invalid;
    uint8_t p[3 + 9 * maximum] = {reg, uint8_t(width), uint8_t(count)};
    auto row = p + 3;
    for (unsigned i = 0; i < count; ++i, row += width + 1) {
        *row = ids[i];
        memcpy(row + 1, data + i * width, width);
    }
    return g->transact(SyncWrite, p, row - p);
}
int gw_relax(Gateway *g) {
    uint8_t p[] = {254, 40, 0, 0};
    return g->transact(Write, p, sizeof p);
}
