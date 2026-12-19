// read 为只读。hold 和 move 仅用于空载台架，正常结束主动卸力并验证。
#include "periodic.h"
#include "uart.h"
#include "../e902/loader.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <time.h>
#include <unistd.h>
using namespace pdb;
static int64_t ns(clockid_t clock = CLOCK_MONOTONIC) {
    timespec t;
    clock_gettime(clock, &t);
    return t.tv_sec * 1000000000LL + t.tv_nsec;
}
static unsigned ticks() { return uint64_t(ns()) * 26 / 1000; }
constexpr int N = 15;
constexpr uint8_t ids[N] = {100, 99, 98, 97, 96, 95, 94, 93, 92, 91, 90, 89, 88, 87, 86};
constexpr unsigned all = 32767;
static bool verify(Hardware &h, Cycle &c, bool before) {
    uint8_t p[18] = {uint8_t(before ? 0 : 40), uint8_t(before ? 71 : 1), N};
    memcpy(p + 3, ids, N);
    unsigned len;
    auto d = h.access(SyncRead, p, sizeof p, len);
    if (!d || len != reply::header + N * (5u + p[1])) return false;
    for (int i = 0; i < N; i++) {
        auto v = d + reply::header + 5 + i * (5 + p[1]);
        if (v[-5] != ids[i] || v[before ? 40 : 0]) return false;
        if (!before) continue;
        unsigned x = v[56] | v[57] << 8;
        if (v[3] != 10 || v[4] != 31 || v[33] || v[55] != 1 || v[65] || v[62] < 60 || v[62] > 84 ||
            x > 4095)
            return false;
        c.goals[i] = {x * rad_per_count, 240, 6 * speed_unit, 0};
    }
    return true;
}
struct Record {
    rt::Telemetry t;
    uint32_t seen, arm, uart_busy, cycle, granted, first, last, axes, fusion, axis_tick, att_tick;
    int32_t slack;
};
static Record logdata[2000];
static void sync_clock(rt::Loader &core) {
    unsigned best = ~0u;
    int offset = 0;
    unsigned total = 0;
    for (unsigned i = 0; i < 40; i++) {
        auto a = ticks();
        if (!core.ping()) return;
        auto b = ticks();
        unsigned dt = b - a;
        if (dt < best) {
            best = dt;
            offset = int(a + dt / 2 - core.stats().now);
        }
        total += dt;
    }
    fprintf(stderr, "clock %d min %u avg %u\n", offset, best, total / 40);
}
int main(int argc, char **argv) {
    if (argc < 5) {
        puts("async-io arm|e902 read|hold|move cycles work_us [slow_count]");
        return 1;
    }
    bool remote = !strcmp(argv[1], "e902"), drive = strcmp(argv[2], "read"),
         move = !strcmp(argv[2], "move");
    unsigned rounds = atoi(argv[3]), work = atoi(argv[4]), slow = argc > 5 ? atoi(argv[5]) : 2;
    if ((!remote && strcmp(argv[1], "arm")) || (drive && !move && strcmp(argv[2], "hold")) ||
        rounds < 3 || rounds > 2000 || slow > 15 || (move && rounds < 130))
        return 1;
    Uart uart;
    rt::Loader core;
    if (remote ? !core.begin() : !uart.open_port()) {
        perror("open");
        return 2;
    }
    Hardware io(remote ? core.link() : uart.link());
    if (!io.init(ids, N)) {
        fprintf(stderr, "init %u\n", io.result);
        return 3;
    }
    Cycle c;
    if (!verify(io, c, true)) return 4;
    if (drive) {
        c.write_mask = all;
        c.update = Update::goal;
        if (!io.exchange(c)) {
            if (io.result != 255) io.torque(all, false);
            return 5;
        }
        c.update = Update::position;
    }
    Goal home[N];
    memcpy(home, c.goals, sizeof home);
    unsigned peak[N]{};
    if (remote) sync_clock(core);
    Periodic loop(io);
    int status = 0;
    unsigned received = 0, misses = 0, gaps = 0;
    uint32_t previous = 0, submitted = 0;
    int64_t cpu = ns(CLOCK_THREAD_CPUTIME_ID), start = ns();
    unsigned compute = 1;
    if (!loop.start()) status = 6;
    bool stall = getenv("STALL");
    bool pipeline = work > 0;
    uint64_t stat[4]{};
    auto submit = [&](unsigned j) {
        c.slow_mask = 0;
        for (unsigned k = 0; k < slow; k++) c.slow_mask |= 1u << ((j * slow + k) % N);
        if (move) {
            int step = j < 50 ? j / 2 : j < 100 ? (100 - j) / 2 : 0;
            for (int i = 0; i < N; ++i)
                c.goals[i].position =
                    home[i].position + step * rad_per_count * (home[i].position > 3.14f ? -1 : 1);
        }
        submitted = loop.submit(c);
    };
    if (!status) submit(0);
    for (unsigned j = 0; j < rounds && !status; j++) {
        if (!loop.wait(60) || io.result) {
            status = 7;
            break;
        }
        auto seen = ticks();
        auto &t = loop.timing;
        const auto &s = io.latest();
        if (!t.ticket) misses++;
        if (previous && t.tick != previous + 1) gaps++;
        previous = t.tick;
        if (s.updated != all || s.written != (t.ticket ? c.write_mask : 0)) {
            status = 8;
            break;
        }
        for (int i = 0; i < N; i++) {
            auto &item = s.items[i];
            auto delta = unsigned(abs(item.position_raw - int(home[i].position / rad_per_count + .5f)));
            peak[i] = std::max(peak[i], delta);
            if (drive && (item.status || delta > 60)) status = 9;
        }
        auto &l = logdata[received++];
        if (!remote) uart.counters(stat);
        l = {t,
             seen,
             ticks(),
             uint32_t(stat[0] * 26 / 1000),
             s.sequence,
             s.granted_us,
             s.items[0].fast.received_us,
             s.items[14].fast.received_us,
             s.axes.published_us,
             s.fusion.published_us,
             s.axes.sequence,
             s.fusion.sequence,
             int(rt::period - (t.finished - t.scheduled))};
        if (status || j + 1 == rounds) break;
        // 有负载时先预填第二拍，随后按第 k 拍观测计算 k+2 的目标。
        if ((!pipeline || j == 0) && (!stall || j != 8)) submit(j + 1);
        auto until = ns() + work * 1000LL;
        while (ns() < until) {
            for (int k = 0; k < 512; ++k) compute = compute * 1664525 + 1013904223;
            asm volatile("" : "+r"(compute));
        }
        if (pipeline && j + 2 < rounds) submit(j + 2);
    }
    if (!loop.stop()) status = 10;
    auto elapsed = ns() - start;
    cpu = ns(CLOCK_THREAD_CPUTIME_ID) - cpu;
    if (remote) sync_clock(core);
    if (drive) {
        bool off = io.result != 255 && io.torque(all, false) && verify(io, c, false);
        fprintf(stderr, "off=%d peaks", int(off));
        for (auto x : peak) fprintf(stderr, " %u", x);
        fprintf(stderr, "\n");
        if (!off) status = 11;
    }
    fprintf(stderr,
            "status=%d result=%u received=%u gaps=%u missing=%u cpu=%.2f elapsed=%.4f ticket=%u\n",
            status, io.result, received, gaps, misses, 100. * cpu / elapsed, elapsed / 1e9, submitted);
    if (remote) {
        auto &m = core.stats();
        fprintf(stderr, "irq timer %u rx %u tx %u mailbox %u errors %u fault %x skipped %u\n",
                m.timer_irq, m.rx_irq, m.tx_irq, m.bell_irq, m.irq_errors, m.fault, m.skipped);
    } else {
        uint64_t stats[4];
        if (uart.counters(stats))
            fprintf(stderr, "UART irq %lu overrun %lu errors %lu\n", stats[1], stats[2], stats[3]);
    }
    puts("tick,ticket,scheduled,started,finished,busy,tx_size,posted_ns,seen,after,uart_busy,group,"
         "grant_us,first_us,last_us,axes_us,fusion_us,axes_seq,fusion_seq,slack");
    for (unsigned i = 0; i < received; ++i) {
        auto &l = logdata[i];
        auto &t = l.t;
        printf("%u,%u,%u,%u,%u,%u,%u,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d\n", t.tick, t.ticket,
               t.scheduled, t.started, t.finished, t.busy, t.wire_size,
               (uint64_t(t.submitted_hi) << 32) | t.submitted_lo, l.seen, l.arm, l.uart_busy, l.cycle,
               l.granted, l.first, l.last, l.axes, l.fusion, l.axis_tick, l.att_tick, l.slack);
    }
    return status;
}
