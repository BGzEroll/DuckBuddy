// 仅限 100…86 号空载台架。默认只读，hold 和 move 会使能扭矩。
#include "uart.h"
#ifdef WITH_E902
#include "../e902/loader.h"
#endif
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <ctime>
#include <cstring>
#include <cmath>
using namespace pdb;
static int64_t ns(clockid_t clock = CLOCK_MONOTONIC) {
    timespec t;
    clock_gettime(clock, &t);
    return t.tv_sec * 1000000000LL + t.tv_nsec;
}
constexpr unsigned N = 15;
constexpr uint8_t ids[N] = {100, 99, 98, 97, 96, 95, 94, 93, 92, 91, 90, 89, 88, 87, 86};
constexpr unsigned all = (1 << N) - 1;
static unsigned usec[2000], period[2000], delay[2000];
static int slack[2000];
static int check(Hardware &hw, int *home, bool verify) {
    uint8_t p[3 + N] = {uint8_t(verify ? 40 : 0), uint8_t(verify ? 1 : 71), N};
    memcpy(p + 3, ids, N);
    unsigned n;
    auto data = hw.access(SyncRead, p, sizeof p, n);
    if (!data || n != 19 + N * (5 + p[1])) return 1;
    auto row = data + 19;
    for (unsigned i = 0; i < N; i++, row += 5 + p[1]) {
        if (row[0] != ids[i]) return 2;
        auto d = row + 5;
        if (verify) {
            if (d[0]) return 3;
            continue;
        }
        home[i] = d[56] | d[57] << 8;
        if (d[3] != 10 || d[4] != 31 || d[33] || d[40] || d[55] != 1 || d[65] || d[62] < 60 ||
            d[62] > 84 || home[i] > 4095)
            return 4;
    }
    return 0;
}
static int test(Hardware &hw, const char *name, unsigned runs, unsigned width, int slow, Update update,
                bool paced, bool move
#ifdef WITH_E902
                ,
                rt::Loader &e
#endif
) {
    Cycle c;
    c.range = Range(width);
    c.current_only = slow < 0;
    int home[N], peak[N]{};
    bool drive = update != Update::none;
    if (drive) {
        if (check(hw, home, false)) return 10;
        c.update = Update::goal;
        c.write_mask = all;
        for (unsigned i = 0; i < N; i++) c.goals[i] = {home[i] * rad_per_count, 240, 6 * speed_unit, 0};
        Cycle hold = c;
        hold.range = Range::load;
        if (!hw.exchange(hold)) {
            if (hw.result != 255) hw.torque(all, false);
            return 11;
        }
        c.update = update;
    }
    unsigned done = 0, prev = 0, gaps = 0, late = 0, fault = 0, span = 0;
    uint32_t stamps[N]{};
    auto &s = hw.latest();
    uint32_t last = s.sequence;
    const int64_t cpu = ns(CLOCK_THREAD_CPUTIME_ID);
    const int64_t start = ns();
#ifdef WITH_E902
    e.schedule = paced;
#endif
    for (unsigned j = 0; j < runs; j++) {
        int64_t due = start + 10000000LL * j;
#ifndef WITH_E902
        if (paced && j) {
            timespec t{due / 1000000000, due % 1000000000};
            clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr);
        }
#endif
        int64_t before = ns();
        c.slow_mask = 0;
        for (int k = 0; k < std::abs(slow); k++) c.slow_mask |= 1u << ((j * std::abs(slow) + k) % N);
        if (move) {
            int delta = j < 50 ? j / 2 : j < 100 ? (100 - j) / 2 : 0;
            for (unsigned i = 0; i < N; i++)
                c.goals[i].position = (home[i] + (home[i] > 2047 ? -delta : delta)) * rad_per_count;
        }
        for (unsigned i = 0; i < N; i++) stamps[i] = s.items[i].slow.received_us;
        if (!hw.exchange(c)) {
            fault = 12;
            break;
        }
        auto end = ns();
        if (last && s.sequence != last + 1) ++gaps;
        last = s.sequence;
        if (s.updated != all || s.written != c.write_mask ||
            s.slow_updated != (width == 15 ? all
                               : slow < 0  ? 0
                                           : c.slow_mask) ||
            s.current_updated != (width == 15 ? all : c.slow_mask)) {
            fault = 13;
            break;
        }
        for (unsigned i = 0; i < N; i++) {
            const auto &f = s.items[i];
            bool changed = s.slow_updated >> i & 1;
            if (f.fast.sequence != s.sequence || (changed && f.slow.sequence != s.sequence) ||
                (!changed && f.slow.received_us != stamps[i]))
                fault = 17;
        }
        if (drive) {
            for (unsigned i = 0; i < N; i++) {
                int delta = abs(s.items[i].position_raw - home[i]);
                peak[i] = std::max(peak[i], delta);
                if (delta > 65 || s.items[i].status) fault = 14;
            }
        }
        span += s.items[14].fast.received_us - s.items[0].fast.received_us;
        uint32_t stamp = s.granted_us;
        usec[j] = (end - before) / 1000;
        delay[j] = paced ? (before - due) / 1000 : 0;
#ifdef WITH_E902
        stamp = e.stats().began;
        usec[j] = (e.stats().finished - stamp) / 26;
        delay[j] = (end - before) / 1000;
#endif
        if (j) period[j - 1] = stamp - prev;
        prev = stamp;
        slack[j] = (due + 10000000 - end) / 1000;
#ifdef WITH_E902
        slack[j] = 10000 - int(usec[j]);
#endif
        if (paced && slack[j] < 0) ++late;
        ++done;
        if (fault) break;
    }
    auto total = ns() - start;
    auto busy = ns(CLOCK_THREAD_CPUTIME_ID) - cpu;
    if (drive) {
        if (hw.result == 255) {
            printf("handoff lost, disconnect servo supply\n");
            return 15;
        }
        if (!hw.torque(all, false) || check(hw, home, true)) return 16;
        printf("off=7fff ");
    }
    if (fault) {
        printf("fault %u after %u\n", fault, done);
        return fault;
    }
    if (move) {
        printf("peaks");
        for (int v : peak) printf(" %d", v);
        puts("");
    }
    auto summary = [](unsigned *v, unsigned n, double scale) {
        double sum = 0, ss = 0;
        for (unsigned i = 0; i < n; i++) {
            sum += v[i];
            ss += double(v[i]) * v[i];
        }
        std::sort(v, v + n);
        printf("%.2f %.2f %.2f %.2f ", sum / n / scale,
               sqrt(std::max(0., ss / n - sum * sum / n / n)) / scale, v[(n * 99 - 1) / 100] / scale,
               v[n - 1] / scale);
    };
    printf("%s %u %.3f %.3f %u %u %d %.2f ", name, done, 1e9 * done / total, 100. * busy / total, gaps,
           late, paced ? *std::min_element(slack, slack + done) : 0, double(span) / done);
    summary(usec, done, 1);
#ifdef WITH_E902
    summary(period, done - 1, 26);
#else
    summary(period, done - 1, 1);
#endif
    summary(delay, done, 1);
    puts("");
    return 0;
}
int main(int argc, char **argv) {
    setbuf(stdout, nullptr);
    if (argc < 2) {
        puts("read:6:2:0:1:100  模式:高频字节:低频台数:目标字节:是否100Hz:周期数，hold/move 会上力");
        return 1;
    }
#ifdef WITH_E902
    rt::Loader e;
    if (!e.begin("io.bin")) return 2;
    Hardware hw(e.link());
#else
    Uart port;
    if (!port.open_port()) return 2;
    Hardware hw(port.link());
#endif
    if (!hw.init(ids, N)) return 3;
    Diagnostics diag;
    if (!hw.health(diag)) return 4;
    printf("diag %u %u %u %u %u\n", diag.now_us, diag.completed, diag.failures, diag.axes, diag.fusion);
    for (int i = 1; i < argc; i++) {
        char op[20];
        int width, slow, write, hz, n;
        if (sscanf(argv[i], "%19[^:]:%d:%d:%d:%d:%d", op, &width, &slow, &write, &hz, &n) != 6 ||
            (hz != 0 && hz != 1) || n < 2 || n > 2000 || slow < -15 || slow > 15 ||
            (width != 2 && width != 4 && width != 6 && width != 15) || (width == 15 && slow) ||
            (write != 0 && write != 2 && write != 6) ||
            (strcmp(op, "read") && strcmp(op, "hold") && strcmp(op, "move")) ||
            (!strcmp(op, "read") != (!write)) || (!strcmp(op, "move") && (!hz || n < 130)))
            return 5;
        int err = test(hw, argv[i], n, width, slow, Update(write), hz, !strcmp(op, "move")
#ifdef WITH_E902
                                                                           ,
                       e
#endif
        );
        if (err) {
            printf("error %d status %d\n", err, hw.result);
            if (err == 15 || err == 16 || err == 11) puts("未确认卸力，请断开舵机供电。");
            return err;
        }
    }
}
