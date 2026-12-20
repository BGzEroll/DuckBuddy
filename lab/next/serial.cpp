#include <algorithm>
#include "../../code/orangepi/driver/uart_stats.h"
#include "../../code/protocol/codec.h"
#include "../../code/protocol/imu.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <sys/ioctl.h>

static long now(clockid_t id = CLOCK_MONOTONIC) {
    timespec t;
    clock_gettime(id, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
// 单独校验 COBS 正文，区分截断、编码错误和 CRC 余数异常。
static const char *classify(const unsigned char *p, int n) {
    if (n < 5 || n != p[2] + 128 * p[3])
        return "short";
    uint16_t c = pdb::crc_init;
    for (int i = 4; i < n;) {
        int r = 255 - p[i++];
        if (!r || i + r - 1 > n)
            return "cobs";
        for (int j = 1; j < r; j++)
            c = pdb::crc16(c, p[i++]);
        if (r != 255 && i < n)
            c = pdb::crc16(c, 255);
    }
    return c ? "crc" : "header";
}
int main(int argc, char **v) {
    if (argc < 3)
        return 2;
    int hz = atoi(v[1]), count = atoi(v[2]), chunk = argc > 3 ? atoi(v[3]) : 4096;
    int fd = open("/dev/pdb-uart7", O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        perror("open");
        return 1;
    }
    unsigned char tx[32], rx[4096], payload[4096];
    long start = now(), cpu = now(CLOCK_PROCESS_CPUTIME_ID), due = start;
    puts("seq,issue_ns,rtt_ns,reads,received,issued,tx_done,first,last,gap,tick_gap,fault,irq,bytes,high,"
         "hw,sw,fe,pe,brk,polls,cpu,l0,l1,lfrom,lto,lcpu,b0,b1,bfrom,bto,bcpu,result");
    for (int i = 0; i <= count; i++) {
        uint16_t seq = i + 1;
        auto op = i ? pdb::Imu : pdb::Info;
        auto len = pdb::encode(tx, op, seq, nullptr, 0);
        if (memchr(tx, 255, len))
            return 2;
        if (i && hz) {
            due += 1000000000L / hz;
            timespec d = {due / 1000000000L, due % 1000000000L};
            if (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &d, nullptr))
                return 3;
        }
        int used = 0, reads = 0;
        long t = now();
        if (write(fd, tx, len) != ssize_t(len)) {
            perror("write");
            return 4;
        }
        pollfd event{fd, POLLIN, 0};
        const char *result = "timeout";
        bool ok = false;
        while (used < int(sizeof rx)) {
            long left = t + 60000000 - now();
            if (left <= 0 || poll(&event, 1, (left + 999999) / 1000000) <= 0)
                break;
            int r = read(fd, rx + used, std::min<int>(sizeof rx - used, chunk));
            if (r <= 0)
                break;
            reads++;
            used += r;
            for (int j = 0; j + 4 <= used; j++) {
                if (rx[j] != pdb::magic || rx[j + 1] != pdb::reply_tag)
                    continue;
                int n = used - j;
                auto got = pdb::decode(payload, rx + j, n, op, seq);
                if (got) {
                    ok = got == pdb::reply::header + (i ? imu::payload_size : pdb::info_size) &&
                         payload[pdb::reply::status] == 0;
                    result = ok ? "ok" : "status";
                    break;
                }
                result = classify(rx + j, n);
            }
            if (ok || !strcmp(result, "status"))
                break;
        }
        auto elapsed = now() - t;
        pdb_window w{};
        if (ioctl(fd, PDB_WINDOW, &w)) {
            perror("ioctl");
            return 5;
        }
        auto &s = w.sample;
        printf("%u,%ld,%ld,%d,%d,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u", seq,
               t, elapsed, reads, used, s.issued, s.tx_done, s.first, s.last, s.gap, s.tick_gap, s.fault,
               s.irq, s.bytes, s.high, s.hw, s.sw, s.framing, s.parity, s.breaks, s.polls, s.cpu);
        for (auto &c : w.change)
            printf(",%llu,%llu,%u,%u,%u", c.start, c.stop, c.old_khz, c.new_khz, c.cpu);
        printf(",%s\n", result);
        if (!ok) {
            fprintf(stderr, "seq=%u received=%d reason=%s elapsed_ns=%ld\n", seq, used, result, elapsed);
            return 6;
        }
    }
    printf("# wall_ns=%ld cpu_ns=%ld\n", now() - start, now(CLOCK_PROCESS_CPUTIME_ID) - cpu);
    close(fd);
}
